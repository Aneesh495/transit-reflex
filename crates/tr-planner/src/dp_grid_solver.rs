use serde::{Deserialize, Serialize};
use tr_obs::StructuredObs;
use tr_world::{Action, Lane, Posture, WorldConfig};

use crate::arrival_intervals::{build_lane_arrival_schedule, lane_posture_safe_at_time};
use crate::policy::{ObservationAgent, PlannerDecision, PolicyMode};
use crate::timed_planner::{PlannerConfig, SafeTimedPlanner};

/// Discretized dynamic-programming configuration across `(step, lane, posture_state)`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DpSolverConfig {
    pub steps: usize,
    pub step_ticks: u16,
    pub avoid_coins: bool,
    pub lane_switch_penalty: f64,
    pub posture_change_penalty: f64,
}

impl Default for DpSolverConfig {
    fn default() -> Self {
        Self {
            steps: 10,
            step_ticks: 5,
            avoid_coins: false,
            lane_switch_penalty: 0.35,
            posture_change_penalty: 0.20,
        }
    }
}

/// Extracted value-to-go lookup summary across all 3 lanes at planning horizon root.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DpValueSummary {
    pub tick: u64,
    pub root_lane_values: [f64; 3],
    pub optimal_first_action: Action,
    pub cumulative_horizon_value: f64,
}

/// Finite-horizon discrete dynamic programming corridor solver with hard safety shield verification.
pub struct DpCorridorSolver {
    pub cfg: DpSolverConfig,
    safety: SafeTimedPlanner,
}

impl DpCorridorSolver {
    pub fn new(cfg: DpSolverConfig) -> Self {
        let p_cfg = if cfg.avoid_coins {
            PlannerConfig::survive_avoid_coins()
        } else {
            PlannerConfig::survive_collect()
        };
        Self {
            cfg,
            safety: SafeTimedPlanner::new(p_cfg),
        }
    }

    /// Computes exact backward value iteration across `(t in 0..steps, lane in 0..3, posture in 0..3)`
    /// respecting one-way forks, obstacle arrival intervals, and coin reward/avoidance objectives.
    pub fn solve_value_grid(
        &self,
        obs: &StructuredObs,
        world_cfg: &WorldConfig,
    ) -> DpValueSummary {
        let n_t = self.cfg.steps.max(2);
        let step_secs = (self.cfg.step_ticks as f64) * world_cfg.dt_secs;
        let horizon_secs = (n_t as f64) * step_secs;
        let sched = build_lane_arrival_schedule(obs, world_cfg, horizon_secs);
        let z0 = obs.player_pos.z;
        let v_fwd = obs.player_vel.z.clamp(world_cfg.v_fwd_min, world_cfg.v_fwd_max);

        // dp[t][lane][posture]: maximal safe value-to-go from (t, lane, posture).
        // posture idx: 0 = Standing, 1 = Airborne(Jump), 2 = Rolling
        let mut dp = vec![[[f64::NEG_INFINITY; 3]; 3]; n_t + 1];
        for lane in 0..3 {
            for p in 0..3 {
                dp[n_t][lane][p] = if lane == 1 { 0.25 } else { 0.0 };
            }
        }

        let coin_weight = if self.cfg.avoid_coins { -120.0 } else { 8.5 };
        for t in (0..n_t).rev() {
            let t_secs = (t as f64) * step_secs;
            let z_lo = z0 + v_fwd * t_secs;
            let z_hi = z0 + v_fwd * (t_secs + step_secs);

            for lane_idx in 0..3 {
                let lane = Lane(lane_idx as u8);
                let coins_here = obs
                    .coins
                    .iter()
                    .filter(|c| c.lane == lane && c.pos.z >= z_lo && c.pos.z <= z_hi)
                    .count() as f64;

                for p_idx in 0..3 {
                    let posture = match p_idx {
                        1 => Posture::Airborne,
                        2 => Posture::Rolling,
                        _ => Posture::Standing,
                    };
                    if !lane_posture_safe_at_time(&sched, lane, posture, t_secs + 0.5 * step_secs) {
                        dp[t][lane_idx][p_idx] = -1e6;
                        continue;
                    }

                    let mut best = f64::NEG_INFINITY;
                    for next_lane in 0..3 {
                        if (next_lane as i8 - lane_idx as i8).abs() > 1 {
                            continue;
                        }
                        if next_lane != lane_idx {
                            let dir = (next_lane as i8) - (lane_idx as i8);
                            let fork_blocked = obs
                                .forks
                                .iter()
                                .any(|f| f.blocks_transition(z_lo, lane, dir));
                            if fork_blocked {
                                continue;
                            }
                        }

                        for next_p in 0..3 {
                            let next_val = dp[t + 1][next_lane][next_p];
                            if !next_val.is_finite() || next_val < -5e5 {
                                continue;
                            }
                            let switch_pen = if next_lane != lane_idx {
                                self.cfg.lane_switch_penalty
                            } else {
                                0.0
                            };
                            let post_pen = if next_p != p_idx {
                                self.cfg.posture_change_penalty
                            } else {
                                0.0
                            };
                            let cand = next_val + coins_here * coin_weight - switch_pen - post_pen;
                            if cand > best {
                                best = cand;
                            }
                        }
                    }
                    dp[t][lane_idx][p_idx] = best;
                }
            }
        }

        let cur_lane = obs.target_lane.index();
        let cur_p = match obs.posture {
            Posture::Airborne => 1,
            Posture::Rolling => 2,
            Posture::Standing => 0,
        };
        let root_vals = [
            dp[0][0][cur_p],
            dp[0][1][cur_p],
            dp[0][2][cur_p],
        ];

        // Choose best admissible action validated against exact receding-horizon safety filter.
        let mut best_act = Action::None;
        let mut best_score = f64::NEG_INFINITY;
        for &act in &Action::ALL {
            if self.safety.evaluate_action_safety(obs, world_cfg, act).is_none() {
                continue;
            }
            let (next_l, next_p) = match act {
                Action::LaneLeft => match obs.target_lane.shift(-1) {
                    Some(l) => (l.index(), cur_p),
                    None => continue,
                },
                Action::LaneRight => match obs.target_lane.shift(1) {
                    Some(l) => (l.index(), cur_p),
                    None => continue,
                },
                Action::Jump => (cur_lane, 1),
                Action::Roll => (cur_lane, 2),
                Action::None => (cur_lane, 0),
            };
            let v = dp[1][next_l][next_p];
            if v > best_score {
                best_score = v;
                best_act = act;
            }
        }

        DpValueSummary {
            tick: obs.tick,
            root_lane_values: root_vals,
            optimal_first_action: best_act,
            cumulative_horizon_value: best_score,
        }
    }
}

impl ObservationAgent for DpCorridorSolver {
    fn mode(&self) -> PolicyMode {
        if self.cfg.avoid_coins {
            PolicyMode::SurviveAvoidCoins
        } else {
            PolicyMode::SurviveCollect
        }
    }

    fn decide(&mut self, obs: &StructuredObs, config: &WorldConfig) -> PlannerDecision {
        let fallback = self.safety.decide(obs, config);
        let summary = self.solve_value_grid(obs, config);
        if let Some((slack, clr)) =
            self.safety
                .evaluate_action_safety(obs, config, summary.optimal_first_action)
        {
            if clr >= 0.09 && clr + 0.12 >= fallback.min_clearance_m {
                return PlannerDecision {
                    action: summary.optimal_first_action,
                    mode: self.mode(),
                    safe_action_slack_secs: slack,
                    min_clearance_m: clr,
                    reachable_lanes_mask: fallback.reachable_lanes_mask,
                    predicted_trajectory: fallback.predicted_trajectory,
                    expected_coins: fallback.expected_coins,
                    coin_conflict_detected: fallback.coin_conflict_detected,
                    used_fallback: false,
                };
            }
        }
        fallback
    }
}
