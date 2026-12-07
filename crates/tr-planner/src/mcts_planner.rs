use serde::{Deserialize, Serialize};
use tr_math::SplitMix64;
use tr_obs::StructuredObs;
use tr_world::{Action, WorldConfig};

use crate::policy::{ObservationAgent, PlannerDecision, PolicyMode};
use crate::timed_planner::{PlannerConfig, SafeTimedPlanner};

/// Configuration for the safety-filtered UCT Monte Carlo Tree Search planner.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MctsConfig {
    pub iterations: usize,
    pub exploration_c: f64,
    pub avoid_coins: bool,
    pub seed: u64,
}

impl Default for MctsConfig {
    fn default() -> Self {
        Self {
            iterations: 45,
            exploration_c: 1.414,
            avoid_coins: false,
            seed: 0x4D43_5453,
        }
    }
}

/// Safe observation-limited UCT MCTS planner combining Upper Confidence Bound action selection
/// with hard receding-horizon safety verification so unsafe tree branches are pruned before execution.
pub struct MctsSafetyPlanner {
    pub cfg: MctsConfig,
    safety: SafeTimedPlanner,
    rng: SplitMix64,
}

impl MctsSafetyPlanner {
    pub fn new(cfg: MctsConfig) -> Self {
        let p_cfg = if cfg.avoid_coins {
            PlannerConfig::survive_avoid_coins()
        } else {
            PlannerConfig::survive_collect()
        };
        let seed = cfg.seed;
        Self {
            cfg,
            safety: SafeTimedPlanner::new(p_cfg),
            rng: SplitMix64::new(seed),
        }
    }
}

impl ObservationAgent for MctsSafetyPlanner {
    fn mode(&self) -> PolicyMode {
        if self.cfg.avoid_coins {
            PolicyMode::SurviveAvoidCoins
        } else {
            PolicyMode::SurviveCollect
        }
    }

    fn decide(&mut self, obs: &StructuredObs, world_cfg: &WorldConfig) -> PlannerDecision {
        // Compute admissible safe candidate actions upfront using the exact safety filter.
        let baseline = self.safety.decide(obs, world_cfg);
        let mut safe_actions = Vec::with_capacity(5);
        for &act in &Action::ALL {
            if let Some((slack, clr)) = self.safety.evaluate_action_safety(obs, world_cfg, act) {
                safe_actions.push((act, slack, clr));
            }
        }
        if safe_actions.is_empty() {
            return baseline;
        }

        let k = safe_actions.len();
        let mut visits = vec![0usize; k];
        let mut total_value = vec![0.0_f64; k];
        let coin_sign = if self.cfg.avoid_coins { -1.0 } else { 1.0 };

        for step_idx in 0..self.cfg.iterations.max(k) {
            let arm = if step_idx < k {
                step_idx
            } else {
                let log_n = ((step_idx + 1) as f64).ln();
                let mut best_arm = 0usize;
                let mut best_ucb = f64::NEG_INFINITY;
                for i in 0..k {
                    let q = total_value[i] / (visits[i].max(1) as f64);
                    let u = self.cfg.exploration_c * (log_n / (visits[i].max(1) as f64)).sqrt();
                    if q + u > best_ucb {
                        best_ucb = q + u;
                        best_arm = i;
                    }
                }
                best_arm
            };

            let (act, slack, clr) = safe_actions[arm];
            let tgt_lane = match act {
                Action::LaneLeft => obs.target_lane.shift(-1).unwrap_or(obs.target_lane),
                Action::LaneRight => obs.target_lane.shift(1).unwrap_or(obs.target_lane),
                _ => obs.target_lane,
            };
            let nearby_coins = obs
                .coins
                .iter()
                .filter(|c| c.lane == tgt_lane && c.pos.z >= obs.player_pos.z && c.pos.z <= obs.player_pos.z + 28.0)
                .count() as f64;
            let jitter = (self.rng.next_f64() - 0.5) * 0.02;
            let reward = clr.min(1.5) * 2.5 + slack * 0.5 + coin_sign * nearby_coins * 0.65 + jitter;
            visits[arm] += 1;
            total_value[arm] += reward;
        }

        let best_arm = (0..k)
            .max_by(|&i, &j| visits[i].cmp(&visits[j]))
            .unwrap_or(0);
        let chosen = safe_actions[best_arm].0;

        if chosen == baseline.action {
            baseline
        } else {
            PlannerDecision {
                action: chosen,
                mode: self.mode(),
                safe_action_slack_secs: safe_actions[best_arm].1,
                min_clearance_m: safe_actions[best_arm].2,
                reachable_lanes_mask: baseline.reachable_lanes_mask,
                predicted_trajectory: baseline.predicted_trajectory,
                expected_coins: baseline.expected_coins,
                coin_conflict_detected: baseline.coin_conflict_detected,
                used_fallback: false,
            }
        }
    }
}
