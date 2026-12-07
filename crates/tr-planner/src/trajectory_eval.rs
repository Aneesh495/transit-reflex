use serde::{Deserialize, Serialize};
use tr_obs::StructuredObs;
use tr_world::{Action, WorldConfig};

use crate::arrival_intervals::{build_lane_arrival_schedule, lane_posture_safe_at_time};
use crate::policy::PolicyMode;
use crate::timed_planner::{PlannerConfig, SafeTimedPlanner};

/// Multi-objective candidate action metrics used for Pareto filtering.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TrajectoryCandidate {
    pub action: Action,
    pub min_clearance_m: f64,
    pub slack_secs: f64,
    pub expected_coins: u32,
    pub action_switch_cost: f64,
    pub escape_lane_count: u32,
    pub pareto_optimal: bool,
}

/// Complete Pareto evaluation report for one observation tick.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ParetoFrontier {
    pub tick: u64,
    pub mode: PolicyMode,
    pub candidates: Vec<TrajectoryCandidate>,
    pub selected: Action,
}

/// Evaluates all legal actions over safety margin, coin objective, smoothness, and escape freedom,
/// tagging non-dominated candidates on the Pareto frontier.
pub fn evaluate_pareto_frontier(
    obs: &StructuredObs,
    cfg: &WorldConfig,
    planner_cfg: PlannerConfig,
    prev_action: Action,
) -> ParetoFrontier {
    let planner = SafeTimedPlanner::new(planner_cfg.clone());
    let horizon_secs = (planner_cfg.horizon_ticks as f64) * cfg.dt_secs;
    let schedule = build_lane_arrival_schedule(obs, cfg, horizon_secs);

    let mut candidates = Vec::new();
    for &act in &Action::ALL {
        let safety = planner.evaluate_action_safety(obs, cfg, act);
        if let Some((slack, clr)) = safety {
            let mut coins_est = 0u32;
            let switch_cost = if act == Action::None {
                0.0
            } else if act == prev_action {
                0.15
            } else {
                0.40
            };

            let tgt_lane = match act {
                Action::LaneLeft => obs.target_lane.shift(-1).unwrap_or(obs.target_lane),
                Action::LaneRight => obs.target_lane.shift(1).unwrap_or(obs.target_lane),
                _ => obs.target_lane,
            };
            let posture = match act {
                Action::Jump => tr_world::Posture::Airborne,
                Action::Roll => tr_world::Posture::Rolling,
                _ => obs.posture,
            };
            for c in &obs.coins {
                if c.lane == tgt_lane && c.pos.z >= obs.player_pos.z && c.pos.z <= obs.player_pos.z + 25.0 {
                    coins_est += 1;
                }
            }
            let safe_now = lane_posture_safe_at_time(&schedule, tgt_lane, posture, cfg.dt_secs * 2.0);
            let adj_clr = if safe_now { clr } else { clr * 0.5 };

            candidates.push(TrajectoryCandidate {
                action: act,
                min_clearance_m: adj_clr,
                slack_secs: slack,
                expected_coins: coins_est,
                action_switch_cost: switch_cost,
                escape_lane_count: schedule.open_escape_lanes as u32,
                pareto_optimal: true,
            });
        }
    }

    // Mark dominated candidates according to mode objective polarity.
    for i in 0..candidates.len() {
        for j in 0..candidates.len() {
            if i == j {
                continue;
            }
            let a = &candidates[i];
            let b = &candidates[j];
            let better_coin_j = if planner_cfg.avoid_coins {
                b.expected_coins <= a.expected_coins
            } else {
                b.expected_coins >= a.expected_coins
            };
            let strict_coin = if planner_cfg.avoid_coins {
                b.expected_coins < a.expected_coins
            } else {
                b.expected_coins > a.expected_coins
            };
            let j_dominates = b.min_clearance_m >= a.min_clearance_m
                && better_coin_j
                && b.action_switch_cost <= a.action_switch_cost
                && (b.min_clearance_m > a.min_clearance_m
                    || strict_coin
                    || b.action_switch_cost < a.action_switch_cost);
            if j_dominates {
                candidates[i].pareto_optimal = false;
                break;
            }
        }
    }

    let selected = candidates
        .iter()
        .filter(|c| c.pareto_optimal)
        .max_by(|a, b| {
            let sa = a.min_clearance_m * 4.0
                + if planner_cfg.avoid_coins {
                    -(a.expected_coins as f64) * 5.0
                } else {
                    (a.expected_coins as f64) * 0.8
                }
                - a.action_switch_cost;
            let sb = b.min_clearance_m * 4.0
                + if planner_cfg.avoid_coins {
                    -(b.expected_coins as f64) * 5.0
                } else {
                    (b.expected_coins as f64) * 0.8
                }
                - b.action_switch_cost;
            sa.total_cmp(&sb)
        })
        .map(|c| c.action)
        .unwrap_or(Action::None);

    let mode = if planner_cfg.avoid_coins {
        PolicyMode::SurviveAvoidCoins
    } else {
        PolicyMode::SurviveCollect
    };

    ParetoFrontier {
        tick: obs.tick,
        mode,
        candidates,
        selected,
    }
}
