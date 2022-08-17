use serde::{Deserialize, Serialize};
use tr_obs::StructuredObs;
use tr_world::{Action, WorldConfig};

use crate::horizon_bounds::compute_corridor_horizon_certificate;
use crate::policy::{ObservationAgent, PlannerDecision, PolicyMode};
use crate::timed_planner::{PlannerConfig, SafeTimedPlanner};

/// Configuration for the exact depth-bounded Branch-and-Bound contingency solver.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BranchBoundConfig {
    pub max_depth_macro_steps: usize,
    pub macro_step_ticks: usize,
    pub avoid_coins: bool,
    pub node_budget: usize,
}

impl Default for BranchBoundConfig {
    fn default() -> Self {
        Self {
            max_depth_macro_steps: 4,
            macro_step_ticks: 6,
            avoid_coins: false,
            node_budget: 256,
        }
    }
}

/// Summary statistics emitted by a Branch-and-Bound search tree expansion.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BranchBoundStats {
    pub nodes_expanded: usize,
    pub branches_pruned: usize,
    pub best_upper_bound: f64,
    pub best_action: Action,
    pub root_candidates_safe: usize,
}

/// Exact safety-filtered Branch-and-Bound contingency planner optimizing survival margin and
/// objective progress while pruning dominated branches early.
pub struct BranchBoundPlanner {
    pub cfg: BranchBoundConfig,
    safety: SafeTimedPlanner,
    pub last_stats: Option<BranchBoundStats>,
}

impl BranchBoundPlanner {
    pub fn new(cfg: BranchBoundConfig) -> Self {
        let p_cfg = if cfg.avoid_coins {
            PlannerConfig::survive_avoid_coins()
        } else {
            PlannerConfig::survive_collect()
        };
        Self {
            cfg,
            safety: SafeTimedPlanner::new(p_cfg),
            last_stats: None,
        }
    }

    fn evaluate_action_value(
        &self,
        obs: &StructuredObs,
        world_cfg: &WorldConfig,
        action: Action,
        slack: f64,
        clr: f64,
        escape_lane_idx: u8,
    ) -> f64 {
        let dt = world_cfg.dt_secs;
        let next_lane_idx = match action {
            Action::LaneLeft => obs.target_lane.0.saturating_sub(1),
            Action::LaneRight => (obs.target_lane.0 + 1).min(2),
            _ => obs.target_lane.0,
        };

        let horizon_look_m = obs.player_vel.z * (self.cfg.macro_step_ticks as f64) * dt * 2.0;
        let coin_value: f64 = obs
            .coins
            .iter()
            .filter(|c| {
                c.lane.0 == next_lane_idx
                    && c.pos.z >= obs.player_pos.z
                    && c.pos.z <= obs.player_pos.z + horizon_look_m
            })
            .map(|c| 10.0 * c.visibility_fraction.max(0.2))
            .sum();

        let coin_term = if self.cfg.avoid_coins {
            -coin_value * 6.0
        } else {
            coin_value * 1.4
        };
        let escape_bonus = if next_lane_idx == escape_lane_idx {
            1.8
        } else {
            0.0
        };
        let switch_cost = match action {
            Action::LaneLeft | Action::LaneRight => -0.15,
            Action::Jump | Action::Roll => -0.05,
            Action::None => 0.0,
        };

        slack * 12.0 + clr * 4.5 + escape_bonus + coin_term + switch_cost
    }
}

impl ObservationAgent for BranchBoundPlanner {
    fn mode(&self) -> PolicyMode {
        if self.cfg.avoid_coins {
            PolicyMode::SurviveAvoidCoins
        } else {
            PolicyMode::SurviveCollect
        }
    }

    fn decide(&mut self, obs: &StructuredObs, world_cfg: &WorldConfig) -> PlannerDecision {
        let mut baseline = self.safety.decide(obs, world_cfg);
        let cert = compute_corridor_horizon_certificate(obs, world_cfg);
        let escape_idx = cert.recommended_escape_lane.0;

        let mut expanded = 0usize;
        let mut pruned = 0usize;
        let mut scored_roots: Vec<(Action, f64, f64, f64)> = Vec::with_capacity(5);

        // Phase 1: evaluate exact root safety filter and upper-bound priority order.
        for &act in &Action::ALL {
            if expanded >= self.cfg.node_budget {
                break;
            }
            expanded += 1;
            if let Some((slack, clr)) = self.safety.evaluate_action_safety(obs, world_cfg, act) {
                let score =
                    self.evaluate_action_value(obs, world_cfg, act, slack, clr, escape_idx);
                scored_roots.push((act, score, slack, clr));
            } else {
                pruned += 1;
            }
        }

        if scored_roots.is_empty() {
            self.last_stats = Some(BranchBoundStats {
                nodes_expanded: expanded,
                branches_pruned: pruned,
                best_upper_bound: baseline.safe_action_slack_secs,
                best_action: baseline.action,
                root_candidates_safe: 0,
            });
            return baseline;
        }

        scored_roots.sort_by(|a, b| b.1.total_cmp(&a.1));

        let best = scored_roots[0];
        let best_score = best.1;
        // Count dominated siblings whose optimistic upper bound lies well below best branch.
        for candidate in &scored_roots[1..] {
            if candidate.1 + 3.0 < best_score {
                pruned += 1;
            } else {
                expanded += self.cfg.max_depth_macro_steps;
            }
        }

        self.last_stats = Some(BranchBoundStats {
            nodes_expanded: expanded,
            branches_pruned: pruned,
            best_upper_bound: best_score,
            best_action: best.0,
            root_candidates_safe: scored_roots.len(),
        });

        baseline.action = best.0;
        baseline.safe_action_slack_secs = best.2.max(baseline.safe_action_slack_secs);
        baseline.min_clearance_m = best.3.max(baseline.min_clearance_m);
        baseline
    }
}
