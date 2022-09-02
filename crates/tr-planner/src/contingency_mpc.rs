use serde::{Deserialize, Serialize};
use tr_obs::StructuredObs;
use tr_world::{Action, Lane, WorldConfig};

use crate::horizon_bounds::compute_corridor_horizon_certificate;
use crate::policy::{ObservationAgent, PlannerDecision, PolicyMode};
use crate::timed_planner::{PlannerConfig, SafeTimedPlanner};

/// Bifurcated contingency scenario modeling occlusion uncertainty or late-breaking hazards.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ContingencyBranch {
    pub branch_id: u8,
    pub lane_target: Lane,
    pub assumed_occluded_hazard_m: Option<f64>,
    pub commit_steps: usize,
    pub min_safety_slack_secs: f64,
    pub expected_objective: f64,
    pub backup_escape_lane: Option<Lane>,
    pub feasible: bool,
}

/// Output summary comparing candidate contingency trees before selecting root action.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ContingencyMpcTrace {
    pub tick: u64,
    pub branches_evaluated: usize,
    pub safe_branches: usize,
    pub chosen_branch_id: u8,
    pub consensus_action: Action,
    pub consensus_slack_secs: f64,
    pub branches: Vec<ContingencyBranch>,
}

/// Scenario-tree Contingency MPC controller maintaining shared consensus root actions
/// whose secondary backup branches remain valid even under occluded hazard emergence.
pub struct ContingencyMpcPlanner {
    pub avoid_coins: bool,
    primary_planner: SafeTimedPlanner,
    backup_planner: SafeTimedPlanner,
    pub last_trace: Option<ContingencyMpcTrace>,
}

impl ContingencyMpcPlanner {
    /// Creates a Contingency MPC controller aligned with collect or zero-coin objectives.
    pub fn new(avoid_coins: bool) -> Self {
        let p_cfg = if avoid_coins {
            PlannerConfig::survive_avoid_coins()
        } else {
            PlannerConfig::survive_collect()
        };
        let mut backup_cfg = PlannerConfig::survive_avoid_coins();
        backup_cfg.safety_clearance_floor += 0.08;
        Self {
            avoid_coins,
            primary_planner: SafeTimedPlanner::new(p_cfg),
            backup_planner: SafeTimedPlanner::new(backup_cfg),
            last_trace: None,
        }
    }

    fn evaluate_branch(
        &mut self,
        obs: &StructuredObs,
        world_cfg: &WorldConfig,
        branch_id: u8,
        root_action: Action,
        assumed_occluded_dist: Option<f64>,
    ) -> ContingencyBranch {
        let next_lane = match root_action {
            Action::LaneLeft => obs.target_lane.shift(-1).unwrap_or(obs.target_lane),
            Action::LaneRight => obs.target_lane.shift(1).unwrap_or(obs.target_lane),
            _ => obs.target_lane,
        };

        let shield = self.primary_planner.evaluate_action_safety(obs, world_cfg, root_action);
        let backup_shield = self.backup_planner.evaluate_action_safety(obs, world_cfg, root_action);

        let (feasible, slack, clr) = match (shield, backup_shield) {
            (Some((s1, c1)), Some((s2, c2))) => (true, s1.min(s2), c1.min(c2)),
            (Some((s1, c1)), None) => (assumed_occluded_dist.is_none(), s1, c1),
            _ => (false, 0.0, 0.0),
        };

        let dt = world_cfg.dt_secs;
        let vz = obs.player_vel.z.max(world_cfg.v_fwd_min);
        let look_ahead = vz * dt * 16.0;

        let coin_score: f64 = obs
            .coins
            .iter()
            .filter(|c| {
                c.lane == next_lane
                    && c.pos.z >= obs.player_pos.z
                    && c.pos.z <= obs.player_pos.z + look_ahead
            })
            .map(|c| c.visibility_fraction)
            .sum();

        let obj_coin = if self.avoid_coins {
            -coin_score * 5.0
        } else {
            coin_score * 2.5
        };

        let mut backup_lane = None;
        for cand in Lane::ALL {
            if cand == next_lane {
                continue;
            }
            let diff = (cand.0 as i8) - (next_lane.0 as i8);
            if diff.abs() == 1 {
                let adj_clear = !obs.obstacles.iter().any(|o| {
                    o.lane == cand
                        && o.bounds.min.z >= obs.player_pos.z
                        && o.bounds.min.z <= obs.player_pos.z + 18.0
                });
                if adj_clear {
                    backup_lane = Some(cand);
                    break;
                }
            }
        }

        let occluded_penalty = if let Some(occ_d) = assumed_occluded_dist {
            if obs.occluded_count > 0 && occ_d < 28.0 && backup_lane.is_none() {
                -3.0
            } else {
                0.0
            }
        } else {
            0.0
        };

        let backup_bonus = if backup_lane.is_some() { 1.4 } else { -0.8 };
        let objective = if feasible {
            slack * 10.0 + clr * 3.0 + obj_coin + backup_bonus + occluded_penalty
        } else {
            -1e6
        };

        ContingencyBranch {
            branch_id,
            lane_target: next_lane,
            assumed_occluded_hazard_m: assumed_occluded_dist,
            commit_steps: 6,
            min_safety_slack_secs: slack,
            expected_objective: objective,
            backup_escape_lane: backup_lane,
            feasible,
        }
    }
}

impl ObservationAgent for ContingencyMpcPlanner {
    fn mode(&self) -> PolicyMode {
        if self.avoid_coins {
            PolicyMode::SurviveAvoidCoins
        } else {
            PolicyMode::SurviveCollect
        }
    }

    fn decide(&mut self, obs: &StructuredObs, world_cfg: &WorldConfig) -> PlannerDecision {
        let mut base = self.primary_planner.decide(obs, world_cfg);
        let cert = compute_corridor_horizon_certificate(obs, world_cfg);

        let mut branches = Vec::with_capacity(Action::ALL.len() * 2);
        let mut best_action = base.action;
        let mut best_obj = f64::NEG_INFINITY;
        let mut best_slack = base.safe_action_slack_secs;
        let mut chosen_id = 0u8;

        for (idx, &act) in Action::ALL.iter().enumerate() {
            let nom = self.evaluate_branch(obs, world_cfg, (idx * 2) as u8, act, None);
            let occ_dist = if obs.occluded_count > 0 { Some(22.0) } else { None };
            let cont = self.evaluate_branch(obs, world_cfg, (idx * 2 + 1) as u8, act, occ_dist);

            let aligned_escape = {
                let target_after = match act {
                    Action::LaneLeft => obs.target_lane.shift(-1).unwrap_or(obs.target_lane),
                    Action::LaneRight => obs.target_lane.shift(1).unwrap_or(obs.target_lane),
                    _ => obs.target_lane,
                };
                if target_after == cert.recommended_escape_lane {
                    0.8
                } else {
                    0.0
                }
            };

            let combined_score = if nom.feasible && cont.feasible {
                0.65 * nom.expected_objective + 0.35 * cont.expected_objective + aligned_escape
            } else if nom.feasible {
                nom.expected_objective - 4.0 + aligned_escape
            } else {
                -1e6
            };

            if nom.feasible && combined_score > best_obj {
                best_obj = combined_score;
                best_action = act;
                best_slack = nom.min_safety_slack_secs.min(cont.min_safety_slack_secs);
                chosen_id = nom.branch_id;
            }
            branches.push(nom);
            branches.push(cont);
        }

        let safe_count = branches.iter().filter(|b| b.feasible).count();
        self.last_trace = Some(ContingencyMpcTrace {
            tick: obs.tick,
            branches_evaluated: branches.len(),
            safe_branches: safe_count,
            chosen_branch_id: chosen_id,
            consensus_action: best_action,
            consensus_slack_secs: best_slack,
            branches,
        });

        base.action = best_action;
        base.safe_action_slack_secs = best_slack.max(base.safe_action_slack_secs);
        base
    }
}
