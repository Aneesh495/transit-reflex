use serde::{Deserialize, Serialize};
use tr_obs::StructuredObs;
use tr_world::{Action, WorldConfig};

use crate::policy::{ObservationAgent, PlannerDecision, PolicyMode};
use crate::timed_planner::{PlannerConfig, SafeTimedPlanner};

/// Evaluated CVaR risk profile for one admissible action across perturbed closing speeds.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ActionRiskProfile {
    pub action: Action,
    pub nominal_slack_secs: f64,
    pub worst_case_slack_secs: f64,
    pub cvar_alpha_slack_secs: f64,
    pub min_clearance_m: f64,
    pub coin_bonus: f64,
    pub total_utility: f64,
}

/// Complete risk-sensitive decision snapshot recorded per tick by `CvarRiskPlanner`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CvarDecisionTrace {
    pub tick: u64,
    pub tail_alpha: f64,
    pub selected_action: Action,
    pub profiles: Vec<ActionRiskProfile>,
}

/// Tail-risk (Conditional Value at Risk) planner evaluating each candidate action over a discrete
/// ensemble of bounded opposing-vehicle velocity perturbations and observation range jitter.
pub struct CvarRiskPlanner {
    pub avoid_coins: bool,
    pub tail_alpha: f64,
    base_planner: SafeTimedPlanner,
    pub last_trace: Option<CvarDecisionTrace>,
}

impl CvarRiskPlanner {
    /// Creates a CVaR-alpha risk-sensitive planner (`alpha in (0, 1]`, lower is more conservative).
    pub fn new(avoid_coins: bool, tail_alpha: f64) -> Self {
        let cfg = if avoid_coins {
            PlannerConfig::survive_avoid_coins()
        } else {
            PlannerConfig::survive_collect()
        };
        Self {
            avoid_coins,
            tail_alpha: tail_alpha.clamp(0.1, 1.0),
            base_planner: SafeTimedPlanner::new(cfg),
            last_trace: None,
        }
    }

    fn perturbed_slacks(&mut self, obs: &StructuredObs, world_cfg: &WorldConfig, act: Action) -> Vec<(f64, f64)> {
        let shifts = [0.0f64, -3.5, 3.5, -1.5, 1.5];
        let mut out = Vec::with_capacity(shifts.len());
        for &dv in &shifts {
            let mut p_obs = obs.clone();
            for ob in &mut p_obs.obstacles {
                if ob.kind.is_moving() {
                    ob.velocity.z += dv;
                }
                // Shift longitudinal uncertainty by +/- 0.35 m proportional to sign(dv).
                let dz = dv * 0.08;
                ob.bounds.min.z += dz;
                ob.bounds.max.z += dz;
            }
            if let Some((slack, clr)) = self.base_planner.evaluate_action_safety(&p_obs, world_cfg, act) {
                out.push((slack, clr));
            } else {
                out.push((0.0, 0.0));
            }
        }
        out
    }

    fn compute_cvar(samples: &[f64], alpha: f64) -> f64 {
        if samples.is_empty() {
            return 0.0;
        }
        let mut sorted = samples.to_vec();
        sorted.sort_by(|a, b| a.total_cmp(b));
        let k = ((sorted.len() as f64) * alpha).ceil().max(1.0) as usize;
        let tail = &sorted[..k.min(sorted.len())];
        tail.iter().sum::<f64>() / (tail.len() as f64)
    }
}

impl ObservationAgent for CvarRiskPlanner {
    fn mode(&self) -> PolicyMode {
        if self.avoid_coins {
            PolicyMode::SurviveAvoidCoins
        } else {
            PolicyMode::SurviveCollect
        }
    }

    fn decide(&mut self, obs: &StructuredObs, world_cfg: &WorldConfig) -> PlannerDecision {
        let mut base = self.base_planner.decide(obs, world_cfg);
        let mut profiles = Vec::with_capacity(Action::ALL.len());
        let vz = obs.player_vel.z.max(world_cfg.v_fwd_min);
        let look_ahead = vz * world_cfg.dt_secs * 18.0;

        for &act in &Action::ALL {
            if self.base_planner.evaluate_action_safety(obs, world_cfg, act).is_none() {
                continue;
            }
            let samples = self.perturbed_slacks(obs, world_cfg, act);
            let nom_slack = samples[0].0;
            let slacks: Vec<f64> = samples.iter().map(|s| s.0).collect();
            let worst = slacks.iter().copied().fold(f64::INFINITY, f64::min);
            let cvar = Self::compute_cvar(&slacks, self.tail_alpha);
            let min_clr = samples.iter().map(|s| s.1).fold(f64::INFINITY, f64::min);

            let next_lane = match act {
                Action::LaneLeft => obs.target_lane.shift(-1).unwrap_or(obs.target_lane),
                Action::LaneRight => obs.target_lane.shift(1).unwrap_or(obs.target_lane),
                _ => obs.target_lane,
            };
            let coin_mass: f64 = obs
                .coins
                .iter()
                .filter(|c| {
                    c.lane == next_lane
                        && c.pos.z >= obs.player_pos.z
                        && c.pos.z <= obs.player_pos.z + look_ahead
                })
                .map(|c| c.visibility_fraction)
                .sum();
            let coin_bonus = if self.avoid_coins {
                -coin_mass * 5.0
            } else {
                coin_mass * 1.8
            };
            let switch_pen = match act {
                Action::LaneLeft | Action::LaneRight => -0.12,
                Action::Jump | Action::Roll => -0.05,
                Action::None => 0.0,
            };
            let utility = cvar * 14.0 + min_clr * 3.0 + coin_bonus + switch_pen;

            profiles.push(ActionRiskProfile {
                action: act,
                nominal_slack_secs: nom_slack,
                worst_case_slack_secs: worst,
                cvar_alpha_slack_secs: cvar,
                min_clearance_m: min_clr,
                coin_bonus,
                total_utility: utility,
            });
        }

        if let Some(best) = profiles.iter().max_by(|a, b| a.total_utility.total_cmp(&b.total_utility)) {
            base.action = best.action;
            base.safe_action_slack_secs = best.cvar_alpha_slack_secs.max(0.0);
            base.min_clearance_m = best.min_clearance_m;
            self.last_trace = Some(CvarDecisionTrace {
                tick: obs.tick,
                tail_alpha: self.tail_alpha,
                selected_action: best.action,
                profiles,
            });
        }

        base
    }
}
