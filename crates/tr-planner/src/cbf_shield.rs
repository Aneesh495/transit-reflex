use serde::{Deserialize, Serialize};
use tr_obs::StructuredObs;
use tr_world::{Action, WorldConfig};

use crate::policy::{ObservationAgent, PlannerDecision, PolicyMode};
use crate::timed_planner::{PlannerConfig, SafeTimedPlanner};

/// Control Barrier Function (CBF) safety shield wrapping any base `ObservationAgent`.
/// Evaluates discrete-time barrier slack of the base agent's proposed action and overrides
/// to the safest receding-horizon action whenever barrier slack drops below `min_barrier_slack_secs`.
pub struct CbfSafetyShield<A: ObservationAgent> {
    pub base_agent: A,
    pub safety_filter: SafeTimedPlanner,
    pub min_barrier_slack_secs: f64,
    pub override_count: u64,
    pub total_decisions: u64,
}

/// Shield diagnostic summary emitted alongside guarded decisions.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ShieldDiagnostics {
    pub total_decisions: u64,
    pub override_count: u64,
    pub override_rate: f64,
}

impl<A: ObservationAgent> CbfSafetyShield<A> {
    pub fn new(base_agent: A, min_barrier_slack_secs: f64) -> Self {
        Self {
            base_agent,
            safety_filter: SafeTimedPlanner::new(PlannerConfig::survive_collect()),
            min_barrier_slack_secs: min_barrier_slack_secs.max(0.0),
            override_count: 0,
            total_decisions: 0,
        }
    }

    pub fn diagnostics(&self) -> ShieldDiagnostics {
        ShieldDiagnostics {
            total_decisions: self.total_decisions,
            override_count: self.override_count,
            override_rate: if self.total_decisions == 0 {
                0.0
            } else {
                (self.override_count as f64) / (self.total_decisions as f64)
            },
        }
    }
}

impl<A: ObservationAgent> ObservationAgent for CbfSafetyShield<A> {
    fn mode(&self) -> PolicyMode {
        self.base_agent.mode()
    }

    fn decide(&mut self, obs: &StructuredObs, config: &WorldConfig) -> PlannerDecision {
        self.total_decisions += 1;
        let base_dec = self.base_agent.decide(obs, config);
        let safe_dec = self.safety_filter.decide(obs, config);

        // Verify whether base action survives the receding horizon with sufficient barrier slack
        // without discarding the safety filter's clearance margin.
        let base_is_safe = if base_dec.action == safe_dec.action {
            true
        } else if let Some((slack, clr)) =
            self.safety_filter
                .evaluate_action_safety(obs, config, base_dec.action)
        {
            slack >= self.min_barrier_slack_secs
                && clr >= 0.08
                && clr + 0.12 >= safe_dec.min_clearance_m
        } else {
            false
        };

        if base_is_safe {
            base_dec
        } else {
            self.override_count += 1;
            let mut overridden = safe_dec;
            overridden.mode = self.base_agent.mode();
            overridden.used_fallback = true;
            overridden
        }
    }
}

/// Evaluates arrival interval `[t_enter_secs, t_exit_secs]` for a visible obstacle relative to runner speed.
pub fn obstacle_arrival_interval_secs(
    player_z: f64,
    player_vz: f64,
    obs_z_min: f64,
    obs_z_max: f64,
    obs_vz: f64,
) -> Option<(f64, f64)> {
    let rel_v = player_vz - obs_vz;
    if rel_v <= 1e-6 || obs_z_max < player_z {
        return None;
    }
    let t_enter = ((obs_z_min - player_z) / rel_v).max(0.0);
    let t_exit = ((obs_z_max - player_z) / rel_v).max(t_enter);
    let _ = Action::None;
    Some((t_enter, t_exit))
}
