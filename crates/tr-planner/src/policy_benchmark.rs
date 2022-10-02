use std::time::Instant;

use serde::{Deserialize, Serialize};
use tr_obs::StructuredObs;
use tr_world::{Action, WorldConfig};

use crate::branch_bound::{BranchBoundConfig, BranchBoundPlanner};
use crate::contingency_mpc::ContingencyMpcPlanner;
use crate::policy::ObservationAgent;
use crate::risk_sensitive::CvarRiskPlanner;
use crate::timed_planner::{PlannerConfig, SafeTimedPlanner};

/// Decision latency and agreement benchmark record for one planner variant.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PlannerLatencyStats {
    pub label: String,
    pub iterations: usize,
    pub mean_us_per_decision: f64,
    pub last_action: Action,
    pub last_slack_secs: f64,
}

/// Cross-planner micro-benchmark summary on identical observations.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PlannerLatencyReport {
    pub entries: Vec<PlannerLatencyStats>,
    pub budget_60hz_us: f64,
    pub all_within_realtime_budget: bool,
}

/// Benchmarks per-tick decision compute cost across SafeTimedPlanner, BranchBound, ContingencyMPC, and CVaR.
pub fn benchmark_planner_decision_latency(
    obs: &StructuredObs,
    iterations: usize,
    world_cfg: &WorldConfig,
) -> PlannerLatencyReport {
    let iters = iterations.max(1);
    let mut planners: Vec<(&'static str, Box<dyn ObservationAgent>)> = vec![
        ("safe-timed-collect", Box::new(SafeTimedPlanner::new(PlannerConfig::survive_collect()))),
        ("safe-timed-avoid", Box::new(SafeTimedPlanner::new(PlannerConfig::survive_avoid_coins()))),
        ("branch-bound", Box::new(BranchBoundPlanner::new(BranchBoundConfig::default()))),
        ("contingency-mpc", Box::new(ContingencyMpcPlanner::new(false))),
        ("cvar-risk", Box::new(CvarRiskPlanner::new(false, 0.4))),
    ];

    let mut entries = Vec::with_capacity(planners.len());
    let budget_60hz_us = 1_000_000.0 / 60.0;
    let mut all_ok = true;

    for (label, agent) in &mut planners {
        let t0 = Instant::now();
        let mut last_act = Action::None;
        let mut last_slack = 0.0;
        for _ in 0..iters {
            let d = agent.decide(obs, world_cfg);
            last_act = d.action;
            last_slack = d.safe_action_slack_secs;
        }
        let elapsed_us = t0.elapsed().as_secs_f64() * 1_000_000.0;
        let mean_us = elapsed_us / (iters as f64);
        if mean_us >= budget_60hz_us {
            all_ok = false;
        }
        entries.push(PlannerLatencyStats {
            label: (*label).to_string(),
            iterations: iters,
            mean_us_per_decision: mean_us,
            last_action: last_act,
            last_slack_secs: last_slack,
        });
    }

    PlannerLatencyReport {
        entries,
        budget_60hz_us,
        all_within_realtime_budget: all_ok,
    }
}
