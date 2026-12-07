//! Receding-horizon safe timed lane planner, baseline policies, privileged oracle,
//! and Collect-vs-Avoid route comparison for Transit Reflex.

pub mod arrival_intervals;
pub mod cbf_shield;
pub mod comparator;
pub mod mcts_planner;
pub mod oracle;
pub mod pixel_agent;
pub mod policy;
pub mod timed_planner;
pub mod trajectory_eval;

pub use arrival_intervals::{
    build_lane_arrival_schedule, lane_posture_safe_at_time, ArrivalWindow, LaneArrivalSchedule,
};
pub use cbf_shield::{obstacle_arrival_interval_secs, CbfSafetyShield, ShieldDiagnostics};
pub use mcts_planner::{MctsConfig, MctsSafetyPlanner};
pub use trajectory_eval::{evaluate_pareto_frontier, ParetoFrontier, TrajectoryCandidate};
pub use comparator::{compare_collect_vs_avoid, measure_oracle_regret, RegretAttributionReport};
pub use oracle::{PrivilegedOracle, RouteComparisonReport};
pub use pixel_agent::PixelFrameAgent;
pub use policy::{ObservationAgent, OracleEvaluator, PlannerDecision, PolicyMode};
pub use timed_planner::{
    CenterBaseline, GreedyReflexBaseline, PlannerConfig, SafeTimedPlanner,
};
