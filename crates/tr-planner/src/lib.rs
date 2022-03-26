//! Receding-horizon safe timed lane planner, baseline policies, privileged oracle,
//! and Collect-vs-Avoid route comparison for Transit Reflex.

pub mod oracle;
pub mod policy;
pub mod timed_planner;

pub use oracle::{PrivilegedOracle, RouteComparisonReport};
pub use policy::{ObservationAgent, OracleEvaluator, PlannerDecision, PolicyMode};
pub use timed_planner::{
    CenterBaseline, GreedyReflexBaseline, PlannerConfig, SafeTimedPlanner,
};
