//! Receding-horizon safe timed lane planner, baseline policies, privileged oracle,
//! and Collect-vs-Avoid route comparison for Transit Reflex.

pub mod comparator;
pub mod oracle;
pub mod pixel_agent;
pub mod policy;
pub mod timed_planner;

pub use comparator::{compare_collect_vs_avoid, measure_oracle_regret, RegretAttributionReport};
pub use oracle::{PrivilegedOracle, RouteComparisonReport};
pub use pixel_agent::PixelFrameAgent;
pub use policy::{ObservationAgent, OracleEvaluator, PlannerDecision, PolicyMode};
pub use timed_planner::{
    CenterBaseline, GreedyReflexBaseline, PlannerConfig, SafeTimedPlanner,
};
