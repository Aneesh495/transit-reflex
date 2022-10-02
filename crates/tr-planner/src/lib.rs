//! Receding-horizon safe timed lane planner, baseline policies, privileged oracle,
//! and Collect-vs-Avoid route comparison for Transit Reflex.

pub mod arrival_intervals;
pub mod branch_bound;
pub mod cbf_shield;
pub mod coin_graph;
pub mod coin_value_heatmap;
pub mod comparator;
pub mod contingency_mpc;
pub mod dp_grid_solver;
pub mod horizon_bounds;
pub mod mcts_planner;
pub mod multi_objective_pareto;
pub mod oracle;
pub mod pixel_agent;
pub mod policy;
pub mod policy_benchmark;
pub mod risk_sensitive;
pub mod timed_planner;
pub mod trajectory_eval;

pub use arrival_intervals::{
    build_lane_arrival_schedule, lane_posture_safe_at_time, ArrivalWindow, LaneArrivalSchedule,
};
pub use branch_bound::{BranchBoundConfig, BranchBoundPlanner, BranchBoundStats};
pub use cbf_shield::{obstacle_arrival_interval_secs, CbfSafetyShield, ShieldDiagnostics};
pub use coin_graph::{analyze_coin_opportunity_dag, CoinDagAnalysis, CoinDagEdge, CoinDagNode};
pub use coin_value_heatmap::{compute_corridor_coin_heatmap, CorridorValueHeatmap, HeatmapCell};
pub use comparator::{compare_collect_vs_avoid, measure_oracle_regret, RegretAttributionReport};
pub use contingency_mpc::{ContingencyBranch, ContingencyMpcPlanner, ContingencyMpcTrace};
pub use dp_grid_solver::{DpCorridorSolver, DpSolverConfig, DpValueSummary};
pub use horizon_bounds::{
    action_matches_escape_lane, analyze_fork_feasibility, certify_obstacle_reaction_bound,
    compute_corridor_horizon_certificate, minimum_maneuver_duration_secs,
    prove_coin_conflict_lower_bound, CoinConflictLowerBound, CorridorHorizonCertificate,
    ForkFeasibilityWindow, ReactionBoundCertificate,
};
pub use mcts_planner::{MctsConfig, MctsSafetyPlanner};
pub use multi_objective_pareto::{
    compute_action_pareto_front, MultiObjectiveParetoReport, ParetoPoint4D,
};
pub use trajectory_eval::{evaluate_pareto_frontier, ParetoFrontier, TrajectoryCandidate};
pub use oracle::{PrivilegedOracle, RouteComparisonReport};
pub use pixel_agent::PixelFrameAgent;
pub use policy::{ObservationAgent, OracleEvaluator, PlannerDecision, PolicyMode};
pub use policy_benchmark::{
    benchmark_planner_decision_latency, PlannerLatencyReport, PlannerLatencyStats,
};
pub use risk_sensitive::{ActionRiskProfile, CvarDecisionTrace, CvarRiskPlanner};
pub use timed_planner::{
    CenterBaseline, GreedyReflexBaseline, PlannerConfig, SafeTimedPlanner,
};
