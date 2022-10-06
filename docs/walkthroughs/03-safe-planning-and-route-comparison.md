# Walkthrough 03: Receding-Horizon Planning, Branch-and-Bound, and Collect-vs-Avoid Route Comparison

This walkthrough traces how safe controllers optimize coin collection vs zero-coin avoidance under shared safety bounds and measure regret against the non-scorable `PrivilegedOracle`.

## Planning and Comparison Flow

1. **Horizon Reaction Bounds (`crates/tr-planner/src/horizon_bounds.rs`)**: `compute_corridor_horizon_certificate` computes analytical closing-speed evasion margins, fork exit masks (`ForkFeasibilityWindow`), and per-coin conflict lower bounds (`CoinConflictLowerBound`).
2. **CBF Safety Shield (`crates/tr-planner/src/cbf_shield.rs`)**: Candidate macro-actions are verified against forward abstract/swept tubes so trajectories violating clearance thresholds are filtered before scoring.
3. **Trajectory Search (`crates/tr-planner/src/timed_planner.rs`, `branch_bound.rs`, `dp_grid_solver.rs`, `mcts_planner.rs`)**: `SafeTimedPlanner` searches across pending latency buffers with bucket deduplication `(lane, posture, grounded, roll_rem / 10)`. Both `SurviveCollect` and `SurviveAvoidCoins` execute identical safety logic and diverge purely through objective weights (`PlannerConfig::survive_collect` vs `survive_avoid_coins`).
4. **Collect vs Avoid Comparison (`crates/tr-planner/src/comparator.rs`)**: `compare_collect_vs_avoid` evaluates paired seeds under `DifficultyStratum::DualFeasible`, recording exact divergence ticks, coin counts, minimum safety slack, and unavoidable route conflicts.
5. **Oracle Regret Attribution (`crates/tr-planner/src/oracle.rs`)**: `PrivilegedOracle` implements `OracleEvaluator` (not `ObservationAgent`) to establish an offline hindsight upper bound for causal regret attribution (latency vs occlusion vs horizon limits).
