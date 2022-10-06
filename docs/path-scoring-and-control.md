# Path Scoring, Safe Control, and Learned Policies

All scorable Transit Reflex agents share one hard invariant: actions violating the receding-horizon safety shield or domain scope are filtered out prior to objective scoring (`crates/tr-planner`, `crates/tr-learned`).

## Receding-Horizon Classical Planners

- **`SafeTimedPlanner`**: Forward beam search over discrete macro-action schedules respecting `LatencyBuffer::pending()`, bucket deduplication `(lane, posture, grounded, roll_rem / 10)`, swept obstacle clearances, one-way fork legality, and ramp/deck heights.
  - `SurviveCollect`: Applies positive coin collection reward inside safe margins.
  - `SurviveAvoidCoins`: Applies high coin proximity penalty while keeping survival slack above safety thresholds.
- **`BranchBoundPlanner`**: Contingency tree solver with upper-bound sibling pruning guided by `CorridorHorizonCertificate`.
- **`DpCorridorSolver`**: Dynamic programming value iteration over finite longitudinal corridor buckets.
- **`MctsSafetyPlanner`**: UCT Monte Carlo Tree Search restricted cleanly to shield-certified root actions.
- **`GreedyReflexBaseline` & `CenterBaseline`**: Deliberately non-lookahead comparison baselines demonstrating why multi-step receding-horizon planning is necessary around staggered trams and forks.
- **`PrivilegedOracle` (`OracleEvaluator` only)**: Accesses full future horizon truth strictly for offline regret attribution (`measure_oracle_regret`); excluded structurally from `ObservationAgent`.

## Pure-Rust Learned Policies (`tr-learned`)

- **`LearnedScorerNet`**: `36 -> 48 -> 48 -> 5` ReLU MLP trained in deterministic Rust using `AdamW`, trained only on `StructuredObs` features from explicit training seeds (`dataset_sha256` & `weights_sha256` tracked).
- **`LinearQBaseline`**: Closed-form Cholesky/QR ridge regression classifier serving as a strictly simpler convex reference baseline (`linear_q_baseline.rs`).
- **Curriculum, DAgger, Ensembles, & Temperature Scaling**: `curriculum.rs`, `trajectory_scorer.rs`, `ensemble_policy.rs`, `hyperparam_sweep.rs`, and `distillation.rs` quantify generalization, Expected Calibration Error (ECE), Brier score, and ensemble disagreement on held-out seeds.
