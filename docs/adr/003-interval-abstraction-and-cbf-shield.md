# ADR-003: Discrete Interval Abstraction and Zonotope Conservative Safety Shield

- Status: Accepted
- Date: 2026-12-06

## Context

Planners operating under multi-tick actuator latency and quantized state transitions require mathematically grounded collision guarantees. Ad-hoc safety heuristics cannot certify zero false-safe transitions along edge boundaries (lane-switch midpoints, jump apexes, roll exits, and ramp ends).

## Decision

`crates/tr-safety` abstracts continuous 3D kinematics into outer-approximating 3D interval hulls (`Box3Interval`), linear-propagated zonotopes (`Zonotope3`), and 2D convex longitudinal safe polytope tubes (`polytope_reach.rs`), coupled with discrete Control Barrier Function (`cbf_certificate.rs`) and reachability-tree verification (`reachability_tree.rs`). Whenever continuous physics reports an unsafe transition within bounded parameter scope, the abstract guard must never report it as safe (`0` false-safe violations).

## Consequences

1. `audit_regulator_edges` and `run_boundary_manifold_fuzz` enforce zero false-safe tolerance continuously across all 5 regulator boundary classes.
2. Out-of-scope states (excess speed, excess latency, out-of-corridor x) are explicitly classified and rejected rather than silently mis-certified.
3. The receding-horizon planner queries the exact shield per macro-step.
