# ADR-007: Receding-Horizon Beam Search and Branch-and-Bound Contingency Control

- Status: Accepted
- Date: 2026-12-06

## Context

Greedy single-step hazard avoidance frequently paints an agent into a dead-end behind multi-lane staggered trams or one-way forks, while full brute-force search over continuous trajectories at 60 Hz is computationally infeasible.

## Decision

`SafeTimedPlanner` (`crates/tr-planner/src/timed_planner.rs`) executes a receding-horizon beam search over discrete macro-action schedules conditioned cleanly on pending queued latency actions. Safe trajectories are scored uniformly by parameterized weights (`PlannerConfig`) supporting `SurviveCollect` and `SurviveAvoidCoins` without altering safety shield hard constraints. Complementary `BranchBoundPlanner`, `DpCorridorSolver`, and `MctsSafetyPlanner` share the identical safety shield.

## Consequences

1. Collect-vs-Avoid objective alignment emerges purely through trajectory scoring weights inside a shared safe envelope.
2. Beam deduplication buckets `(lane, posture, ground, roll_rem / 10)` prevent pruning active crouch clearances prematurely.
3. Minimum clearance and safety slack metrics stream live into the 3D UI prediction overlay.
