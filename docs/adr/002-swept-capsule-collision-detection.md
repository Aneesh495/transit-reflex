# ADR-002: Swept Capsule vs. Axis-Aligned Bounding Box Continuous Collision Resolution

- Status: Accepted
- Date: 2026-12-06

## Context

In high-speed rail corridors where opposing trams close at `36 + 22 = 58 m/s` (`~0.97 m` per 60 Hz tick), discrete static intersection checks suffer from tunneling artifacts where the runner capsule passes completely through thin hurdles or oncoming vehicle fronts between ticks.

## Decision

All runner-to-obstacle collisions and near-miss clearance checks use exact continuous swept-capsule versus moving-AABB intersection (`swept_capsule_vs_aabb` in `crates/tr-math/src/geometry.rs`), computing exact Time-of-Impact (`toi in [0, 1]`), separation minimum, and surface contact normal. Sub-step parity is audited continuously against 480 Hz 8x refinement (`crates/tr-world/src/physics_substep.rs`).

## Consequences

1. Zero tunneling across fast opposing hazards (`ExpressTram`, `FreightCar`, `SweepDrone`).
2. Accurate minimum obstacle clearance metrics drive the 180-tick collision review buffer and near-miss telemetry without ad-hoc tolerances.
3. Conservative interval abstractions in `tr-safety` match the identical swept-hull semantics.
