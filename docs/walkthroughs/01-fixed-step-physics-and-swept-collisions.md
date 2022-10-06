# Walkthrough 01: Deterministic Fixed-Step Physics and Swept Capsule Collision Resolution

This walkthrough traces a single corridor tick through the physics engine from queued actuator input to deterministic cryptographic state hashing.

## Execution Path

1. **Rational Fixed-Step Clock (`crates/tr-math/src/clock.rs`)**: `TickClock` advances strictly by `DT_NUM / DT_DEN` (`1/60` second) per step, preventing floating-point drift over long runs.
2. **Latency Parity Queue (`crates/tr-obs/src/structured.rs`)**: `LatencyBuffer::push_and_pop` delays both human and autonomous controller actions by exact `control_latency_ticks` (`2` ticks default) before they reach `step_world`.
3. **One-Way Fork Validation (`crates/tr-world/src/entities.rs`)**: Before initiating a lane shift, `OneWayFork::blocks_transition` checks longitudinal overlap `[z_start, z_end]` and directional `allowed_dir` across seam `0` or `1`, emitting `TickEvent::ForkTransitionBlocked` when forbidden.
4. **Ramp, Deck, and Gap Elevation (`crates/tr-world/src/entities.rs`)**: `SurfaceSegment::elevation_at` evaluates linear slope interpolation across ramps (`SurfaceKind::Ramp`), elevated platform tops (`ElevatedDeck`), and gap drop boundaries (`DeckGap`).
5. **Swept Collision & Near-Miss Check (`crates/tr-math/src/geometry.rs`)**: `swept_capsule_vs_aabb` interpolates both runner capsule endpoints `(c0 -> c1)` and moving obstacle bounds `(b0 -> b1)` across continuous `tau in [0, 1]`, capturing tunnel-free impacts (`CrashInfo`) and tight near-misses (`<= 0.45 m`).
6. **Sub-Step 480 Hz Parity Audit (`crates/tr-world/src/physics_substep.rs`)**: `audit_480hz_substep_parity` cross-checks 60 Hz swept kinematics against 8x finer integration (`480 Hz`) to confirm impact verdict equivalence and tight positional agreement.
