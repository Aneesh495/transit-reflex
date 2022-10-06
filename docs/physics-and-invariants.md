# Physics Continuity and Formal Safety Invariants

Transit Reflex couples exact continuous collision resolution with a conservative formal safety shield so safety guarantees hold uniformly across all planners and boundary transitions.

## Continuous Collision Model

At every fixed tick (`dt = 1/60 s`):

1. Runner state advances along `(x, y, z)` using piecewise-constant discrete velocity/acceleration transitions.
2. Each obstacle `O` integrates linearly across `[t, t + dt]` along `O.velocity`.
3. `swept_capsule_vs_aabb(c0, c1, b0, b1)` solves exact continuous separating-axis / swept Minkowski intervals across `tau in [0, 1]`.
4. Impacts (`min_clearance <= 0.0`) record exact `CrashReason` (`ObstacleImpact`, `ForkWallImpact`, `RampFrontWallImpact`, `DeckGapFall`), Time-of-Impact (`toi`), and surface normal. Non-fatal passes within `0.45 m` emit `TickEvent::NearMiss`.
5. `audit_480hz_substep_parity` re-simulates test trajectories at `480 Hz` (`8x` refinement) to confirm identical collision verdicts and sub-5 cm trajectory drift.

## Abstract Conservatism Theorem

Let `A(S)` denote the conservative interval abstraction (`crates/tr-safety/src/abstraction.rs`) of concrete state `S` inside the declared domain `D` (`check_domain_scope`: finite kinematics, `v_fwd in [v_fwd_min, v_fwd_max]`, `latency <= declared_max`, `|x| <= CORRIDOR_HALF_WIDTH`). For every admissible action sequence `u`:

- Any transition whose concrete swept trajectory collides with a hazard inside `D` is mapped by `check_abstract_step_safety` to **unsafe**.
- Therefore **False-Safe Violations = 0** across all 5 regulator boundary classes (`LaneSwitchEdge`, `JumpLaunchAndApexEdge`, `RollEntryAndExitEdge`, `RampSlopeAndDeckEdge`, `HighSpeedSweptTramEdge`).
- Out-of-scope states are explicitly surfaced via `OutOfScopeReason` instead of producing silent unsound certificates.

Complementing `AbstractState` interval boxes, `tr-safety` propagates `Zonotope3` uncertainty sets, 2D convex longitudinal `PolytopeTubeSlice` corridors, discrete Control Barrier Function (`cbf_certificate.rs`) attenuation checks (`h(x_{t+1}) >= (1 - alpha) h(x_t)`), and depth-bounded escape reachability BFS (`verify_escape_reachability_tree`).
