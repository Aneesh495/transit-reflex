# Kestrel-04 Rail Corridor Domain Specification

Transit Reflex evaluates real-time autonomous evasion and multi-objective route choice inside `Kestrel-04`, an original high-speed three-lane automated freight viaduct.

## Coordinate Convention and Kinematics

- **Lanes (`Lane(0..=2)`)**: Left (`x = -2.5 m`), Center (`x = 0.0 m`), Right (`x = +2.5 m`). Total corridor half-width `CORRIDOR_HALF_WIDTH = 3.75 m`.
- **Discrete Controls (`Action`)**: `None (0)`, `LaneLeft (1)`, `LaneRight (2)`, `Jump (3)`, `Roll (4)`.
- **Actuator Latency (`control_latency_ticks = 2`)**: All controllers pass inputs through a `2`-tick (`33.3 ms`) FIFO delay queue at `60 Hz`.
- **Forward Speed Bounds**: Acceleration increases progress speed gradually within declared proof domain `[v_fwd_min, v_fwd_max]` (`[18.0, 32.0] m/s` default).
- **Vertical & Crouch Dynamics**:
  - Standing capsule: radius `0.35 m`, height `1.75 m`.
  - Rolling (crouch) capsule: height `0.85 m` for `roll_duration_ticks = 28` (plus fast-fall downward velocity when triggered mid-air).
  - Coyote grace window: `coyote_ticks = 6` (`100 ms`) after leaving an elevated surface.

## Corridor Archetypes and Surfaces

| Element | Geometry / Behavior | Primary Resolution Actions |
| --- | --- | --- |
| `LowHurdle` | Static low barrier (`y <= 1.05 m`) | `Jump` or lane switch |
| `HighGantry` | Overhead crossbar (`y in [1.10, 3.20] m`) | `Roll` under or lane switch |
| `FullPillar` | Full-height occluding structural column | Lane switch or elevated bypass |
| `ForkDivider` | Structural divider anchored at one-way switches | Anticipate legal seam crossing |
| `ExpressTram` | High-speed oncoming passenger unit with walkable roof | Lane switch or ascend ramp onto deck |
| `FreightCar` | Medium-speed oncoming freight consist with walkable roof | Lane switch or ascend ramp onto deck |
| `SweepDrone` | Fast autonomous inspection drone patrolling lower lanes | Timed jump, roll, or lane switch |
| `Ramp` / `ElevatedDeck` | Sloped access onto upper guideways over `DeckGap` drops | Maintain lane or jump across gap |
| `OneWayFork` | Seam (`0` or `1`) allowing only left-to-right or right-to-left swaps | Switch prior to `[z_start, z_end]` |

## Difficulty Strata

- `Calm`: Gentle obstacle density and generous reaction pockets for baseline calibration.
- `Standard`: Full mix of hurdles, overhead gantries, moving trams, ramps, and forks.
- `Adversarial`: Stress archetypes (`DifferentialSpeedPinch`, `OccludedBehindTram`, `RampEndingHazard`, `SimultaneousHeadroomFloor`) testing tight safety margins.
- `DualFeasible`: Certified chunks guaranteed by `ViabilityProver` to admit **both** a collision-free collecting witness **and** a zero-coin survival witness under control latency.
