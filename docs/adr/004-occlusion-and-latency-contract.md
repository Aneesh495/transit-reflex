# ADR-004: Occlusion-Limited Observation Contract and Latency Parity Buffer

- Status: Accepted
- Date: 2026-12-06

## Context

Endless-runner controllers can achieve misleading benchmark numbers by inspecting future obstacles hidden behind foreground express trams, reading uncapped infinite chunk streams, or bypassing realistic actuation delay. Fair comparison demands identical sensor and actuator contracts across Classical, Learned, Pixel-Vision, and Human players.

## Decision

All non-oracle controllers consume only `StructuredObs` (`crates/tr-obs/src/structured.rs`) or rendered `84x64` `PixelFrame` observations (`crates/tr-obs/src/pixels.rs`), both filtered by `FrustumSensor` line-of-sight occlusion raycasting (`horizon_m = 68.0 m`) and routed through an identical FIFO `LatencyBuffer` (`control_latency_ticks = 2`). `PrivilegedOracle` implements only `OracleEvaluator` and is structurally excluded from `ObservationAgent` scoring.

## Consequences

1. Hidden obstacles behind tall `ExpressTram` or `FullPillar` occluders are stripped from structured observations until exposed laterally.
2. Any attempt to feed `PrivilegedOracle` into agent scoring fails type checks and runtime contract enforcement (`PolicyMode::is_scoring_eligible()`).
3. Feature extraction (`tr-learned/src/features.rs`) verifies zero occluded-obstacle leakage via property tests.
