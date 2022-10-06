# ADR-006: Witness-Carrying Viability and Dual-Feasibility Chunk Generation

- Status: Accepted
- Date: 2026-12-06

## Context

Naive procedural obstacle placement frequently spawns impossible walls, unfair ramp-end traps, or unintended coin placements where avoiding coins is physically impossible while surviving. Benchmarks comparing `SurviveCollect` and `SurviveAvoidCoins` become confounded if routes force unavoidable coin pickups.

## Decision

Every chunk emitted by `ChunkGenerator` under `Standard` and `DualFeasible` strata (`crates/tr-gen/src/viability.rs`) is validated by an explicit `ViabilityProver` witness simulation before emission. In `DualFeasible` mode, chunks must simultaneously carry both a collision-free collecting witness trajectory and a zero-coin survival witness trajectory under the full control-latency contract.

## Consequences

1. Zero uncertified impossible chunks enter held-out `DualFeasible` evaluation seeds.
2. `CoinPlacementKind` distinguishes `OptionalSafe`, `RiskReward`, and `DualConflict` placements for causal regret attribution.
3. Impossible seeds (such as `PatternKind::ImpossibleFullWall`) are rejected and logged with structured `FailureTaxonomy`.
