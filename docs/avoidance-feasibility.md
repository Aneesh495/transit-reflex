# Track Generation, Viability Witnesses, and Dual-Feasibility Prover

Transit Reflex eliminates confounding "unwinnable seed" or "forced-coin" artifacts through constructive, witness-verified procedural track generation (`crates/tr-gen`).

## Constrained Chunk Lifecycle

Each track chunk (`TrackChunk`, default length `36.0 m`) starts with a mandatory front entry lead buffer (`lead_buffer_m`) ensuring no static obstacle spawns closer than controller latency plus reaction distance from the chunk boundary (`audit_chunk_stream` enforces `lead_time_violations = 0`).

`ViabilityProver::certify_chunk` verifies every generated chunk by searching deterministic macro-schedules under the exact physics and latency contract:

1. **Survival Witness**: Computes a concrete collision-free trajectory traversing `[z_start, z_end]` without crashing and verifying clean handoff velocity and lane reachability to the next chunk (`OverlapGraph`, `audit_handoff_chain`).
2. **Dual-Feasible Coin Witness (`DifficultyStratum::DualFeasible`)**: Also proves the existence of a valid collision-free path collecting `0` coins along the chunk. If an initial random coin pattern blocks all zero-coin survival routes, the generator prunes or repositions only conflicting coins until both `collect` and `avoid` trajectories carry verified witnesses (`ChunkWitness`).
3. **Failure Taxonomy**: Intentionally impossible configurations (such as `PatternKind::ImpossibleFullWall`) or out-of-envelope latency budgets are rejected explicitly with structured `FailureTaxonomy` (`PhysicallyImpossibleSeed` vs `PolicyLoss`).

## Composite Adversarial Suite & Seed Census

- `adversarial_suite.rs` defines 8 reproducible multi-hazard stress patterns (`SlalomIntoTramGate`, `ElevatedDeckForkDrop`, `OccludedLowBehindExpress`, `DualConflictCoinsInPinch`, etc.), verifying survival and dual witnesses across all 8.
- `seed_census.rs` executes parallel Rayon sweeps across hundreds/thousands of candidate seeds to measure certification yield and dual-feasibility coverage without single-thread bottlenecks.
