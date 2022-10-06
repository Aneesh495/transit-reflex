# ADR-001: Fixed-Step 60 Hz Deterministic Simulation Clock

- Status: Accepted
- Date: 2026-12-06

## Context

End-to-end endless-runner planning and interval verification require bit-identical state reproduction across replays, checkpoints, and hardware platforms. Variable wall-clock `dt` integration introduces non-deterministic floating-point drift, missed high-speed collisions, and fragile checkpoint recovery.

## Decision

Transit Reflex fixes simulation progression at exact rational increments `DT = 1/60` second (`crates/tr-math/src/clock.rs`), tracking simulation time as an integer `u64` tick counter rather than accumulating floating-point seconds. All PRNG seeds are deterministically derived from hierarchical `(base_seed, chunk_index, entity_salt)` tuples using `SplitMix64` and `Pcg64`.

## Consequences

1. Any trajectory, checkpoint, or replay stream (`crates/tr-replay`) reproduces identically across OS and CPU architectures.
2. Live server playback maintains real-time synchronization by accumulating wall time cleanly and clamping frame catch-up without altering logical step sizes.
3. Verification tools (`crates/tr-verify`) can independently re-execute any trace from tick zero and check exact SHA-256 state hash equality at every anchor.
