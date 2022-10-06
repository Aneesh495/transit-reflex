# ADR-009: Independent Decoupled Verifier and Six Semantic Negative Controls

- Status: Accepted
- Date: 2026-12-06

## Context

Hash-only manifest checks verify byte integrity on disk, yet remain blind to semantic bugs such as swapped collect/avoid metrics, deleted collision events, altered replay actions, impossible wall-clock speeds, or falsified git commit identities even when hashes are recomputed.

## Decision

`crates/tr-verify` provides an independent verifier (`EvidenceVerifier`) completely decoupled from evidence emission. It independently re-simulates replays from tick 0 (`tr-replay`), validates physics invariants (`independent_physics.rs`), checks 1x vs 4x step stability (`differential_oracle.rs`), enforces 12 audit rules (`audit_rules.rs`), and executes 6 mutated semantic negative controls (`neg_controls_ext.rs`) with recomputed manifest SHA-256 hashes.

## Consequences

1. Every release gate requires all 6 negative controls to be caught cleanly with specific semantic rejection codes (`VerificationFailureKind`).
2. Signed compliance attestations (`report_bundle.rs`) tie verification, differential checks, and negative control outcomes together via a consolidated digest.
