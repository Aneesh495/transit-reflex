# Walkthrough 04: Atomic Checkpoint Capture, Recovery, and Decoupled Evidence Verification

This walkthrough documents how live sessions and batch acceptance runs guarantee crash-safe checkpoints and resist forged manifests through semantic verification.

## Checkpoint & Verification Flow

1. **Live Session & Review Buffer (`crates/tr-server/src/session.rs`, `session_recorder.rs`)**: `LiveSession::step_tick` advances 60 Hz world state, appends frames to the 180-tick `CollisionReviewBuffer` and `SessionTraceRecorder`, and computes per-tick cryptographic SHA-256 hashes.
2. **Atomic Checkpoint Write (`crates/tr-world/src/checkpoint.rs`)**: `WorldCheckpoint::capture` bundles complete deterministic player/world state and seals it with `payload_sha256` at exact `next_tick = world.clock.tick + 1`. Disk persistence writes to `.tmp`, flushes with `fsync`, and renames atomically.
3. **Exact Next-Tick Restore (`LiveSession::restore_checkpoint`)**: `WorldCheckpoint::verify_integrity` recomputes the digest and rejects tampered files before mutating live session state; restored runs continue bit-identically with uninterrupted runs (`checkpoint_save_and_resume_match_uninterrupted_trajectory`).
4. **Decoupled Evidence Verification (`crates/tr-verify/src/lib.rs`, `audit_rules.rs`)**: `EvidenceVerifier::verify_bundle_dir` validates SHA-256 manifests, checks `12` compliance rules (`TR-AUD-01`..`TR-AUD-12`), re-executes replay streams from tick 0 (`tr-replay`), verifies independent physics invariants (`independent_physics.rs`) and 1x/4x differential stability (`differential_oracle.rs`).
5. **Six Semantic Negative Controls (`run_semantic_negative_controls`, `run_extended_negative_controls`)**: Each control injects a semantic defect (wrong source SHA, swapped collect/avoid stats, suppressed coin event, negative elapsed wall time, speed inflation, or corrupted replay state hash) and **recomputes manifest SHA-256 hashes**, proving the verifier rejects all six cleanly.
