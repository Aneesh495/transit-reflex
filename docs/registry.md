# Component, Endpoint, and CLI Command Registry

## Workspace Crates

| Crate | Responsibility | Key Entry Points |
| --- | --- | --- |
| `tr-math` | Rational clock, 3D geometry, swept hulls, intervals, BVH, spline clearance, stats | `TickClock`, `swept_capsule_vs_aabb`, `FrustumSensor`, `mann_whitney_u_test` |
| `tr-world` | Physics step, obstacles, ramps/decks/gaps, review ring buffer, atomic checkpoints | `step_world`, `WorldCheckpoint`, `CollisionReviewBuffer`, `audit_480hz_substep_parity` |
| `tr-obs` | Finite-horizon occlusion-filtered obs, latency queue, 84x64 pixel vision & trackers | `StructuredObs`, `LatencyBuffer`, `PixelVisionDecoder`, `extract_pixel_hog` |
| `tr-safety` | Interval/zonotope/polytope/CBF verification & boundary conservatism auditor | `audit_regulator_edges`, `run_boundary_manifold_fuzz`, `build_global_invariant_ledger` |
| `tr-gen` | Viability & dual-feasibility generators, composite suite, Rayon seed census | `ChunkGenerator`, `ViabilityProver`, `audit_composite_suite`, `run_seed_census` |
| `tr-planner` | Safe timed beam planner, BnB, DP, MCTS, PixelAgent, comparator, PrivilegedOracle | `SafeTimedPlanner`, `BranchBoundPlanner`, `PixelFrameAgent`, `compare_collect_vs_avoid` |
| `tr-learned` | Pure-Rust AdamW MLP trainer, Linear Q baseline, calibration, sweep, distillation | `train_and_evaluate`, `LinearQBaseline`, `run_hyperparam_sweep` |
| `tr-replay` | Replay bundles, RLE actions, `TRR1` codec, CRC32 deltas, soak continuity, forensics | `ReplayBundle`, `replay_bundle`, `audit_soak_continuity`, `audit_replay_forensics` |
| `tr-verify` | Decoupled verifier, 12 compliance rules, 6 negative controls, signed attestations | `EvidenceVerifier`, `run_semantic_negative_controls`, `assemble_signed_attestation` |
| `tr-adapter` | Target policy guard (`SYBO ToS`), `TADP` wire protocol, pixel capture bridge | `TargetAuthorization`, `OfficialTargetMatrix`, `run_adapter_compliance_harness` |
| `tr-server` | HTTP/1.1 + RFC6455 WS server, live session, trace recorder, Prometheus metrics | `run_server`, `LiveSession`, `SessionTraceRecorder`, `build_detailed_health` |
| `tr-cli` | Unified binary `transit-reflex` CLI | `doctor`, `demo`, `arena`, `live`, `bench`, `bench-matrix`, `acceptance`, `verify`, `suite`, `capture` |

## HTTP & WebSocket Endpoints (`tr-server`)

| Method / Proto | Path | Purpose |
| --- | --- | --- |
| `WS` | `/ws` | 60 Hz real-time `BroadcastFrame` stream + bidirectional commands |
| `GET` | `/api/health`, `/api/health/detail` | Liveness and real-time cadence/buffer diagnostics |
| `GET` | `/api/state` | Current live session snapshot |
| `POST` | `/api/command` | Dispatch discrete actions, agent toggles (`G`), policy selection, pause/resume |
| `GET` | `/api/review` | 180-tick pre-crash and near-miss review frames |
| `GET` | `/api/compare` | Collect vs Avoid dual-feasibility comparison (`seed`, `stratum`, `chunks`) |
| `GET` | `/api/pixel-frame` | Live `84x64` Base64 RGB frame + `PixelObsSummary` detections |
| `GET/POST` | `/api/checkpoint/export`, `/api/checkpoint/restore` | Atomic SHA-256 verified world snapshot download & next-tick restore |
| `GET` | `/api/replay/export`, `/api/session/trace`, `/api/session/trace.csv` | Full `ReplayBundle` JSON and bounded telemetry CSV/JSONL exports |
| `GET` | `/api/safety-audit`, `/api/adapter-status`, `/api/composite-suite`, `/api/ablation` | Interactive diagnostic endpoints consumed by `#tab-diagnostics` |
| `GET` | `/metrics` | Prometheus text exposition format (`0.0.4`) |
