# Verification & Artifact Evidence Index

This index maps every claim in Transit Reflex documentation to its reproducing CLI command, verification test, and output artifacts.

| Claim / Capability | Source Crates & Docs | Verification Test / CLI Command | Artifact Outputs |
| --- | --- | --- | --- |
| 60 Hz deterministic world & swept capsule collisions | `tr-math`, `tr-world`, [physics-and-invariants.md](file:///Users/aneeshkrishna/.gemini/antigravity/scratch/transit-reflex/docs/physics-and-invariants.md) | `cargo test -p tr-math -p tr-world` | `math_tests` (7/7), `world_tests` (6/6) |
| Edge conservatism (`0` false-safe violations) | `tr-safety`, `tr-world`, [avoidance-feasibility.md](file:///Users/aneeshkrishna/.gemini/antigravity/scratch/transit-reflex/docs/avoidance-feasibility.md) | `transit-reflex check-safe --samples 50000 --out runs/safety` | `runs/safety/safety_report.json` (`false_safe = 0`) |
| Witness-certified chunk generator & composite matrix | `tr-gen`, `docs/generated_tables` | `transit-reflex export-tables --out docs/generated_tables` | `pattern_matrix.md`, `composite_matrix.md`, `safety_edges.md`, `verified_tables.json` |
| Occlusion-respecting sensor & theme-invariant vision | `tr-obs`, [observability-and-vision.md](file:///Users/aneeshkrishna/.gemini/antigravity/scratch/transit-reflex/docs/observability-and-vision.md) | `cargo test -p tr-obs -p tr-planner` | `obs_tests` (3/3), `planner_tests` (5/5) |
| Collect vs Avoid dual-objective routing | `tr-planner`, [path-scoring-and-control.md](file:///Users/aneeshkrishna/.gemini/antigravity/scratch/transit-reflex/docs/path-scoring-and-control.md) | `transit-reflex acceptance --chunks 10000 --ticks 10000000 --realtime-secs 20 --out runs/acceptance` | `runs/acceptance/acceptance_summary.json`, `bench_report.json` |
| 10M-tick headless + paced realtime soak | `tr-cli`, `tr-replay`, [runbook.md](file:///Users/aneeshkrishna/.gemini/antigravity/scratch/transit-reflex/docs/runbook.md) | `transit-reflex soak --ticks 10000000 --realtime-secs 20` | `runs/acceptance/soak_report.json`, `rt_*` checkpoints |
| Independent bundle replay & 6 negative controls | `tr-verify`, `tr-replay`, [reproduction.md](file:///Users/aneeshkrishna/.gemini/antigravity/scratch/transit-reflex/docs/reproduction.md) | `transit-reflex verify --bundle runs/acceptance --run-negative-controls` | `runs/acceptance/verification_report.json`, `negative_controls_report.json` |
| Merkle & counterfactual forensics audit | `tr-replay`, `tr-cli` | `transit-reflex audit-forensics --bundle runs/acceptance --out runs/forensics` | `runs/forensics/deep_forensics.json`, `attestation_report.md` |
| Multi-policy & statistical hypothesis matrices | `tr-cli`, `tr-learned`, `tr-planner` | `transit-reflex suite` & `transit-reflex bench-matrix` | `runs/suite/comparative_suite.json`, `runs/bench_matrix/bench_matrix.json` |
| Workspace high-speed & safety envelope diagnostics | `tr-cli`, `tr-safety` | `transit-reflex diagnostics-bundle --seed 20261206 --out runs/diagnostics` | `runs/diagnostics/workspace_diagnostics.json` |
| Headless rendered frame capture | `tr-obs`, `tr-cli` | `transit-reflex capture --seed 20261206 --ticks 180 --out runs/capture` | `runs/capture/frames_ppm/` (180 frames) |
| Live WebGL2 Arena, RFC6455 WS & checkpoint restore | `tr-server`, `web/`, `Cargo.toml` | `transit-reflex arena` + Playwright Chromium E2E + `cargo test -p tr-server` | `server_tests` (2/2), verified E2E tabs & checkpoint restore |
| SYBO Terms of Service target gate | `tr-adapter`, [domain-spec.md](file:///Users/aneeshkrishna/.gemini/antigravity/scratch/transit-reflex/docs/domain-spec.md) | `transit-reflex doctor` + `cargo test -p tr-adapter` | `adapter_tests` (1/1), `permission-blocked` |
