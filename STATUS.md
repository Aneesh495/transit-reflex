# Transit Reflex Build & Release Status

Current release readiness: `v0.9.0-rc.1` (release candidate).

## Subsystems

| Component | Status | Verification Scope |
| --- | --- | --- |
| `tr-math` | Complete | Interval arithmetic, zonotopes, swept capsule-AABB collision (`math_tests` 7/7) |
| `tr-world` | Complete | 60 Hz corridor physics, bit-exact JSON checkpoints with `float_roundtrip`, fixtures (`world_tests` 6/6) |
| `tr-gen` | Complete | Witness-certified `DualFeasible` / `Adversarial` chunks and 8 composite scenarios (`gen_tests` 5/5) |
| `tr-safety` | Complete | Discrete abstraction, CBF shield, CIS operator, `0` false-safe across `50,000` edge samples (`safety_tests` 3/3) |
| `tr-obs` | Complete | Line-of-sight occlusion raycast & skin-invariant `84x64` pixel sensor (`obs_tests` 3/3) |
| `tr-planner` | Complete | Unified safe beam planners, `BranchBound`, `Mcts`, `DpCorridor`, `CvarRisk`, `ContingencyMpc`, `PixelFrameAgent` (`planner_tests` 5/5) |
| `tr-learned` | Complete | Pure-Rust AdamW MLP, ridge `LinearQBaseline`, calibration & distillation (`learned_tests` 3/3) |
| `tr-replay` | Complete | RLE action codecs, checkpoint ledger, Merkle & counterfactual forensics (`replay_tests` 1/1) |
| `tr-verify` | Complete | Independent acceptance verifier & 6 semantic negative controls (`verify_tests` 1/1 + CLI) |
| `tr-adapter` | Complete | `TransitReflexAdapter/1.0` bridge & SYBO ToS `permission-blocked` guard (`adapter_tests` 1/1) |
| `tr-server` | Complete | HTTP/1.1 + RFC6455 WS live/arena server, session trace CSV/JSONL (`server_tests` 2/2) |
| `tr-cli` | Complete | Full CLI (`acceptance`, `bench`, `soak`, `check-safe`, `verify`, `audit-forensics`, `suite`, `bench-matrix`, `diagnostics-bundle`, `capture`) |
| `web/` | Complete | WebGL2 3D renderer, WebAudio synth, TypeScript UI, verified via `tsc` + esbuild + headless Chromium E2E |
| `docs/` | Complete | Specs, `12` ADRs, `12` rendered Graphviz diagrams (`.svg`/`.png`), `4` walkthroughs, generated verification tables |

## Acceptance & Open Gates

- `check-safe --samples 50000`: Passed (`0` false-safe violations).
- `acceptance --chunks 10000 --ticks 10000000 --realtime-secs 20`: Passed on `a737d00f57245b85f0b5db525b61bef00349b8e8` (`100.00%` survival across all 4 strata for both `survive-collect` and `survive-avoid-coins`; `10,000,000` headless soak ticks at `274.78x` realtime + `20s` paced runs per mode).
- `verify --run-negative-controls`: Passed (`6 / 6` negative controls rejected).
- Chromium Playwright E2E (`1280x720` & `800x600`): Passed all 5 inspector tabs, keyboard controls, invalid/valid JSON checkpoint restore, and HTTP 400 error resilience.
- **Open Gates for `v1.0.0`**:
  1. Uninterrupted `86,400s` (24-hour) real-time continuous soak per mode.
  2. Official Subway Surfers live target authorization from SYBO Games (`permission-blocked`).
  3. Host MP4 encoding check (`runs/capture/frames_ppm` wrote `180` frames cleanly; local Homebrew `ffmpeg` failed loading `/opt/homebrew/opt/x265/lib/libx265.215.dylib`).
