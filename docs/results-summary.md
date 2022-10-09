# Empirical Results Summary

All reported measurements were recorded from executed binaries built cleanly from `main` (heavy acceptance bundle generated on `a737d00f57245b85f0b5db525b61bef00349b8e8`, followed by the JSON `float_roundtrip` checkpoint serialization fix and full Chromium E2E verification).

## 1. Large-Scale Stratified Benchmark (10,000 Held-Out Chunks)

Executed via `./target/release/transit-reflex acceptance --chunks 10000 --ticks 10000000 --realtime-secs 20 --out runs/acceptance` (`bench_report.json`, wall time `277.57s`, `2,500` held-out chunks per stratum; `pixel-planner` evaluated on a `120`-chunk slice per stratum / `480` chunks total).

| Stratum | Policy | Eligible | Chunks Survived / Attempted | Survival Rate | Coins Collected / Reachable | Opportunity Fraction | Near Misses |
| --- | --- | :---: | ---: | ---: | ---: | ---: | ---: |
| Calm | `survive-collect` | Yes | 2500 / 2500 | 100.00% | 6095 / 6656 | 91.57% | 0 |
| Calm | `survive-avoid-coins` | Yes | 2500 / 2500 | 100.00% | 844 / 6656 | 12.68% | 845 |
| Calm | `greedy-reflex` | Yes | 1373 / 2500 | 54.92% | 2468 / 6656 | 37.08% | 2500 |
| Calm | `center-baseline` | Yes | 0 / 2500 | 0.00% | 539 / 6656 | 8.10% | 2500 |
| Calm | `learned-scorer` | Yes | 0 / 2500 | 0.00% | 539 / 6656 | 8.10% | 2500 |
| Calm | `pixel-planner` | Yes | 58 / 120 | 48.33% | 58 / 310 | 18.71% | 14 |
| Calm | `privileged-oracle` | No | 2211 / 2500 | 88.44% | 5517 / 6656 | 82.89% | 289 |
| Standard | `survive-collect` | Yes | 2500 / 2500 | 100.00% | 3913 / 4943 | 79.16% | 512 |
| Standard | `survive-avoid-coins` | Yes | 2500 / 2500 | 100.00% | 471 / 4943 | 9.53% | 973 |
| Standard | `greedy-reflex` | Yes | 1189 / 2500 | 47.56% | 1635 / 4943 | 33.08% | 2502 |
| Standard | `center-baseline` | Yes | 0 / 2500 | 0.00% | 504 / 4943 | 10.20% | 1550 |
| Standard | `learned-scorer` | Yes | 0 / 2500 | 0.00% | 663 / 4943 | 13.41% | 2162 |
| Standard | `pixel-planner` | Yes | 79 / 120 | 65.83% | 42 / 244 | 17.21% | 34 |
| Standard | `privileged-oracle` | No | 2353 / 2500 | 94.12% | 3281 / 4943 | 66.38% | 659 |
| Adversarial | `survive-collect` | Yes | 2500 / 2500 | 100.00% | 3460 / 4157 | 83.23% | 1167 |
| Adversarial | `survive-avoid-coins` | Yes | 2500 / 2500 | 100.00% | 808 / 4157 | 19.44% | 1656 |
| Adversarial | `greedy-reflex` | Yes | 1091 / 2500 | 43.64% | 1228 / 4157 | 29.54% | 2236 |
| Adversarial | `center-baseline` | Yes | 293 / 2500 | 11.72% | 541 / 4157 | 13.01% | 1566 |
| Adversarial | `learned-scorer` | Yes | 153 / 2500 | 6.12% | 676 / 4157 | 16.26% | 2048 |
| Adversarial | `pixel-planner` | Yes | 84 / 120 | 70.00% | 46 / 202 | 22.77% | 54 |
| Adversarial | `privileged-oracle` | No | 2243 / 2500 | 89.72% | 2495 / 4157 | 60.02% | 1396 |
| DualFeasible | `survive-collect` | Yes | 2500 / 2500 | 100.00% | 3841 / 4503 | 85.30% | 1397 |
| DualFeasible | `survive-avoid-coins` | Yes | 2500 / 2500 | 100.00% | 530 / 4503 | 11.77% | 1563 |
| DualFeasible | `greedy-reflex` | Yes | 1323 / 2500 | 52.92% | 1472 / 4503 | 32.69% | 2178 |
| DualFeasible | `center-baseline` | Yes | 348 / 2500 | 13.92% | 643 / 4503 | 14.28% | 1583 |
| DualFeasible | `learned-scorer` | Yes | 184 / 2500 | 7.36% | 648 / 4503 | 14.39% | 2005 |
| DualFeasible | `pixel-planner` | Yes | 88 / 120 | 73.33% | 44 / 203 | 21.67% | 37 |
| DualFeasible | `privileged-oracle` | No | 2329 / 2500 | 93.16% | 2995 / 4503 | 66.51% | 1536 |

On the 25 certified dual-feasible replay chunks (`acceptance_summary.json`), `survive-collect` collected `43 / 53` coins (`81.13%`, `0` deaths) while `survive-avoid-coins` achieved `0 / 53` coin touches (`0.00%`, `0` deaths).

## 2. Extended Multi-Policy Benchmark Matrix (`bench-matrix`)

Executed via `./target/release/transit-reflex bench-matrix --seed-base 2000 --seeds 3 --chunks 4 --out runs/bench_matrix`:

- `survive-collect`, `survive-avoid-coins`, `branch-bound`, `dp-corridor`, `mcts-safety`, and `linear-q` all achieved `100.0%` survival (`192.2 m` mean distance, `0` deaths) across both `standard` and `dual-feasible` 3-seed suites.
- Comparative suite (`suite --seed-base 1000 --seeds 5 --chunks 6`): `survive-collect` vs `greedy-reflex` Mann-Whitney U `0` (`z = 2.55`, `p = 0.0107`, Cohen's `d = 9.49`).
- `bench-matrix` `survive-collect` vs `greedy-reflex` Mann-Whitney U `3.0` (`p = 0.0093`, `d = 2.56`).

## 3. Headless & Real-Time Continuous Soak (`soak_report.json`)

- **Headless multi-seed throughput**: `10,000,000` ticks completed across `80` parallel streams in `606.55s` (`166,666.67s` simulated time, `274.78x` realtime), `104,800` coins collected, `8,264` near misses, `4,601` automatic resets.
- **Finite real-time continuous runs (`20s` per mode)**:
  - `SurviveCollect`: `1,200` ticks in `20.33s` (`0.984x` realtime), `376.0 m`, `11 / 20` coins (`55.0%`), `2` near misses, `0` deaths, `4` rotated checkpoint files (`535 B`).
  - `SurviveAvoidCoins`: `1,200` ticks in `20.37s` (`0.982x` realtime), `376.0 m`, `0 / 20` coins (`0.0%`), `1` near miss, `0` deaths, `4` rotated checkpoint files (`534 B`).

## 4. Safety Regulator, Verifier & Forensics

- **`check-safe --samples 50000`**: `50,000` edge samples tested across `LaneSwitchEdge`, `JumpLaunchAndApexEdge`, `RollEntryAndExitEdge`, `RampSlopeAndDeckEdge`, and `HighSpeedSweptTramEdge` -> **`0` false-safe violations**, `1,642` conservative over-approximation blocks, `3` out-of-scope states rejected, `closed_invariant_verified = true`.
- **`verify --bundle runs/acceptance --run-negative-controls`**: `Verification PASSED` (`9` checked files, `7,074` replayed ticks, `1,500` safety samples) with `6 / 6` semantic negative controls rejected (`ObjectiveOrRollupMismatch`, `ReplayStateHashMismatch`, `SuppressedCollisionOrEventMismatch`, `TimeIntegrityOrSpeedRatioViolation`, `AvoidanceLegalityViolation`, `SafetyInvariantViolation`).
- **`audit-forensics`**: `attested = true`, `cross_mode_ok = true`, `merkle_ok = true` (`3,537` ticks, `0` fatalities, `8` critical near-misses, min clearance `0.070 m`).
- **`diagnostics-bundle`**: `max_safe_speed = 334.50 m/s`, `checks = 876`, `false_safe = 0`.

## 5. Browser Arena UI & Live Control Checks

- Verified against live `./target/release/transit-reflex arena --host 127.0.0.1 --port 8787` in headless Chromium (`Playwright`) across desktop (`1280x720`) and narrow (`800x600`) viewports:
  - WebGL2 Mag-Rail corridor rendering, live HUD telemetry progression, keyboard shortcuts (`A`, `D`, `W`, `S`, `P`, `C`, `G`, `R`).
  - All 5 inspector tabs (`Route Compare`, `Pixel Vision`, `Collision Review` slider + minimap, `Checkpoint / Replay` download + corrupted rejection + bit-exact JSON restore at tick `600`, `Safety & Targets` audits + health cadence).
  - Malformed JSON `POST /api/command` returns HTTP `400` with clean UI error handling and zero unexpected console/page errors.

## 6. Explicitly Disclosed Open Gates

- **24-hour (`86,400s`) per-mode continuous wall-clock soak**: Executed `20s` uninterrupted paced real-time soak per mode plus `10,000,000` headless ticks in this session; full `86,400s` per-mode wall-clock gate remains open.
- **Official Subway Surfers live-title execution**: Marked `permission-blocked` in `tr-adapter` and `doctor` because SYBO Games' Terms of Service (`https://sybogames.com/terms-of-service/`) prohibit unauthorized automated gameplay against public web/mobile releases without written publisher authorization and a local pinned build.
