# Transit Reflex

Transit Reflex is an original three-lane rail-corridor dexterity game, deterministic 60 Hz simulation testbed, receding-horizon safe planner suite, skin-independent vision controller, and independent cryptographic verifier.

![Transit Reflex Arena Architecture](docs/diagrams/01-system-architecture.svg)

## Key Capabilities

- **Original Corridor Simulation (`Kestrel-04`)**: Fixed 60 Hz `tr-math` / `tr-world` physics with swept continuous capsule-vs-AABB collisions, one-way track forks, ramps, elevated viaduct decks, structural deck gaps, oncoming trams/freight/drones, and Flux Coin entities across four procedural themes (`MagRailSector9`, `CopperViaduct`, `FrostConduit`, `AmberYard`).
- **Dual-Feasible Chunk Generator (`tr-gen`)**: Witness-carrying generator certifying `Standard`, `Calm`, `Adversarial`, and `DualFeasible` chunks, 8 composite stress scenarios, and coin-avoidance conflict proofs.
- **Formal Safety Verification (`tr-safety`)**: Discrete interval abstraction, 2D zonotope envelopes, control barrier shield (`CbfSafetyShield`), invariant ledger, and regulator edge audits (`0` false-safe violations across `50,000` sampled edge transitions).
- **Safe Planners & Baselines (`tr-planner`, `tr-learned`)**: Receding-horizon safe planners (`SurviveCollect`, `SurviveAvoidCoins`, `BranchBoundPlanner`, `ContingencyMpcPlanner`, `CvarRiskPlanner`, `DpCorridorSolver`, `MctsSafetyPlanner`), occlusion-respecting sensor (`StructuredObs`), pure-pixel controller (`PixelFrameAgent`), ridge linear baseline (`LinearQBaseline`), pure-Rust AdamW MLP scorer (`LearnedScorer`), greedy/center baselines, and non-eligible `PrivilegedOracle` (regret attribution only).
- **Interactive WebGL2 + WebAudio Arena (`tr-server`, `web/`)**: Live 60 Hz HTTP/1.1 + RFC6455 WebSocket arena with manual keyboard play (`A`/`D`/`W`/`S`/`P`/`R`/`C`/`G`), five inspector panels (`Route Compare`, `Pixel Vision`, `Collision Review`, bit-exact `Checkpoint / Replay`, `Safety & Targets`), telemetry CSV/JSONL exports, and headless Chromium E2E verification.
- **Independent Auditing (`tr-verify`, `tr-replay`)**: Re-executes recorded traces and ReplayBundles independently and rejects mutated claims, forged avoidance traces, oracle impersonation, spliced timings, and suppressed collisions across six semantic negative controls.
- **Legal Target Governance (`tr-adapter`)**: Public commercial targets without publisher authorization (`https://sybogames.com/terms-of-service/`) are marked `permission-blocked`.

## Quick Start

```sh
make bootstrap
make build
make test
make docs
make arena
```

Then open `http://127.0.0.1:8787` in a WebGL2 browser.

## Reproducing Benchmarks & Verification

```sh
./target/release/transit-reflex doctor
./target/release/transit-reflex check-safe --samples 50000 --out runs/safety
./target/release/transit-reflex acceptance --chunks 10000 --ticks 10000000 --realtime-secs 20 --out runs/acceptance
./target/release/transit-reflex verify --bundle runs/acceptance --run-negative-controls
./target/release/transit-reflex audit-forensics --bundle runs/acceptance --out runs/forensics
./target/release/transit-reflex suite --seed-base 1000 --seeds 5 --chunks 6 --out runs/suite
./target/release/transit-reflex bench-matrix --seed-base 2000 --seeds 3 --chunks 4 --out runs/bench_matrix
./target/release/transit-reflex diagnostics-bundle --seed 20261206 --out runs/diagnostics
```

To capture the original corridor, run
`./target/release/transit-reflex capture --ticks 180 --out runs/new-capture`.
Use a new output directory for each capture if the old directory still contains
`frames_ppm`. This prevents frames from different runs ending up in one clip.

## Documentation & Results

- [Build & Acceptance Status](STATUS.md)
- [Empirical Results Summary](docs/results-summary.md)
- [Verification & Artifact Evidence Index](docs/evidence-index.md)
- [Architecture Specification](docs/architecture.md)
- [Physics & Safety Invariants](docs/physics-and-invariants.md)
- [Architecture Decision Records](docs/adr/README.md)
- [Diagram Index](docs/diagrams/README.md)
- [Walkthroughs](docs/walkthroughs/01-corridor-and-physics.md)
- [Target Compliance Policy](docs/TARGETS.md)

## Open Verification Gates

- Full `86,400s` (24-hour) uninterrupted wall-clock soak per mode (validated at `20s` per mode + `10,000,000` headless ticks in this release candidate).
- Official Subway Surfers live execution remains `permission-blocked` pending written SYBO Games publisher authorization and a local pinned test build.
