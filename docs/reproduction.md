# Reproducibility and Release Gate Guide

Every release artifact, trained model weight tensor, replay stream, and evidence table is deterministically reproducible from source.

## Toolchain and Prerequisites

- Rust `1.88+` with `--locked` `Cargo.lock`
- Node.js `20+` and `npm ci` inside `web/` (`esbuild` + `typescript`)
- Graphviz (`dot`) for rendering `docs/diagrams/*.dot` into `.svg` and `.png`
- Optional: `ffmpeg` for MP4 video capture (`capture --mp4 ...`)

## End-to-End Verification Commands

```bash
# 1. Build frontend & run TypeScript/Node VM tests
cd web && npm ci && npm run build && node --experimental-vm-modules --test src/*.test.mjs && cd ..

# 2. Build and test entire Rust workspace offline and locked
cargo test --offline --locked --release --workspace

# 3. Verify environment compliance and invariants
./target/release/transit-reflex doctor
./target/release/transit-reflex check-safe --samples 50000 --out runs/safety

# 4. Run full 10,000-chunk + 10,000,000-tick acceptance and decoupled verifier + 6 negative controls
./target/release/transit-reflex acceptance --chunks 10000 --ticks 10000000 --realtime-secs 20 --out runs/acceptance
./target/release/transit-reflex verify --bundle runs/acceptance --run-negative-controls

# 5. Export live verified documentation tables & Graphviz diagrams
./target/release/transit-reflex export-tables --out docs/generated_tables
./target/release/transit-reflex suite --seed-base 1000 --seeds 5 --chunks 6 --out runs/suite
./target/release/transit-reflex bench-matrix --seed-base 2000 --seeds 3 --chunks 4 --out runs/bench_matrix
make docs
```

Every evidence directory writes a `manifest.json` SHA-256 map enabling `EvidenceVerifier::verify_bundle_dir` and downstream release asset checks to verify byte-for-byte integrity.
