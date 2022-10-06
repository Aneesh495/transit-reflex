# Experiment Plan and Verification Protocol

Transit Reflex validates every release candidate against quantitative statistical, safety, observability, and tamper-resistance thresholds.

## Experimental Hypotheses and Measurements

1. **Formal Conservatism (`check-safe` & `tr-safety`)**:
   - Evaluate `>= 50,000` boundary samples across `LaneSwitchEdge`, `JumpLaunchAndApexEdge`, `RollEntryAndExitEdge`, `RampSlopeAndDeckEdge`, and `HighSpeedSweptTramEdge`.
   - Acceptance threshold: `0` false-safe violations inside declared domain bounds.
2. **Viability & Dual-Feasible Generation (`acceptance` & `seed_census`)**:
   - Certify `>= 10,000` held-out stratified chunks with `0` entry lead-time violations and `0` uncertified impossible chunks in `Standard` / `DualFeasible`.
3. **High-Volume Headless Soak & Finite Real-Time Cadence (`acceptance` & `soak`)**:
   - Execute `>= 10,000,000` deterministic headless decision ticks plus finite continuous real-time playback (`speed_ratio ~ 1.0x`, `pause=0`, `disconnect=0`).
   - Any unexecuted `86,400 s` (`24 h`) per-mode continuous wall-clock endurance run is recorded explicitly in `open_gates` rather than simulated or backdated.
4. **Collect vs. Zero-Coin Avoidance Separation (`suite` & `bench-matrix`)**:
   - Compare `SurviveCollect`, `SurviveAvoidCoins`, `BranchBoundPlanner`, `DpCorridorSolver`, `MctsSafetyPlanner`, `LearnedPolicyAgent`, `LinearQBaseline`, `PixelFrameAgent`, and `GreedyReflexBaseline` over disjoint seeds using Mann-Whitney U, Kolmogorov-Smirnov, and Benjamini-Hochberg FDR tests.
5. **Skin-Independent Vision Generalization**:
   - Render identical obstacles across all four `ThemeVariant` palettes and assert bit-identical `PixelVisionDecoder` lane/class detections.
6. **Decoupled Verification & Negative Controls (`verify --run-negative-controls`)**:
   - Execute `EvidenceVerifier` plus all 6 mutated semantic negative controls (with recomputed manifest digests) and require `6/6` deterministic rejections.
