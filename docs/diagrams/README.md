# System Architecture and Dataflow Diagrams

All Graphviz `.dot` specifications render cleanly into `.svg` and `.png` via `make docs`.

| Diagram | Topic |
| --- | --- |
| [01-workspace-crates](01-workspace-crates.svg) | Workspace Crate Dependencies & Web Studio Boundary |
| [02-physics-collision-loop](02-physics-collision-loop.svg) | 60 Hz Fixed-Step Physics & Swept Capsule Collision Loop |
| [03-safety-abstraction-shield](03-safety-abstraction-shield.svg) | Domain Scope Check, Interval/Zonotope Hull, CBF & Escape Tree |
| [04-observation-occlusion-contract](04-observation-occlusion-contract.svg) | Finite-Horizon Occlusion Raycast vs. Pixel Sensor vs. Oracle Isolation |
| [05-dual-feasible-generator](05-dual-feasible-generator.svg) | Witness-Carrying Viability & Zero-Coin Dual-Feasibility Prover |
| [06-planner-architecture](06-planner-architecture.svg) | Receding-Horizon Beam, Branch-and-Bound, DP, MCTS & Objective Scoring |
| [07-learned-training-pipeline](07-learned-training-pipeline.svg) | Disjoint Seed Splits, AdamW MLP, Sweep, Distillation & Ridge Q |
| [08-evidence-verification](08-evidence-verification.svg) | Independent Tick-0 Replay, 12 Rules & 6 Semantic Negative Controls |
| [09-webgl2-live-studio](09-webgl2-live-studio.svg) | Real-Time 60 Hz Server Stream to WebGL2 & Inspector Panels |
| [10-target-authorization-policy](10-target-authorization-policy.svg) | SYBO ToS Enforcement and Local Private Interface Guard |
| [11-atomic-checkpoint-recovery](11-atomic-checkpoint-recovery.svg) | `.tmp` + `fsync` + Rename Atomic Checkpoint Write & Integrity Verification |
| [12-replay-forensic-audit](12-replay-forensic-audit.svg) | Counterfactual Crash/Near-Miss Attribution & Clearance Quantiles |
