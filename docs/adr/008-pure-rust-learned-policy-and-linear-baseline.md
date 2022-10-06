# ADR-008: Pure-Rust AdamW Multi-Seed Training and Convex Linear Q Baseline

- Status: Accepted
- Date: 2026-12-06

## Context

Training learned policies through external heavyweight runtimes (Python/PyTorch IPC bridges) introduces non-deterministic serialization drift, build fragility, and hidden test leakage across seeded corridor evaluations.

## Decision

`crates/tr-learned` implements an endogenous pure-Rust two-hidden-layer MLP (`36 -> 48 -> 48 -> 5`) trained with deterministic AdamW (`network.rs`, `trainer.rs`), curriculum staging (`curriculum.rs`), DAgger refinement (`trajectory_scorer.rs`), hyperparameter grid search (`hyperparam_sweep.rs`), temperature scaling (`distillation.rs`), and an analytical Cholesky/QR closed-form Ridge Q Linear Baseline (`linear_q_baseline.rs`). Training, validation, and held-out seed sets are strictly disjoint.

## Consequences

1. Model weights (`weights_sha256`) and training datasets (`dataset_sha256`) are deterministically reproducible across offline `--locked` builds.
2. Offline hyperparameter sweeps and feature ablations execute in a few seconds inside native unit tests and CLI benchmarks.
3. Expected Calibration Error (ECE) and Brier score are continuously measured on held-out seeds.
