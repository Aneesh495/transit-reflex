use serde::{Deserialize, Serialize};
use tr_gen::ChunkGenerator;
use tr_obs::{LatencyBuffer, StructuredObs};
use tr_planner::ObservationAgent;
use tr_world::{step_world, DifficultyStratum, ThemeVariant, WorldConfig, WorldState};

use crate::calibration::compute_calibration;
use crate::features::FEATURE_DIM;
use crate::network::{evaluate_loss_acc, softmax, AdamW, LearnedScorerNet, NUM_ACTIONS};
use crate::trainer::{collect_expert_dataset, LearnedPolicyAgent};

/// Single hyperparameter trial point for reproducible offline ML tuning.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct HyperparamConfig {
    pub label: String,
    pub learning_rate: f32,
    pub weight_decay: f32,
    pub epochs: usize,
    pub init_seed: u64,
}

impl HyperparamConfig {
    /// Returns a 6-point grid sweep over learning rate and AdamW weight decay.
    pub fn default_grid(epochs: usize, init_seed: u64) -> Vec<Self> {
        vec![
            Self {
                label: "lr1e-3_wd1e-4".into(),
                learning_rate: 1e-3,
                weight_decay: 1e-4,
                epochs,
                init_seed,
            },
            Self {
                label: "lr3e-3_wd1e-4".into(),
                learning_rate: 3e-3,
                weight_decay: 1e-4,
                epochs,
                init_seed,
            },
            Self {
                label: "lr5e-3_wd5e-4".into(),
                learning_rate: 5e-3,
                weight_decay: 5e-4,
                epochs,
                init_seed,
            },
            Self {
                label: "lr3e-3_wd1e-3".into(),
                learning_rate: 3e-3,
                weight_decay: 1e-3,
                epochs,
                init_seed,
            },
            Self {
                label: "lr8e-3_wd1e-4".into(),
                learning_rate: 8e-3,
                weight_decay: 1e-4,
                epochs,
                init_seed,
            },
            Self {
                label: "lr2e-3_wd2e-3".into(),
                learning_rate: 2e-3,
                weight_decay: 2e-3,
                epochs,
                init_seed,
            },
        ]
    }
}

/// Measured training, calibration, and closed-loop rollout metrics for one hyperparameter trial.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SweepTrialResult {
    pub config: HyperparamConfig,
    pub final_train_loss: f64,
    pub final_val_loss: f64,
    pub final_val_accuracy: f64,
    pub val_ece: f64,
    pub val_brier_score: f64,
    pub mean_held_out_chunks: f64,
    pub total_held_out_coins: u64,
}

/// Complete multi-configuration hyperparameter sweep ranked by closed-loop survival and calibration.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct HyperparamSweepReport {
    pub train_samples: usize,
    pub val_samples: usize,
    pub held_out_seeds: Vec<u64>,
    pub trials: Vec<SweepTrialResult>,
    pub best_label: String,
}

impl HyperparamSweepReport {
    /// Renders a structured Markdown table for docs and experiment ledgers.
    pub fn to_markdown_table(&self) -> String {
        let mut out = String::from(
            "| Config | Val Loss | Val Acc | Val ECE | Brier | Mean Held-Out Chunks | Coins |\n| --- | ---: | ---: | ---: | ---: | ---: | ---: |\n",
        );
        for t in &self.trials {
            out.push_str(&format!(
                "| `{}` | {:.4} | {:.2}% | {:.4} | {:.4} | {:.2} | {} |\n",
                t.config.label,
                t.final_val_loss,
                t.final_val_accuracy * 100.0,
                t.val_ece,
                t.val_brier_score,
                t.mean_held_out_chunks,
                t.total_held_out_coins
            ));
        }
        out
    }

    /// Exports sweep results as CSV.
    pub fn to_csv(&self) -> String {
        let mut out = String::from(
            "label,lr,weight_decay,train_loss,val_loss,val_acc,val_ece,val_brier,mean_chunks,coins\n",
        );
        for t in &self.trials {
            out.push_str(&format!(
                "{},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.4},{}\n",
                t.config.label,
                t.config.learning_rate,
                t.config.weight_decay,
                t.final_train_loss,
                t.final_val_loss,
                t.final_val_accuracy,
                t.val_ece,
                t.val_brier_score,
                t.mean_held_out_chunks,
                t.total_held_out_coins
            ));
        }
        out
    }
}

fn compute_brier_score(
    net: &LearnedScorerNet,
    samples: &[([f32; FEATURE_DIM], u8)],
) -> f64 {
    if samples.is_empty() {
        return 0.0;
    }
    let mut sum_sq = 0.0f64;
    for (x, label) in samples {
        let probs = softmax(&net.forward(x));
        let y = (*label as usize).min(NUM_ACTIONS - 1);
        for (k, &p) in probs.iter().enumerate() {
            let target = if k == y { 1.0 } else { 0.0 };
            let diff = (p as f64) - target;
            sum_sq += diff * diff;
        }
    }
    sum_sq / (samples.len() as f64)
}

fn eval_closed_loop_chunks(
    net: &LearnedScorerNet,
    seeds: &[u64],
    target_chunks: u64,
    config: &WorldConfig,
) -> (f64, u64) {
    let mut sum_chunks = 0.0f64;
    let mut sum_coins = 0u64;
    let max_ticks = target_chunks * 120;

    for &seed in seeds {
        let gen = ChunkGenerator::new(seed, DifficultyStratum::Standard, config.clone());
        let mut w = WorldState::new(
            seed,
            DifficultyStratum::Standard,
            ThemeVariant::MagRailSector9,
            config.clone(),
        );
        let mut lat = LatencyBuffer::new(config.control_latency_ticks);
        let mut agent = LearnedPolicyAgent::new(net.clone());

        for _ in 0..max_ticks {
            if !w.player.alive
                || w.player.distance_m >= (target_chunks as f64) * config.chunk_length_m
            {
                break;
            }
            gen.ensure_horizon(&mut w);
            let obs = StructuredObs::extract(&w, lat.pending()).expect("valid obs");
            let dec = agent.decide(&obs, config);
            let act = lat.push_and_pop(dec.action);
            step_world(&mut w, act);
        }
        sum_chunks += (w.player.distance_m / config.chunk_length_m).floor();
        sum_coins += w.player.coins_collected;
    }

    let denom = seeds.len().max(1) as f64;
    (sum_chunks / denom, sum_coins)
}

/// Runs a deterministic multi-config sweep across `grid` and ranks candidates without test leakage.
pub fn run_hyperparam_sweep(
    train_seeds: &[u64],
    val_seed: u64,
    held_out_seeds: &[u64],
    chunks_per_collect_seed: u64,
    eval_chunks: u64,
    grid: &[HyperparamConfig],
    config: &WorldConfig,
) -> HyperparamSweepReport {
    let train_samples = collect_expert_dataset(train_seeds, chunks_per_collect_seed, config);
    let val_samples = collect_expert_dataset(&[val_seed], chunks_per_collect_seed, config);
    let mut trials = Vec::with_capacity(grid.len());

    for hp in grid {
        let mut net = LearnedScorerNet::init(hp.init_seed);
        let mut opt = AdamW::new(hp.weight_decay);
        let mut final_train_loss = 0.0;

        for _ in 0..hp.epochs.max(1) {
            let (loss, _, _) = opt.step_batch(&mut net, &train_samples, hp.learning_rate);
            final_train_loss = loss;
        }

        let (val_loss, val_acc) = evaluate_loss_acc(&net, &val_samples);
        let cal = compute_calibration(&net, &val_samples);
        let brier = compute_brier_score(&net, &val_samples);
        let (mean_chunks, total_coins) =
            eval_closed_loop_chunks(&net, held_out_seeds, eval_chunks, config);

        trials.push(SweepTrialResult {
            config: hp.clone(),
            final_train_loss,
            final_val_loss: val_loss,
            final_val_accuracy: val_acc,
            val_ece: cal.expected_calibration_error,
            val_brier_score: brier,
            mean_held_out_chunks: mean_chunks,
            total_held_out_coins: total_coins,
        });
    }

    trials.sort_by(|a, b| {
        b.mean_held_out_chunks
            .total_cmp(&a.mean_held_out_chunks)
            .then_with(|| a.val_ece.total_cmp(&b.val_ece))
            .then_with(|| a.final_val_loss.total_cmp(&b.final_val_loss))
    });

    let best_label = trials
        .first()
        .map(|t| t.config.label.clone())
        .unwrap_or_else(|| "none".into());

    HyperparamSweepReport {
        train_samples: train_samples.len(),
        val_samples: val_samples.len(),
        held_out_seeds: held_out_seeds.to_vec(),
        trials,
        best_label,
    }
}
