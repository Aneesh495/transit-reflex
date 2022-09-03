use serde::{Deserialize, Serialize};
use tr_math::SplitMix64;
use tr_world::WorldConfig;

use crate::features::FEATURE_DIM;
use crate::network::{evaluate_loss_acc, AdamW, LearnedScorerNet};
use crate::trainer::collect_expert_dataset;

/// Single fold outcome from disjoint seed-block K-fold cross-validation.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SeedFoldResult {
    pub fold_index: usize,
    pub held_out_seed: u64,
    pub train_samples: usize,
    pub test_samples: usize,
    pub fold_val_loss: f64,
    pub fold_val_accuracy: f64,
}

/// Permutation feature importance row quantifying validation loss delta when feature `col` is shuffled.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FeatureImportanceRow {
    pub feature_index: usize,
    pub feature_name: String,
    pub baseline_loss: f64,
    pub permuted_loss: f64,
    pub loss_increase: f64,
    pub accuracy_drop: f64,
}

/// Complete cross-validation + permutation feature saliency summary.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CrossValidationReport {
    pub seeds: Vec<u64>,
    pub epochs_per_fold: usize,
    pub folds: Vec<SeedFoldResult>,
    pub mean_cv_loss: f64,
    pub mean_cv_accuracy: f64,
    pub std_cv_accuracy: f64,
    pub top_features: Vec<FeatureImportanceRow>,
}

impl CrossValidationReport {
    /// Formats K-fold CV and top salient features as a clean Markdown table.
    pub fn to_markdown(&self) -> String {
        let mut s = format!(
            "### Seed-Block Cross-Validation & Feature Saliency\n\n- Folds: `{}` | Mean Val Loss: `{:.4}` | Mean Val Acc: `{:.2}%` +/- `{:.2}%`\n\n| Feature Idx | Feature Group | Loss Delta | Accuracy Drop |\n| ---: | --- | ---: | ---: |\n",
            self.folds.len(),
            self.mean_cv_loss,
            self.mean_cv_accuracy * 100.0,
            self.std_cv_accuracy * 100.0
        );
        for row in self.top_features.iter().take(10) {
            s.push_str(&format!(
                "| {} | `{}` | {:+.4} | {:+.2}% |\n",
                row.feature_index,
                row.feature_name,
                row.loss_increase,
                row.accuracy_drop * 100.0
            ));
        }
        s
    }
}

fn feature_group_label(idx: usize) -> String {
    match idx {
        0..=5 => format!("ego_kinematics_{}", idx),
        6..=17 => format!("lane_hazard_dist_kind_{}", idx - 6),
        18..=23 => format!("lane_closing_clearance_{}", idx - 18),
        24..=29 => format!("coin_opportunity_lane_{}", idx - 24),
        30..=32 => format!("fork_seam_guard_{}", idx - 30),
        _ => format!("latency_context_{}", idx),
    }
}

/// Computes permutation importance across all `FEATURE_DIM` columns on held-out samples.
pub fn compute_permutation_importance(
    net: &LearnedScorerNet,
    samples: &[([f32; FEATURE_DIM], u8)],
    shuffle_seed: u64,
) -> Vec<FeatureImportanceRow> {
    if samples.is_empty() {
        return Vec::new();
    }
    let (base_loss, base_acc) = evaluate_loss_acc(net, samples);
    let mut rng = SplitMix64::new(shuffle_seed);
    let mut rows = Vec::with_capacity(FEATURE_DIM);

    for col in 0..FEATURE_DIM {
        let mut perm = samples.to_vec();
        // Fisher-Yates shuffle solely on column `col` to isolate sensitivity of that input feature.
        let n = perm.len();
        for i in (1..n).rev() {
            let j = (rng.next_u64() as usize) % (i + 1);
            let tmp = perm[i].0[col];
            perm[i].0[col] = perm[j].0[col];
            perm[j].0[col] = tmp;
        }
        let (perm_loss, perm_acc) = evaluate_loss_acc(net, &perm);
        rows.push(FeatureImportanceRow {
            feature_index: col,
            feature_name: feature_group_label(col),
            baseline_loss: base_loss,
            permuted_loss: perm_loss,
            loss_increase: perm_loss - base_loss,
            accuracy_drop: base_acc - perm_acc,
        });
    }

    rows.sort_by(|a, b| b.loss_increase.total_cmp(&a.loss_increase));
    rows
}

/// Executes leave-one-seed-out cross-validation across `seeds` and computes permutation saliency.
pub fn run_seed_block_cross_validation(
    seeds: &[u64],
    chunks_per_seed: u64,
    epochs: usize,
    config: &WorldConfig,
) -> CrossValidationReport {
    let mut fold_datasets = Vec::with_capacity(seeds.len());
    for &s in seeds {
        fold_datasets.push((s, collect_expert_dataset(&[s], chunks_per_seed, config)));
    }

    let mut folds = Vec::with_capacity(seeds.len());
    let mut last_net = LearnedScorerNet::init(42);
    let mut last_val = Vec::new();

    for (fold_idx, &(val_seed, ref val_samples)) in fold_datasets.iter().enumerate() {
        let mut train_samples = Vec::new();
        for (j, (_, ds)) in fold_datasets.iter().enumerate() {
            if j != fold_idx {
                train_samples.extend_from_slice(ds);
            }
        }
        if train_samples.is_empty() {
            train_samples = val_samples.clone();
        }

        let mut net = LearnedScorerNet::init(42 + (fold_idx as u64));
        let mut opt = AdamW::new(1e-4);
        for _ in 0..epochs.max(2) {
            let _ = opt.step_batch(&mut net, &train_samples, 0.006);
        }

        let (v_loss, v_acc) = evaluate_loss_acc(&net, val_samples);
        folds.push(SeedFoldResult {
            fold_index: fold_idx,
            held_out_seed: val_seed,
            train_samples: train_samples.len(),
            test_samples: val_samples.len(),
            fold_val_loss: v_loss,
            fold_val_accuracy: v_acc,
        });

        last_net = net;
        last_val = val_samples.clone();
    }

    let k = folds.len().max(1) as f64;
    let mean_loss = folds.iter().map(|f| f.fold_val_loss).sum::<f64>() / k;
    let mean_acc = folds.iter().map(|f| f.fold_val_accuracy).sum::<f64>() / k;
    let var_acc = folds
        .iter()
        .map(|f| {
            let d = f.fold_val_accuracy - mean_acc;
            d * d
        })
        .sum::<f64>()
        / k;

    let top_features = compute_permutation_importance(&last_net, &last_val, 0x5045_524D);

    CrossValidationReport {
        seeds: seeds.to_vec(),
        epochs_per_fold: epochs,
        folds,
        mean_cv_loss: mean_loss,
        mean_cv_accuracy: mean_acc,
        std_cv_accuracy: var_acc.sqrt(),
        top_features,
    }
}
