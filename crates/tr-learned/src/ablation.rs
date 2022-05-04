use serde::{Deserialize, Serialize};
use tr_world::WorldConfig;

use crate::features::FEATURE_DIM;
use crate::network::{evaluate_loss_acc, AdamW, LearnedScorerNet};
use crate::trainer::collect_expert_dataset;

/// Feature channel masking configuration for principled ablation experiments.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum FeatureMaskKind {
    Full36Dim,
    NoVelocityLooming,
    NoRampOrForkContext,
    NoCoinChannels,
}

impl FeatureMaskKind {
    pub const ALL: [Self; 4] = [
        Self::Full36Dim,
        Self::NoVelocityLooming,
        Self::NoRampOrForkContext,
        Self::NoCoinChannels,
    ];

    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Full36Dim => "full-36d",
            Self::NoVelocityLooming => "no-velocity-looming",
            Self::NoRampOrForkContext => "no-ramp-fork-context",
            Self::NoCoinChannels => "no-coin-channels",
        }
    }
}

/// Validation loss & top-1 accuracy under a single feature-ablation mask.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AblationResultRow {
    pub variant: FeatureMaskKind,
    pub train_loss: f64,
    pub val_loss: f64,
    pub val_accuracy: f64,
}

fn apply_mask(
    samples: &[([f32; FEATURE_DIM], u8)],
    kind: FeatureMaskKind,
) -> Vec<([f32; FEATURE_DIM], u8)> {
    let mut out = samples.to_vec();
    for (v, _) in &mut out {
        match kind {
            FeatureMaskKind::Full36Dim => {}
            FeatureMaskKind::NoVelocityLooming => {
                v[2] = 0.0;
                v[3] = 0.0;
                for lane_idx in 0..3 {
                    v[11 + lane_idx * 6 + 4] = 0.0;
                }
            }
            FeatureMaskKind::NoRampOrForkContext => {
                for idx in 29..34 {
                    v[idx] = 0.0;
                }
            }
            FeatureMaskKind::NoCoinChannels => {
                for idx in 34..FEATURE_DIM {
                    v[idx] = 0.0;
                }
            }
        }
    }
    out
}

/// Trains identically-seeded AdamW policies across all 4 feature masks and compares validation loss/accuracy.
pub fn run_feature_ablation_suite(
    train_seed: u64,
    val_seed: u64,
    epochs: usize,
    cfg: &WorldConfig,
) -> Vec<AblationResultRow> {
    let train_raw = collect_expert_dataset(&[train_seed], 4, cfg);
    let val_raw = collect_expert_dataset(&[val_seed], 3, cfg);

    let mut rows = Vec::with_capacity(FeatureMaskKind::ALL.len());
    for &mask in &FeatureMaskKind::ALL {
        let tr = apply_mask(&train_raw, mask);
        let va = apply_mask(&val_raw, mask);
        let mut net = LearnedScorerNet::init(0xAB1A_7104 ^ (mask as u64));
        let mut opt = AdamW::new(1e-4);
        for _ in 0..epochs {
            let _ = opt.step_batch(&mut net, &tr, 0.004);
        }
        let (tr_loss, _) = evaluate_loss_acc(&net, &tr);
        let (va_loss, va_acc) = evaluate_loss_acc(&net, &va);
        rows.push(AblationResultRow {
            variant: mask,
            train_loss: tr_loss,
            val_loss: va_loss,
            val_accuracy: va_acc,
        });
    }
    rows
}
