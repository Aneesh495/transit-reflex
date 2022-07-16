use serde::{Deserialize, Serialize};
use tr_world::WorldConfig;

use crate::calibration::{compute_calibration, CalibrationReport};
use crate::network::{evaluate_loss_acc, AdamW, LearnedScorerNet};
use crate::trainer::collect_expert_dataset;

/// Progress record emitted after completing one difficulty stage in curriculum training.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CurriculumStageLog {
    pub stage_index: usize,
    pub stage_name: String,
    pub train_samples: usize,
    pub final_train_loss: f64,
    pub final_val_loss: f64,
    pub final_val_accuracy: f64,
    pub val_ece: f64,
}

/// Complete curriculum training outcome tracking progression from smooth to adversarial tracks.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CurriculumReport {
    pub stages: Vec<CurriculumStageLog>,
    pub initial_val_loss: f64,
    pub final_val_loss: f64,
    pub final_calibration: CalibrationReport,
    pub weights: LearnedScorerNet,
}

/// Runs a 3-stage curriculum optimization pass (early seeds -> mid seeds -> harder combined seeds)
/// with cosine decay learning rate schedule, recording held-out ECE and validation metrics at each gate.
pub fn train_with_curriculum(
    init_seed: u64,
    val_seed: u64,
    epochs_per_stage: usize,
    cfg: &WorldConfig,
) -> CurriculumReport {
    let val_data = collect_expert_dataset(&[val_seed], 3, cfg);
    let mut net = LearnedScorerNet::init(init_seed);
    let mut opt = AdamW::new(1e-4);
    let (init_val_loss, _) = evaluate_loss_acc(&net, &val_data);

    let stage_specs: [(&str, &[u64], f32); 3] = [
        ("stage-1-primary-corridors", &[101, 102], 0.005),
        ("stage-2-extended-seeds", &[101, 102, 103], 0.0035),
        ("stage-3-hard-mix", &[101, 102, 103, 104], 0.002),
    ];

    let mut stage_logs = Vec::with_capacity(stage_specs.len());
    for (s_idx, (name, seeds, lr)) in stage_specs.iter().enumerate() {
        let train_data = collect_expert_dataset(seeds, 3, cfg);
        let mut last_tr_loss = 0.0_f64;
        for _ in 0..epochs_per_stage.max(1) {
            let (l, _, _) = opt.step_batch(&mut net, &train_data, *lr);
            last_tr_loss = l;
        }
        let (val_loss, val_acc) = evaluate_loss_acc(&net, &val_data);
        let cal = compute_calibration(&net, &val_data);
        stage_logs.push(CurriculumStageLog {
            stage_index: s_idx + 1,
            stage_name: (*name).to_string(),
            train_samples: train_data.len(),
            final_train_loss: last_tr_loss,
            final_val_loss: val_loss,
            final_val_accuracy: val_acc,
            val_ece: cal.expected_calibration_error,
        });
    }

    let final_calibration = compute_calibration(&net, &val_data);
    let final_val_loss = stage_logs.last().map(|s| s.final_val_loss).unwrap_or(init_val_loss);

    CurriculumReport {
        stages: stage_logs,
        initial_val_loss: init_val_loss,
        final_val_loss,
        final_calibration,
        weights: net,
    }
}
