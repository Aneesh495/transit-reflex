use serde::{Deserialize, Serialize};
use tr_world::WorldConfig;

use crate::calibration::compute_calibration;
use crate::features::FEATURE_DIM;
use crate::network::{evaluate_loss_acc, softmax, AdamW, LearnedScorerNet, NUM_ACTIONS};
use crate::trainer::collect_expert_dataset;

/// Result of fitting post-hoc temperature scaling to minimize held-out validation NLL.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TemperatureCalibrationResult {
    pub uncalibrated_nll: f64,
    pub uncalibrated_ece: f64,
    pub best_temperature: f64,
    pub calibrated_nll: f64,
    pub calibrated_ece: f64,
    pub improvement_ece: f64,
}

/// Summary of ensemble distillation and epistemic uncertainty guard metrics.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DistillationGuardReport {
    pub teacher_members: usize,
    pub train_samples: usize,
    pub val_samples: usize,
    pub student_val_loss: f64,
    pub student_val_accuracy: f64,
    pub mean_teacher_agreement: f64,
    pub mean_predictive_entropy: f64,
    pub high_uncertainty_fraction: f64,
    pub temperature_scaling: TemperatureCalibrationResult,
}

fn softmax_temp(logits: &[f32; NUM_ACTIONS], temp: f64) -> [f64; NUM_ACTIONS] {
    let inv_t = 1.0 / temp.max(0.1);
    let max_v = logits
        .iter()
        .map(|&v| (v as f64) * inv_t)
        .fold(f64::NEG_INFINITY, f64::max);
    let mut exps = [0.0f64; NUM_ACTIONS];
    let mut sum = 0.0f64;
    for (i, &l) in logits.iter().enumerate() {
        let e = (((l as f64) * inv_t) - max_v).exp();
        exps[i] = e;
        sum += e;
    }
    let denom = sum.max(1e-12);
    for v in &mut exps {
        *v /= denom;
    }
    exps
}

fn eval_temp_nll_ece(
    net: &LearnedScorerNet,
    samples: &[([f32; FEATURE_DIM], u8)],
    temp: f64,
) -> (f64, f64) {
    if samples.is_empty() {
        return (0.0, 0.0);
    }
    const BINS: usize = 10;
    let mut counts = [0usize; BINS];
    let mut sum_conf = [0.0f64; BINS];
    let mut sum_acc = [0.0f64; BINS];
    let mut nll = 0.0f64;

    for (x, lbl) in samples {
        let probs = softmax_temp(&net.forward(x), temp);
        let y = (*lbl as usize).min(NUM_ACTIONS - 1);
        nll -= probs[y].max(1e-9).ln();
        let (pred, &conf) = probs
            .iter()
            .enumerate()
            .max_by(|a, b| a.1.total_cmp(b.1))
            .unwrap_or((0, &0.0));
        let bin = ((conf * (BINS as f64)).floor() as usize).min(BINS - 1);
        counts[bin] += 1;
        sum_conf[bin] += conf;
        if pred == y {
            sum_acc[bin] += 1.0;
        }
    }

    let n = samples.len() as f64;
    let mut ece = 0.0f64;
    for b in 0..BINS {
        if counts[b] > 0 {
            let c = counts[b] as f64;
            ece += (c / n) * ((sum_acc[b] / c) - (sum_conf[b] / c)).abs();
        }
    }
    (nll / n, ece)
}

/// Finds optimal softmax temperature over `T in [0.5, 2.5]` minimizing validation negative log-likelihood.
pub fn calibrate_temperature_scaling(
    net: &LearnedScorerNet,
    val_samples: &[([f32; FEATURE_DIM], u8)],
) -> TemperatureCalibrationResult {
    let (uncal_nll, uncal_ece) = eval_temp_nll_ece(net, val_samples, 1.0);
    let mut best_t = 1.0f64;
    let mut best_nll = uncal_nll;
    let mut best_ece = uncal_ece;

    for step in 5..=25 {
        let t = (step as f64) * 0.1;
        let (nll, ece) = eval_temp_nll_ece(net, val_samples, t);
        if nll < best_nll {
            best_nll = nll;
            best_ece = ece;
            best_t = t;
        }
    }

    TemperatureCalibrationResult {
        uncalibrated_nll: uncal_nll,
        uncalibrated_ece: uncal_ece,
        best_temperature: best_t,
        calibrated_nll: best_nll,
        calibrated_ece: best_ece,
        improvement_ece: (uncal_ece - best_ece).max(0.0),
    }
}

/// Trains a small teacher committee, distills into a compact student scorer, and calibrates temperature.
pub fn train_distilled_student_with_uncertainty_guard(
    teacher_seeds: &[u64],
    train_seeds: &[u64],
    val_seed: u64,
    epochs: usize,
    chunks_per_seed: u64,
    config: &WorldConfig,
) -> DistillationGuardReport {
    let train_data = collect_expert_dataset(train_seeds, chunks_per_seed, config);
    let val_data = collect_expert_dataset(&[val_seed], chunks_per_seed, config);

    let mut teachers = Vec::with_capacity(teacher_seeds.len().max(1));
    let t_seeds: Vec<u64> = if teacher_seeds.is_empty() {
        vec![11, 29]
    } else {
        teacher_seeds.to_vec()
    };

    for &t_seed in &t_seeds {
        let mut net = LearnedScorerNet::init(t_seed);
        let mut opt = AdamW::new(2e-4);
        for _ in 0..epochs.max(2) {
            let _ = opt.step_batch(&mut net, &train_data, 0.005);
        }
        teachers.push(net);
    }

    // Generate soft teacher majority-vote supervision targets on training samples.
    let distilled_labels: Vec<([f32; FEATURE_DIM], u8)> = train_data
        .iter()
        .map(|(x, raw_lbl)| {
            let mut sum_p = [0.0f64; NUM_ACTIONS];
            for t in &teachers {
                let p = softmax(&t.forward(x));
                for k in 0..NUM_ACTIONS {
                    sum_p[k] += p[k] as f64;
                }
            }
            let consensus = sum_p
                .iter()
                .enumerate()
                .max_by(|a, b| a.1.total_cmp(b.1))
                .map(|(i, _)| i as u8)
                .unwrap_or(*raw_lbl);
            (*x, consensus)
        })
        .collect();

    let mut student = LearnedScorerNet::init(0xD157_1111);
    let mut s_opt = AdamW::new(1e-4);
    for _ in 0..epochs.max(2) {
        let _ = s_opt.step_batch(&mut student, &distilled_labels, 0.006);
    }

    let (val_loss, val_acc) = evaluate_loss_acc(&student, &val_data);
    let _cal = compute_calibration(&student, &val_data);
    let temp = calibrate_temperature_scaling(&student, &val_data);

    // Measure pairwise teacher agreement and predictive Shannon entropy on validation split.
    let mut agree_sum = 0.0f64;
    let mut entropy_sum = 0.0f64;
    let mut high_unc = 0usize;

    for (x, _) in &val_data {
        let mut avg_p = [0.0f64; NUM_ACTIONS];
        let mut preds = Vec::with_capacity(teachers.len());
        for t in &teachers {
            let p = softmax(&t.forward(x));
            let mut best_k = 0usize;
            for k in 0..NUM_ACTIONS {
                avg_p[k] += (p[k] as f64) / (teachers.len() as f64);
                if p[k] > p[best_k] {
                    best_k = k;
                }
            }
            preds.push(best_k);
        }
        let s_probs = softmax(&student.forward(x));
        let s_pred = s_probs
            .iter()
            .enumerate()
            .max_by(|a, b| a.1.total_cmp(b.1))
            .map(|(i, _)| i)
            .unwrap_or(0);
        let match_cnt = preds.iter().filter(|&&p| p == s_pred).count();
        agree_sum += (match_cnt as f64) / (preds.len().max(1) as f64);

        let mut h = 0.0f64;
        for &pk in &avg_p {
            if pk > 1e-9 {
                h -= pk * pk.ln();
            }
        }
        entropy_sum += h;
        if h > 0.75 {
            high_unc += 1;
        }
    }

    let vn = val_data.len().max(1) as f64;
    DistillationGuardReport {
        teacher_members: teachers.len(),
        train_samples: train_data.len(),
        val_samples: val_data.len(),
        student_val_loss: val_loss,
        student_val_accuracy: val_acc,
        mean_teacher_agreement: agree_sum / vn,
        mean_predictive_entropy: entropy_sum / vn,
        high_uncertainty_fraction: (high_unc as f64) / vn,
        temperature_scaling: temp,
    }
}
