use serde::{Deserialize, Serialize};

use crate::features::FEATURE_DIM;
use crate::network::{softmax, LearnedScorerNet, NUM_ACTIONS};
use crate::trainer::HeldOutSeedMetrics;

/// Expected Calibration Error (ECE) and accuracy breakdown across probability confidence bins.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CalibrationReport {
    pub num_samples: usize,
    pub accuracy: f64,
    pub expected_calibration_error: f64,
    pub bin_counts: Vec<usize>,
    pub bin_mean_conf: Vec<f64>,
    pub bin_mean_acc: Vec<f64>,
}

/// Computes 10-bin Expected Calibration Error over `(feature, expert_label)` holdout samples.
pub fn compute_calibration(
    net: &LearnedScorerNet,
    samples: &[([f32; FEATURE_DIM], u8)],
) -> CalibrationReport {
    const BINS: usize = 10;
    let mut counts = vec![0usize; BINS];
    let mut sum_conf = vec![0.0_f64; BINS];
    let mut sum_acc = vec![0.0_f64; BINS];
    let mut total_correct = 0usize;

    for (x, label) in samples {
        let probs = softmax(&net.forward(x));
        let (pred, &conf) = probs
            .iter()
            .enumerate()
            .max_by(|a, b| a.1.total_cmp(b.1))
            .unwrap_or((0, &0.0));
        let y = (*label as usize).min(NUM_ACTIONS - 1);
        let correct = if pred == y { 1.0 } else { 0.0 };
        if pred == y {
            total_correct += 1;
        }
        let bin = ((conf as f64) * (BINS as f64)).floor() as usize;
        let b = bin.min(BINS - 1);
        counts[b] += 1;
        sum_conf[b] += conf as f64;
        sum_acc[b] += correct;
    }

    let n = samples.len().max(1) as f64;
    let mut ece = 0.0_f64;
    let mut bin_mean_conf = vec![0.0_f64; BINS];
    let mut bin_mean_acc = vec![0.0_f64; BINS];
    for b in 0..BINS {
        if counts[b] > 0 {
            let c = counts[b] as f64;
            bin_mean_conf[b] = sum_conf[b] / c;
            bin_mean_acc[b] = sum_acc[b] / c;
            ece += (c / n) * (bin_mean_acc[b] - bin_mean_conf[b]).abs();
        }
    }

    CalibrationReport {
        num_samples: samples.len(),
        accuracy: (total_correct as f64) / n,
        expected_calibration_error: ece,
        bin_counts: counts,
        bin_mean_conf,
        bin_mean_acc,
    }
}

/// Summary statistics (mean, standard deviation, win-rate) across 3 independent held-out seeds.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MultiSeedSummary {
    pub num_seeds: usize,
    pub learned_chunks_mean: f64,
    pub learned_chunks_std: f64,
    pub classical_chunks_mean: f64,
    pub greedy_chunks_mean: f64,
    pub learned_beats_greedy_count: usize,
    pub classical_beats_learned_count: usize,
}

/// Aggregates honest multi-seed comparison metrics (including negative outcomes where classical wins).
pub fn summarize_held_out_seeds(results: &[HeldOutSeedMetrics]) -> MultiSeedSummary {
    let n = results.len().max(1) as f64;
    let l_mean = results
        .iter()
        .map(|r| r.learned_chunks_cleared as f64)
        .sum::<f64>()
        / n;
    let c_mean = results
        .iter()
        .map(|r| r.classical_chunks_cleared as f64)
        .sum::<f64>()
        / n;
    let g_mean = results
        .iter()
        .map(|r| r.greedy_chunks_cleared as f64)
        .sum::<f64>()
        / n;
    let l_var = results
        .iter()
        .map(|r| {
            let d = (r.learned_chunks_cleared as f64) - l_mean;
            d * d
        })
        .sum::<f64>()
        / n;

    let learned_beats_greedy = results
        .iter()
        .filter(|r| r.learned_chunks_cleared > r.greedy_chunks_cleared)
        .count();
    let classical_beats_learned = results
        .iter()
        .filter(|r| r.classical_chunks_cleared > r.learned_chunks_cleared)
        .count();

    MultiSeedSummary {
        num_seeds: results.len(),
        learned_chunks_mean: l_mean,
        learned_chunks_std: l_var.sqrt(),
        classical_chunks_mean: c_mean,
        greedy_chunks_mean: g_mean,
        learned_beats_greedy_count: learned_beats_greedy,
        classical_beats_learned_count: classical_beats_learned,
    }
}
