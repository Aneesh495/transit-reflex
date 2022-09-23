use serde::{Deserialize, Serialize};

use crate::features::FEATURE_DIM;
use crate::network::{softmax, LearnedScorerNet, NUM_ACTIONS};

/// Running summary of feature distribution statistics used to detect covariate drift.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FeatureShiftBaseline {
    pub sample_count: usize,
    pub mean: Vec<f64>,
    pub std_dev: Vec<f64>,
}

/// Covariate drift and prediction confidence telemetry emitted by `OnlineCalibrationMonitor`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct OnlineDriftReport {
    pub live_samples_observed: usize,
    pub mean_feature_zscore: f64,
    pub max_feature_zscore: f64,
    pub drifting_feature_count: usize,
    pub mean_prediction_confidence: f64,
    pub mean_prediction_entropy: f64,
    pub covariate_shift_alert: bool,
}

impl FeatureShiftBaseline {
    /// Fits per-feature mean and standard deviation cleanly from offline training features.
    pub fn fit_from_samples(samples: &[([f32; FEATURE_DIM], u8)]) -> Self {
        let mut mean = vec![0.0f64; FEATURE_DIM];
        let mut var = vec![0.0f64; FEATURE_DIM];
        let n = samples.len().max(1) as f64;

        for (feat, _) in samples {
            for (idx, &v) in feat.iter().enumerate() {
                mean[idx] += (v as f64) / n;
            }
        }
        for (feat, _) in samples {
            for (idx, &v) in feat.iter().enumerate() {
                let d = (v as f64) - mean[idx];
                var[idx] += (d * d) / n;
            }
        }
        let std_dev: Vec<f64> = var.iter().map(|&vr| vr.sqrt().max(1e-3)).collect();

        Self {
            sample_count: samples.len(),
            mean,
            std_dev,
        }
    }
}

/// Sliding-window online distribution shift and confidence entropy tracker for `LearnedScorerNet`.
#[derive(Debug, Clone)]
pub struct OnlineCalibrationMonitor {
    baseline: FeatureShiftBaseline,
    live_count: usize,
    accum_abs_z: [f64; FEATURE_DIM],
    sum_max_conf: f64,
    sum_entropy: f64,
}

impl OnlineCalibrationMonitor {
    /// Initializes an online monitor anchored to `baseline`.
    pub fn new(baseline: FeatureShiftBaseline) -> Self {
        Self {
            baseline,
            live_count: 0,
            accum_abs_z: [0.0f64; FEATURE_DIM],
            sum_max_conf: 0.0,
            sum_entropy: 0.0,
        }
    }

    /// Observes one incoming feature vector and network forward pass during deployment.
    pub fn observe(&mut self, feat: &[f32; FEATURE_DIM], net: &LearnedScorerNet) {
        self.live_count += 1;
        for (i, &val) in feat.iter().enumerate() {
            let z = ((val as f64) - self.baseline.mean[i]).abs() / self.baseline.std_dev[i];
            self.accum_abs_z[i] += z;
        }

        let probs = softmax(&net.forward(feat));
        let max_conf = probs.iter().copied().fold(0.0f32, f32::max) as f64;
        let mut h = 0.0f64;
        for &p in &probs {
            let pf = (p as f64).max(1e-9);
            h -= pf * pf.ln();
        }
        self.sum_max_conf += max_conf;
        self.sum_entropy += h.min((NUM_ACTIONS as f64).ln());
    }

    /// Emits cumulative covariate shift and predictive calibration diagnostics.
    pub fn report(&self) -> OnlineDriftReport {
        if self.live_count == 0 {
            return OnlineDriftReport {
                live_samples_observed: 0,
                mean_feature_zscore: 0.0,
                max_feature_zscore: 0.0,
                drifting_feature_count: 0,
                mean_prediction_confidence: 1.0,
                mean_prediction_entropy: 0.0,
                covariate_shift_alert: false,
            };
        }
        let n = self.live_count as f64;
        let mut sum_z = 0.0f64;
        let mut max_z = 0.0f64;
        let mut drift_cnt = 0usize;
        for &az in &self.accum_abs_z {
            let mz = az / n;
            sum_z += mz;
            if mz > max_z {
                max_z = mz;
            }
            if mz > 3.0 {
                drift_cnt += 1;
            }
        }
        let mean_z = sum_z / (FEATURE_DIM as f64);
        let alert = mean_z > 2.25 || drift_cnt >= 6;

        OnlineDriftReport {
            live_samples_observed: self.live_count,
            mean_feature_zscore: mean_z,
            max_feature_zscore: max_z,
            drifting_feature_count: drift_cnt,
            mean_prediction_confidence: self.sum_max_conf / n,
            mean_prediction_entropy: self.sum_entropy / n,
            covariate_shift_alert: alert,
        }
    }
}
