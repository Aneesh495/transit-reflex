use serde::{Deserialize, Serialize};

/// Huber M-estimator iteratively reweighted least-squares (IRLS) univariate trend fit `y = a*x + b`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct HuberLinearFit {
    pub slope: f64,
    pub intercept: f64,
    pub residual_mad: f64,
    pub outlier_count: usize,
    pub iterations_run: usize,
}

/// Computes sample median and Median Absolute Deviation (MAD) scaled by `1.4826` for Gaussian consistency.
pub fn median_and_mad(values: &[f64]) -> (f64, f64) {
    if values.is_empty() {
        return (0.0, 0.0);
    }
    let mut sorted = values.to_vec();
    sorted.sort_by(|a, b| a.total_cmp(b));
    let median = if sorted.len() % 2 == 1 {
        sorted[sorted.len() / 2]
    } else {
        0.5 * (sorted[sorted.len() / 2 - 1] + sorted[sorted.len() / 2])
    };

    let mut abs_dev: Vec<f64> = sorted.iter().map(|&v| (v - median).abs()).collect();
    abs_dev.sort_by(|a, b| a.total_cmp(b));
    let raw_mad = if abs_dev.len() % 2 == 1 {
        abs_dev[abs_dev.len() / 2]
    } else {
        0.5 * (abs_dev[abs_dev.len() / 2 - 1] + abs_dev[abs_dev.len() / 2])
    };
    (median, raw_mad * 1.4826)
}

/// Tukey biweight robust location estimator damping extreme tail samples smoothly to zero weight.
pub fn tukey_biweight_location(values: &[f64], c_tuning: f64, max_iters: usize) -> f64 {
    if values.is_empty() {
        return 0.0;
    }
    let (mut loc, mad) = median_and_mad(values);
    let scale = mad.max(1e-6);
    let c = c_tuning.max(2.0);

    for _ in 0..max_iters.max(1) {
        let mut num = 0.0f64;
        let mut den = 0.0f64;
        for &v in values {
            let u = (v - loc) / (c * scale);
            if u.abs() < 1.0 {
                let w = (1.0 - u * u).powi(2);
                num += w * v;
                den += w;
            }
        }
        if den <= 1e-12 {
            break;
        }
        let next = num / den;
        if (next - loc).abs() < 1e-9 {
            loc = next;
            break;
        }
        loc = next;
    }
    loc
}

/// Fits a robust affine line `y = slope * x + intercept` via Huber IRLS downweighting transient spikes.
pub fn fit_huber_irls(
    xs: &[f64],
    ys: &[f64],
    huber_k: f64,
    max_iters: usize,
) -> Result<HuberLinearFit, String> {
    let n = xs.len().min(ys.len());
    if n < 2 {
        return Err("at least 2 points required for Huber IRLS regression".into());
    }

    let mut weights = vec![1.0f64; n];
    let mut slope = 0.0f64;
    let mut intercept = ys[..n].iter().sum::<f64>() / (n as f64);
    let mut iters_done = 0usize;

    for iter in 0..max_iters.max(2) {
        iters_done = iter + 1;
        let mut sw = 0.0f64;
        let mut swx = 0.0f64;
        let mut swy = 0.0f64;
        for i in 0..n {
            let w = weights[i];
            sw += w;
            swx += w * xs[i];
            swy += w * ys[i];
        }
        if sw <= 1e-12 {
            break;
        }
        let mx = swx / sw;
        let my = swy / sw;

        let mut num = 0.0f64;
        let mut den = 0.0f64;
        for i in 0..n {
            let dx = xs[i] - mx;
            num += weights[i] * dx * (ys[i] - my);
            den += weights[i] * dx * dx;
        }
        let next_slope = if den.abs() > 1e-12 { num / den } else { 0.0 };
        let next_intercept = my - next_slope * mx;

        let delta = (next_slope - slope).abs() + (next_intercept - intercept).abs();
        slope = next_slope;
        intercept = next_intercept;

        let resids: Vec<f64> = (0..n).map(|i| ys[i] - (slope * xs[i] + intercept)).collect();
        let (_, mad) = median_and_mad(&resids);
        let sigma = mad.max(1e-5);
        let thresh = huber_k.max(0.5) * sigma;

        for (i, &r) in resids.iter().enumerate() {
            let ar = r.abs();
            weights[i] = if ar <= thresh { 1.0 } else { thresh / ar };
        }

        if delta < 1e-8 && iter >= 2 {
            break;
        }
    }

    let final_resids: Vec<f64> = (0..n).map(|i| (ys[i] - (slope * xs[i] + intercept)).abs()).collect();
    let (_, residual_mad) = median_and_mad(&final_resids);
    let thresh = huber_k.max(0.5) * residual_mad.max(1e-5);
    let outlier_count = final_resids.iter().filter(|&&r| r > thresh).count();

    Ok(HuberLinearFit {
        slope,
        intercept,
        residual_mad,
        outlier_count,
        iterations_run: iters_done,
    })
}

/// Computes trimmed mean dropping `trim_frac` from both tails symmetrically.
pub fn trimmed_mean(values: &[f64], trim_frac: f64) -> f64 {
    if values.is_empty() {
        return 0.0;
    }
    let mut sorted = values.to_vec();
    sorted.sort_by(|a, b| a.total_cmp(b));
    let k = ((sorted.len() as f64) * trim_frac.clamp(0.0, 0.45)).floor() as usize;
    let slice = &sorted[k..(sorted.len() - k)];
    if slice.is_empty() {
        sorted[sorted.len() / 2]
    } else {
        slice.iter().sum::<f64>() / (slice.len() as f64)
    }
}

/// Winsorizes `values` cleanly into `[lower_q, upper_q]` empirical quantiles without mutation.
pub fn winsorize_samples(values: &[f64], lower_q: f64, upper_q: f64) -> Vec<f64> {
    if values.is_empty() {
        return Vec::new();
    }
    let mut sorted = values.to_vec();
    sorted.sort_by(|a, b| a.total_cmp(b));
    let last = sorted.len() - 1;
    let lo_idx = ((lower_q.clamp(0.0, 0.49)) * (last as f64)).round() as usize;
    let hi_idx = ((upper_q.clamp(0.51, 1.0)) * (last as f64)).round() as usize;
    let lo = sorted[lo_idx.min(last)];
    let hi = sorted[hi_idx.min(last)].max(lo);
    values.iter().map(|&v| v.clamp(lo, hi)).collect()
}
