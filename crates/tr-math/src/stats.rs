use serde::{Deserialize, Serialize};

use crate::rng::SplitMix64;

/// Streaming Welford accumulator for exact online mean, variance, and extrema.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StreamingStats {
    pub count: u64,
    pub mean: f64,
    m2: f64,
    pub min: f64,
    pub max: f64,
}

impl Default for StreamingStats {
    fn default() -> Self {
        Self {
            count: 0,
            mean: 0.0,
            m2: 0.0,
            min: f64::INFINITY,
            max: f64::NEG_INFINITY,
        }
    }
}

impl StreamingStats {
    pub fn push(&mut self, value: f64) {
        if !value.is_finite() {
            return;
        }
        self.count += 1;
        let delta = value - self.mean;
        self.mean += delta / (self.count as f64);
        let delta2 = value - self.mean;
        self.m2 += delta * delta2;
        if value < self.min {
            self.min = value;
        }
        if value > self.max {
            self.max = value;
        }
    }

    pub fn variance(&self) -> f64 {
        if self.count < 2 {
            0.0
        } else {
            self.m2 / ((self.count - 1) as f64)
        }
    }

    pub fn std_dev(&self) -> f64 {
        self.variance().sqrt()
    }
}

/// Binomial rate with exact 95% Wilson score confidence interval.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct BinomialConfidence {
    pub successes: u64,
    pub trials: u64,
    pub rate: f64,
    pub ci95_low: f64,
    pub ci95_high: f64,
}

impl BinomialConfidence {
    /// Computes Wilson score 95% interval (`z = 1.959964`) cleanly even near `p = 0` or `p = 1`.
    pub fn wilson_95(successes: u64, trials: u64) -> Self {
        if trials == 0 {
            return Self {
                successes: 0,
                trials: 0,
                rate: 0.0,
                ci95_low: 0.0,
                ci95_high: 0.0,
            };
        }
        let n = trials as f64;
        let p = (successes.min(trials) as f64) / n;
        let z = 1.959_963_984_540_054_f64;
        let z2 = z * z;
        let denom = 1.0 + z2 / n;
        let center = (p + z2 / (2.0 * n)) / denom;
        let half = (z * ((p * (1.0 - p) / n) + z2 / (4.0 * n * n)).sqrt()) / denom;
        Self {
            successes,
            trials,
            rate: p,
            ci95_low: (center - half).clamp(0.0, 1.0),
            ci95_high: (center + half).clamp(0.0, 1.0),
        }
    }
}

/// Summary percentiles computed deterministically from a sample slice.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct QuantileSummary {
    pub count: usize,
    pub mean: f64,
    pub std_dev: f64,
    pub p05: f64,
    pub p50: f64,
    pub p95: f64,
    pub p99: f64,
}

pub fn summarize_quantiles(values: &[f64]) -> QuantileSummary {
    if values.is_empty() {
        return QuantileSummary {
            count: 0,
            mean: 0.0,
            std_dev: 0.0,
            p05: 0.0,
            p50: 0.0,
            p95: 0.0,
            p99: 0.0,
        };
    }
    let mut stats = StreamingStats::default();
    let mut sorted = Vec::with_capacity(values.len());
    for &v in values {
        if v.is_finite() {
            stats.push(v);
            sorted.push(v);
        }
    }
    sorted.sort_by(|a, b| a.total_cmp(b));
    let pick = |q: f64| -> f64 {
        if sorted.is_empty() {
            return 0.0;
        }
        let idx = ((q * ((sorted.len() - 1) as f64)).round() as usize).min(sorted.len() - 1);
        sorted[idx]
    };
    QuantileSummary {
        count: sorted.len(),
        mean: stats.mean,
        std_dev: stats.std_dev(),
        p05: pick(0.05),
        p50: pick(0.50),
        p95: pick(0.95),
        p99: pick(0.99),
    }
}

/// Deterministic paired bootstrap 95% confidence interval for mean difference `a - b`.
pub fn paired_bootstrap_diff_ci(
    a: &[f64],
    b: &[f64],
    resamples: usize,
    seed: u64,
) -> (f64, f64, f64) {
    let n = a.len().min(b.len());
    if n == 0 {
        return (0.0, 0.0, 0.0);
    }
    let diffs: Vec<f64> = (0..n).map(|i| a[i] - b[i]).collect();
    let observed_mean = diffs.iter().sum::<f64>() / (n as f64);

    let mut rng = SplitMix64::new(seed);
    let r = resamples.max(100);
    let mut boot_means = Vec::with_capacity(r);
    for _ in 0..r {
        let mut sum = 0.0;
        for _ in 0..n {
            sum += diffs[rng.range_usize(n)];
        }
        boot_means.push(sum / (n as f64));
    }
    boot_means.sort_by(|x, y| x.total_cmp(y));
    let lo = boot_means[(0.025 * ((r - 1) as f64)).floor() as usize];
    let hi = boot_means[(0.975 * ((r - 1) as f64)).ceil() as usize];
    (observed_mean, lo, hi)
}
