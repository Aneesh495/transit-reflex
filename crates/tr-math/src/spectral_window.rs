use serde::{Deserialize, Serialize};

/// Discrete Real Fourier Transform power spectrum summary for trajectory oscillation audits.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SpectralSummary {
    pub sample_count: usize,
    pub sample_rate_hz: f64,
    pub total_ac_power: f64,
    pub peak_frequency_hz: f64,
    pub peak_power: f64,
    pub spectral_entropy: f64,
}

/// Evaluates real DFT magnitude spectrum over `signal` sampled at `sample_rate_hz`,
/// isolating oscillatory controller chatter vs smooth tracking motion.
pub fn analyze_discrete_spectrum(signal: &[f64], sample_rate_hz: f64) -> SpectralSummary {
    let n = signal.len();
    if n < 2 || sample_rate_hz <= 0.0 {
        return SpectralSummary {
            sample_count: n,
            sample_rate_hz,
            total_ac_power: 0.0,
            peak_frequency_hz: 0.0,
            peak_power: 0.0,
            spectral_entropy: 0.0,
        };
    }

    let mean = signal.iter().sum::<f64>() / (n as f64);
    let centered: Vec<f64> = signal.iter().map(|&v| v - mean).collect();
    let max_bin = n / 2;
    let mut powers = Vec::with_capacity(max_bin);
    let mut total_power = 0.0f64;
    let mut peak_bin = 1usize;
    let mut peak_pwr = 0.0f64;

    for k in 1..=max_bin {
        let mut re = 0.0f64;
        let mut im = 0.0f64;
        let angle_step = -2.0 * std::f64::consts::PI * (k as f64) / (n as f64);
        for (idx, &x) in centered.iter().enumerate() {
            let ang = angle_step * (idx as f64);
            re += x * ang.cos();
            im += x * ang.sin();
        }
        let pwr = (re * re + im * im) / ((n * n) as f64);
        total_power += pwr;
        if pwr > peak_pwr {
            peak_pwr = pwr;
            peak_bin = k;
        }
        powers.push(pwr);
    }

    let mut entropy = 0.0f64;
    if total_power > 1e-12 {
        for &p in &powers {
            let norm = p / total_power;
            if norm > 1e-12 {
                entropy -= norm * norm.log2();
            }
        }
    }

    let peak_freq = (peak_bin as f64) * sample_rate_hz / (n as f64);
    SpectralSummary {
        sample_count: n,
        sample_rate_hz,
        total_ac_power: total_power,
        peak_frequency_hz: peak_freq,
        peak_power: peak_pwr,
        spectral_entropy: entropy,
    }
}

/// Measures exponential smoothing jitter energy attenuation ratio across a control action sequence.
pub fn compute_chatter_index(discrete_actions: &[u8]) -> f64 {
    if discrete_actions.len() < 2 {
        return 0.0;
    }
    let switches = discrete_actions
        .windows(2)
        .filter(|w| w[0] != w[1])
        .count();
    (switches as f64) / ((discrete_actions.len() - 1) as f64)
}
