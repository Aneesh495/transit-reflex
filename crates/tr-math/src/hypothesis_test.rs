use serde::{Deserialize, Serialize};

/// Non-parametric two-sample Mann-Whitney U rank-sum report with normal approximation Z & Cohen d.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MannWhitneyReport {
    pub n_a: usize,
    pub n_b: usize,
    pub u_statistic: f64,
    pub z_score: f64,
    pub p_value_approx: f64,
    pub effect_size_cohen_d: f64,
    pub rank_biserial_r: f64,
}

/// Kolmogorov-Smirnov two-sample empirical CDF test report.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct KolmogorovSmirnovReport {
    pub d_statistic: f64,
    pub p_value_approx: f64,
    pub significant_at_05: bool,
}

/// Evaluates Mann-Whitney U rank-sum test (with tie correction) and Cohen's d between two samples.
pub fn mann_whitney_u_test(sample_a: &[f64], sample_b: &[f64]) -> MannWhitneyReport {
    let n_a = sample_a.len();
    let n_b = sample_b.len();
    if n_a == 0 || n_b == 0 {
        return MannWhitneyReport {
            n_a,
            n_b,
            u_statistic: 0.0,
            z_score: 0.0,
            p_value_approx: 1.0,
            effect_size_cohen_d: 0.0,
            rank_biserial_r: 0.0,
        };
    }

    let mut combined: Vec<(f64, bool)> = Vec::with_capacity(n_a + n_b);
    for &x in sample_a {
        combined.push((x, true));
    }
    for &y in sample_b {
        combined.push((y, false));
    }
    combined.sort_by(|p, q| p.0.total_cmp(&q.0));

    let total = combined.len();
    let mut rank_sum_a = 0.0_f64;
    let mut tie_corr = 0.0_f64;
    let mut i = 0usize;
    while i < total {
        let mut j = i + 1;
        while j < total && (combined[j].0 - combined[i].0).abs() <= 1e-12 {
            j += 1;
        }
        let tie_count = (j - i) as f64;
        if tie_count > 1.0 {
            tie_corr += tie_count * tie_count * tie_count - tie_count;
        }
        let avg_rank = 0.5 * ((i + 1) as f64 + (j as f64));
        for k in i..j {
            if combined[k].1 {
                rank_sum_a += avg_rank;
            }
        }
        i = j;
    }

    let na_f = n_a as f64;
    let nb_f = n_b as f64;
    let u_a = rank_sum_a - na_f * (na_f + 1.0) * 0.5;
    let u_b = na_f * nb_f - u_a;
    let u = u_a.min(u_b);

    let mu = 0.5 * na_f * nb_f;
    let n_tot = na_f + nb_f;
    let var_term = (n_tot + 1.0) - tie_corr / (n_tot * (n_tot - 1.0)).max(1.0);
    let sigma = (na_f * nb_f * var_term / 12.0).max(1e-12).sqrt();
    let z = ((u - mu).abs() - 0.5).max(0.0) / sigma;
    let p_val = (erfc_approx(z / std::f64::consts::SQRT_2)).clamp(0.0, 1.0);

    let mean_a = sample_a.iter().sum::<f64>() / na_f;
    let mean_b = sample_b.iter().sum::<f64>() / nb_f;
    let var_a = sample_a.iter().map(|x| (x - mean_a).powi(2)).sum::<f64>() / (na_f - 1.0).max(1.0);
    let var_b = sample_b.iter().map(|x| (x - mean_b).powi(2)).sum::<f64>() / (nb_f - 1.0).max(1.0);
    let pooled = (((na_f - 1.0) * var_a + (nb_f - 1.0) * var_b) / (na_f + nb_f - 2.0).max(1.0)).max(1e-12).sqrt();
    let cohen_d = (mean_a - mean_b) / pooled;
    let rank_r = 1.0 - (2.0 * u_a) / (na_f * nb_f);

    MannWhitneyReport {
        n_a,
        n_b,
        u_statistic: u,
        z_score: z,
        p_value_approx: p_val,
        effect_size_cohen_d: cohen_d,
        rank_biserial_r: rank_r,
    }
}

/// Two-sample Kolmogorov-Smirnov supremum empirical CDF test with asymptotic p-value.
pub fn kolmogorov_smirnov_two_sample(a: &[f64], b: &[f64]) -> KolmogorovSmirnovReport {
    if a.is_empty() || b.is_empty() {
        return KolmogorovSmirnovReport {
            d_statistic: 0.0,
            p_value_approx: 1.0,
            significant_at_05: false,
        };
    }
    let mut sa = a.to_vec();
    let mut sb = b.to_vec();
    sa.sort_by(|x, y| x.total_cmp(y));
    sb.sort_by(|x, y| x.total_cmp(y));

    let mut ia = 0usize;
    let mut ib = 0usize;
    let mut max_d = 0.0_f64;
    let na = sa.len() as f64;
    let nb = sb.len() as f64;

    while ia < sa.len() && ib < sb.len() {
        if sa[ia] <= sb[ib] {
            ia += 1;
        } else {
            ib += 1;
        }
        let d = ((ia as f64) / na - (ib as f64) / nb).abs();
        if d > max_d {
            max_d = d;
        }
    }

    let n_eff = (na * nb) / (na + nb);
    let lambda = (n_eff.sqrt() + 0.12 + 0.11 / n_eff.sqrt()) * max_d;
    let mut p_sum = 0.0_f64;
    for k in 1..=6 {
        let kf = k as f64;
        let term = 2.0 * (-2.0 * kf * kf * lambda * lambda).exp();
        if k % 2 == 1 {
            p_sum += term;
        } else {
            p_sum -= term;
        }
    }
    let p_val = p_sum.clamp(0.0, 1.0);
    KolmogorovSmirnovReport {
        d_statistic: max_d,
        p_value_approx: p_val,
        significant_at_05: p_val < 0.05,
    }
}

/// Applies Benjamini-Hochberg false discovery rate (FDR) step-up adjustment to raw p-values.
pub fn benjamini_hochberg_fdr(p_values: &[f64], alpha: f64) -> Vec<(usize, f64, bool)> {
    let m = p_values.len();
    if m == 0 {
        return Vec::new();
    }
    let mut indexed: Vec<(usize, f64)> = p_values.iter().copied().enumerate().collect();
    indexed.sort_by(|a, b| a.1.total_cmp(&b.1));

    let mut adj = vec![1.0_f64; m];
    let mut running_min = 1.0_f64;
    for rank_rev in (0..m).rev() {
        let rank = (rank_rev + 1) as f64;
        let q = (indexed[rank_rev].1 * (m as f64) / rank).min(running_min).clamp(0.0, 1.0);
        running_min = q;
        adj[indexed[rank_rev].0] = q;
    }

    adj.into_iter()
        .enumerate()
        .map(|(idx, q)| (idx, q, q <= alpha))
        .collect()
}

/// Complementary error function Abramowitz & Stegun rational approximation (max error < 1.5e-7).
fn erfc_approx(x: f64) -> f64 {
    let z = x.abs();
    let t = 1.0 / (1.0 + 0.5 * z);
    let r = t
        * (-z * z - 1.26551223
            + t * (1.00002368
                + t * (0.37409196
                    + t * (0.09678418
                        + t * (-0.18628806
                            + t * (0.27886807
                                + t * (-1.13520398
                                    + t * (1.48851587
                                        + t * (-0.82215223 + t * 0.17087277)))))))))
            .exp();
    if x >= 0.0 { r } else { 2.0 - r }
}
