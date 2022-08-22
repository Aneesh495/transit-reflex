use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};
use tr_world::{CoinPlacementKind, DifficultyStratum, ObstacleKind, WorldConfig};

use crate::viability::ChunkGenerator;

/// Distribution and diversity audit across generated corridor chunks.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ChunkDistributionReport {
    pub seed_base: u64,
    pub stratum: DifficultyStratum,
    pub total_chunks: usize,
    pub lane_obstacle_counts: [usize; 3],
    pub lane_balance_chi_sq: f64,
    pub pattern_histogram: BTreeMap<String, usize>,
    pub archetype_histogram: BTreeMap<String, usize>,
    pub coin_kind_histogram: BTreeMap<String, usize>,
    pub pattern_shannon_entropy: f64,
    pub fork_left_right_ratio: f64,
    pub balanced_distribution_ok: bool,
}

impl ChunkDistributionReport {
    /// Renders a structured Markdown distribution audit summary.
    pub fn to_markdown(&self) -> String {
        let mut s = format!(
            "### Generator Statistical Audit (`{}` / {} chunks)\n\n- Lane Obstacle Balance `[L, C, R]`: `{:?}` (Chi-sq = `{:.3}`)\n- Pattern Shannon Entropy: `{:.3}` bits\n- Fork Left/Right Direction Ratio: `{:.3}`\n- Distribution Balanced: `{}`\n\n| Pattern | Count |\n| --- | ---: |\n",
            self.stratum.as_str(),
            self.total_chunks,
            self.lane_obstacle_counts,
            self.lane_balance_chi_sq,
            self.pattern_shannon_entropy,
            self.fork_left_right_ratio,
            self.balanced_distribution_ok
        );
        for (pat, cnt) in &self.pattern_histogram {
            s.push_str(&format!("| `{}` | {} |\n", pat, cnt));
        }
        s
    }
}

fn shannon_entropy_bits(counts: &BTreeMap<String, usize>) -> f64 {
    let total: usize = counts.values().sum();
    if total == 0 {
        return 0.0;
    }
    let n = total as f64;
    let mut h = 0.0f64;
    for &c in counts.values() {
        if c > 0 {
            let p = (c as f64) / n;
            h -= p * p.log2();
        }
    }
    h
}

/// Audits lane uniformity, motif entropy, archetype spread, and fork symmetry over `chunks`.
pub fn audit_generator_distribution(
    seed_base: u64,
    stratum: DifficultyStratum,
    chunks: usize,
    config: &WorldConfig,
) -> ChunkDistributionReport {
    let gen = ChunkGenerator::new(seed_base, stratum, config.clone());
    let mut lane_counts = [0usize; 3];
    let mut pat_hist: BTreeMap<String, usize> = BTreeMap::new();
    let mut arch_hist: BTreeMap<String, usize> = BTreeMap::new();
    let mut coin_hist: BTreeMap<String, usize> = BTreeMap::new();
    let mut fork_pos = 0usize;
    let mut fork_neg = 0usize;

    for i in 0..chunks {
        let ch = gen.next_certified_chunk(i as u64, (i as f64) * config.chunk_length_m);
        *pat_hist.entry(ch.pattern.as_str().to_string()).or_insert(0) += 1;

        for obs in &ch.obstacles {
            lane_counts[obs.lane.index()] += 1;
            let label = match obs.kind {
                ObstacleKind::LowHurdle => "low-hurdle",
                ObstacleKind::HighGantry => "high-gantry",
                ObstacleKind::FullPillar => "full-pillar",
                ObstacleKind::ForkDivider => "fork-divider",
                ObstacleKind::ExpressTram => "express-tram",
                ObstacleKind::FreightCar => "freight-car",
                ObstacleKind::SweepDrone => "sweep-drone",
            };
            *arch_hist.entry(label.to_string()).or_insert(0) += 1;
        }

        for coin in &ch.coins {
            let ck = match coin.placement {
                CoinPlacementKind::OptionalSafe => "optional-safe",
                CoinPlacementKind::RiskReward => "risk-reward",
                CoinPlacementKind::DualConflict => "dual-conflict",
            };
            *coin_hist.entry(ck.to_string()).or_insert(0) += 1;
        }

        for fk in &ch.forks {
            if fk.allowed_dir >= 0 {
                fork_pos += 1;
            } else {
                fork_neg += 1;
            }
        }
    }

    let total_obs = (lane_counts[0] + lane_counts[1] + lane_counts[2]).max(1) as f64;
    let expected = total_obs / 3.0;
    let chi_sq = lane_counts
        .iter()
        .map(|&c| {
            let diff = (c as f64) - expected;
            (diff * diff) / expected.max(1.0)
        })
        .sum::<f64>();

    let entropy = shannon_entropy_bits(&pat_hist);
    let fork_ratio = if fork_pos + fork_neg == 0 {
        1.0
    } else {
        (fork_pos.max(1) as f64) / (fork_neg.max(1) as f64)
    };
    let balanced_ok = chunks == 0 || (chi_sq < total_obs * 0.45 && pat_hist.len() >= 2);

    ChunkDistributionReport {
        seed_base,
        stratum,
        total_chunks: chunks,
        lane_obstacle_counts: lane_counts,
        lane_balance_chi_sq: chi_sq,
        pattern_histogram: pat_hist,
        archetype_histogram: arch_hist,
        coin_kind_histogram: coin_hist,
        pattern_shannon_entropy: entropy,
        fork_left_right_ratio: fork_ratio,
        balanced_distribution_ok: balanced_ok,
    }
}
