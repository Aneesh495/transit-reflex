use std::collections::BTreeSet;

use serde::{Deserialize, Serialize};
use tr_world::{DifficultyStratum, WorldConfig};

use crate::viability::ChunkGenerator;

/// Combinatorial coverage metrics across procedural obstacle/surface/coin pairs.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PairwiseCoverageReport {
    pub seed_base: u64,
    pub stratum: DifficultyStratum,
    pub chunks_scanned: usize,
    pub distinct_patterns: usize,
    pub distinct_obs_coin_pairs: usize,
    pub distinct_surface_obs_pairs: usize,
    pub certified_ratio: f64,
    pub dual_feasible_ratio: f64,
}

impl PairwiseCoverageReport {
    /// Summarizes combinatorial generator diversity in Markdown.
    pub fn to_markdown(&self) -> String {
        format!(
            "- Stratum `{}` (`{}` chunks): patterns=`{}`, obs-coin pairs=`{}`, surface-obs pairs=`{}`, certified=`{:.1}%`, dual=`{:.1}%`",
            self.stratum.as_str(),
            self.chunks_scanned,
            self.distinct_patterns,
            self.distinct_obs_coin_pairs,
            self.distinct_surface_obs_pairs,
            self.certified_ratio * 100.0,
            self.dual_feasible_ratio * 100.0
        )
    }
}

/// Scans `chunks` generated chunks and computes pairwise entity diversity + certification rates.
pub fn measure_generator_pairwise_coverage(
    seed_base: u64,
    stratum: DifficultyStratum,
    chunks: usize,
    config: &WorldConfig,
) -> PairwiseCoverageReport {
    let gen = ChunkGenerator::new(seed_base, stratum, config.clone());
    let mut patterns = BTreeSet::new();
    let mut obs_coin_pairs = BTreeSet::new();
    let mut surf_obs_pairs = BTreeSet::new();
    let mut certified = 0usize;
    let mut dual = 0usize;

    for idx in 0..chunks {
        let ch = gen.next_certified_chunk(idx as u64, (idx as f64) * config.chunk_length_m);
        patterns.insert(ch.pattern.as_str().to_string());
        if let Some(w) = &ch.witness {
            certified += 1;
            if w.avoid_coins_feasible {
                dual += 1;
            }
        }

        for ob in &ch.obstacles {
            for coin in &ch.coins {
                if (coin.pos.z - ob.bounds.min.z).abs() < 8.0 {
                    obs_coin_pairs.insert(format!("{:?}->{:?}", ob.kind, coin.placement));
                }
            }
            for seg in &ch.surfaces {
                if ob.bounds.min.z <= seg.z_end && ob.bounds.max.z >= seg.z_start {
                    surf_obs_pairs.insert(format!("{:?}+{:?}", seg.kind, ob.kind));
                }
            }
        }
    }

    let denom = chunks.max(1) as f64;
    PairwiseCoverageReport {
        seed_base,
        stratum,
        chunks_scanned: chunks,
        distinct_patterns: patterns.len(),
        distinct_obs_coin_pairs: obs_coin_pairs.len(),
        distinct_surface_obs_pairs: surf_obs_pairs.len(),
        certified_ratio: (certified as f64) / denom,
        dual_feasible_ratio: (dual as f64) / denom,
    }
}
