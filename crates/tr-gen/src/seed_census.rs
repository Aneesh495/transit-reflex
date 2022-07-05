use std::collections::BTreeMap;

use rayon::prelude::*;
use serde::{Deserialize, Serialize};
use tr_math::{summarize_quantiles, QuantileSummary};
use tr_world::{DifficultyStratum, WorldConfig};

use crate::viability::ChunkGenerator;

/// Per-pattern statistical census over a stratified sweep of generated chunks.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SeedCensusReport {
    pub seed_base: u64,
    pub stratum: DifficultyStratum,
    pub total_chunks_sampled: usize,
    pub survival_certified_count: usize,
    pub dual_feasible_count: usize,
    pub fallback_slalom_count: usize,
    pub clearance_quantiles_m: QuantileSummary,
    pub pattern_histogram: BTreeMap<String, usize>,
}

/// Runs a parallel Rayon stratified census over `num_seeds * chunks_per_seed` certified chunks,
/// measuring dual feasibility yield, pattern balance, and survival clearance distribution.
pub fn run_seed_census(
    seed_base: u64,
    stratum: DifficultyStratum,
    num_seeds: usize,
    chunks_per_seed: u64,
    config: &WorldConfig,
) -> SeedCensusReport {
    let rows: Vec<_> = (0..num_seeds)
        .into_par_iter()
        .map(|s_idx| {
            let seed = seed_base + (s_idx as u64) * 101;
            let gen = ChunkGenerator::new(seed, stratum, config.clone());
            let mut clearances = Vec::with_capacity(chunks_per_seed as usize);
            let mut pats = Vec::with_capacity(chunks_per_seed as usize);
            let mut surv_ok = 0usize;
            let mut dual_ok = 0usize;
            let mut fallback = 0usize;

            for idx in 0..chunks_per_seed {
                let planned = gen.select_pattern(idx);
                let ch = gen.next_certified_chunk(idx, (idx as f64) * config.chunk_length_m);
                if ch.pattern != planned {
                    fallback += 1;
                }
                pats.push(ch.pattern.as_str().to_string());
                if let Some(w) = &ch.witness {
                    surv_ok += 1;
                    if w.avoid_coins_feasible {
                        dual_ok += 1;
                    }
                    clearances.push(w.min_clearance_m.min(2.5));
                }
            }
            (surv_ok, dual_ok, fallback, clearances, pats)
        })
        .collect();

    let mut total_surv = 0usize;
    let mut total_dual = 0usize;
    let mut total_fb = 0usize;
    let mut all_clr = Vec::new();
    let mut hist: BTreeMap<String, usize> = BTreeMap::new();

    for (surv, dual, fb, clr, pats) in rows {
        total_surv += surv;
        total_dual += dual;
        total_fb += fb;
        all_clr.extend(clr);
        for p in pats {
            *hist.entry(p).or_insert(0) += 1;
        }
    }

    SeedCensusReport {
        seed_base,
        stratum,
        total_chunks_sampled: num_seeds * (chunks_per_seed as usize),
        survival_certified_count: total_surv,
        dual_feasible_count: total_dual,
        fallback_slalom_count: total_fb,
        clearance_quantiles_m: summarize_quantiles(&all_clr),
        pattern_histogram: hist,
    }
}
