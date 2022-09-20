use serde::{Deserialize, Serialize};
use tr_world::{DifficultyStratum, WorldConfig};

use crate::viability::ChunkGenerator;

/// Summary point quantifying obstacle, tram, coin, and clearance densities for one seed batch.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StratumDensityPoint {
    pub stratum: DifficultyStratum,
    pub chunks_sampled: usize,
    pub mean_obstacles_per_chunk: f64,
    pub mean_moving_vehicles_per_chunk: f64,
    pub mean_coins_per_chunk: f64,
    pub mean_forks_per_chunk: f64,
    pub mean_witness_clearance_m: f64,
    pub min_witness_clearance_m: f64,
}

/// Complete parametric difficulty calibration corpus across all four strata.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DifficultyCalibrationCorpus {
    pub seed_base: u64,
    pub chunks_per_stratum: usize,
    pub strata: Vec<StratumDensityPoint>,
}

impl DifficultyCalibrationCorpus {
    /// Formats difficulty calibration curves as a Markdown table.
    pub fn to_markdown(&self) -> String {
        let mut s = String::from(
            "| Stratum | Chunks | Obs/Chunk | Moving/Chunk | Coins/Chunk | Mean Clr (m) | Min Clr (m) |\n| --- | ---: | ---: | ---: | ---: | ---: | ---: |\n",
        );
        for p in &self.strata {
            s.push_str(&format!(
                "| `{}` | {} | {:.2} | {:.2} | {:.2} | {:.3} | {:.3} |\n",
                p.stratum.as_str(),
                p.chunks_sampled,
                p.mean_obstacles_per_chunk,
                p.mean_moving_vehicles_per_chunk,
                p.mean_coins_per_chunk,
                p.mean_witness_clearance_m,
                p.min_witness_clearance_m
            ));
        }
        s
    }

    /// Exports density curves as CSV.
    pub fn to_csv(&self) -> String {
        let mut s = String::from(
            "stratum,chunks,obs_per_chunk,moving_per_chunk,coins_per_chunk,forks_per_chunk,mean_clearance_m,min_clearance_m\n",
        );
        for p in &self.strata {
            s.push_str(&format!(
                "{},{},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4}\n",
                p.stratum.as_str(),
                p.chunks_sampled,
                p.mean_obstacles_per_chunk,
                p.mean_moving_vehicles_per_chunk,
                p.mean_coins_per_chunk,
                p.mean_forks_per_chunk,
                p.mean_witness_clearance_m,
                p.min_witness_clearance_m
            ));
        }
        s
    }
}

/// Evaluates obstacle density and witness margin calibration curves across all 4 `DifficultyStratum` variants.
pub fn build_difficulty_calibration_corpus(
    seed_base: u64,
    chunks_per_stratum: usize,
    config: &WorldConfig,
) -> DifficultyCalibrationCorpus {
    let strata_list = [
        DifficultyStratum::Calm,
        DifficultyStratum::Standard,
        DifficultyStratum::Adversarial,
        DifficultyStratum::DualFeasible,
    ];
    let mut points = Vec::with_capacity(4);
    let count = chunks_per_stratum.max(1);

    for (idx, stratum) in strata_list.into_iter().enumerate() {
        let gen = ChunkGenerator::new(
            seed_base.wrapping_add((idx as u64 + 1) * 97),
            stratum,
            config.clone(),
        );
        let mut obs_tot = 0usize;
        let mut mov_tot = 0usize;
        let mut coin_tot = 0usize;
        let mut fork_tot = 0usize;
        let mut clr_sum = 0.0f64;
        let mut clr_cnt = 0usize;
        let mut min_clr = f64::INFINITY;

        for c_idx in 0..count {
            let ch = gen.next_certified_chunk(c_idx as u64, (c_idx as f64) * config.chunk_length_m);
            obs_tot += ch.obstacles.len();
            mov_tot += ch.obstacles.iter().filter(|o| o.kind.is_moving()).count();
            coin_tot += ch.coins.len();
            fork_tot += ch.forks.len();
            if let Some(w) = &ch.witness {
                clr_sum += w.min_clearance_m;
                clr_cnt += 1;
                if w.min_clearance_m < min_clr {
                    min_clr = w.min_clearance_m;
                }
            }
        }

        let cf = count as f64;
        points.push(StratumDensityPoint {
            stratum,
            chunks_sampled: count,
            mean_obstacles_per_chunk: (obs_tot as f64) / cf,
            mean_moving_vehicles_per_chunk: (mov_tot as f64) / cf,
            mean_coins_per_chunk: (coin_tot as f64) / cf,
            mean_forks_per_chunk: (fork_tot as f64) / cf,
            mean_witness_clearance_m: if clr_cnt > 0 { clr_sum / (clr_cnt as f64) } else { 0.0 },
            min_witness_clearance_m: if min_clr.is_finite() { min_clr } else { 0.0 },
        });
    }

    DifficultyCalibrationCorpus {
        seed_base,
        chunks_per_stratum: count,
        strata: points,
    }
}
