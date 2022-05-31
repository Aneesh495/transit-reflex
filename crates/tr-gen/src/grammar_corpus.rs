use serde::{Deserialize, Serialize};
use tr_math::derive_seed;
use tr_world::{DifficultyStratum, WorldConfig};

use crate::patterns::{build_pattern_chunk, PatternKind, TrackChunk};
use crate::viability::ViabilityProver;

/// Context-free macro-corridor motif chaining adjacent chunks into structured multi-chunk sequences.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum CorridorMotifKind {
    StationOverpassSequence,
    ExpressBypassSiding,
    TripleSwitchingYard,
    SuspendedSkywalk,
}

impl CorridorMotifKind {
    pub const ALL: [Self; 4] = [
        Self::StationOverpassSequence,
        Self::ExpressBypassSiding,
        Self::TripleSwitchingYard,
        Self::SuspendedSkywalk,
    ];

    pub const fn as_str(self) -> &'static str {
        match self {
            Self::StationOverpassSequence => "station-overpass-sequence",
            Self::ExpressBypassSiding => "express-bypass-siding",
            Self::TripleSwitchingYard => "triple-switching-yard",
            Self::SuspendedSkywalk => "suspended-skywalk",
        }
    }

    /// Expands a grammar motif non-terminal into an ordered sequence of chunk archetypes.
    pub fn expand_patterns(self) -> &'static [PatternKind] {
        match self {
            Self::StationOverpassSequence => &[
                PatternKind::RampEndingHazard,
                PatternKind::SimultaneousHeadroomFloor,
                PatternKind::OpenSlalom,
            ],
            Self::ExpressBypassSiding => &[
                PatternKind::OccludedBehindTram,
                PatternKind::DifferentialSpeedPinch,
                PatternKind::LateralBlockageFork,
            ],
            Self::TripleSwitchingYard => &[
                PatternKind::LateralBlockageFork,
                PatternKind::NarrowJumpWindow,
                PatternKind::SimultaneousHeadroomFloor,
            ],
            Self::SuspendedSkywalk => &[
                PatternKind::OpenSlalom,
                PatternKind::RampEndingHazard,
                PatternKind::OccludedBehindTram,
            ],
        }
    }
}

/// Structural complexity signature summarizing obstacle density and viability margins across a sequence.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CorpusFingerprint {
    pub motif: CorridorMotifKind,
    pub seed: u64,
    pub chunk_count: usize,
    pub total_obstacles: usize,
    pub total_surfaces: usize,
    pub total_coins: usize,
    pub certified_survival_chunks: usize,
    pub dual_feasible_chunks: usize,
    pub min_witness_clearance_m: f64,
}

/// Compiles a certified multi-chunk corridor corpus matching `motif` and computes its structural fingerprint.
pub fn compile_motif_corpus(
    motif: CorridorMotifKind,
    master_seed: u64,
    stratum: DifficultyStratum,
    cfg: &WorldConfig,
) -> (Vec<TrackChunk>, CorpusFingerprint) {
    let patterns = motif.expand_patterns();
    let mut chunks = Vec::with_capacity(patterns.len());
    let mut total_obs = 0usize;
    let mut total_surf = 0usize;
    let mut total_coins = 0usize;
    let mut cert_ok = 0usize;
    let mut dual_ok = 0usize;
    let mut min_clr = f64::INFINITY;

    for (idx, &pat) in patterns.iter().enumerate() {
        let z0 = (idx as f64) * cfg.chunk_length_m;
        let sub_seed = derive_seed(master_seed, 0x4D4F_5449, (motif as u64) * 16 + idx as u64);
        let mut ch = build_pattern_chunk(idx as u64, sub_seed, stratum, pat, z0, cfg);
        let ok = ViabilityProver::certify_chunk(&mut ch, cfg);
        if ok {
            cert_ok += 1;
        }
        if let Some(w) = &ch.witness {
            if w.avoid_coins_feasible {
                dual_ok += 1;
            }
            min_clr = min_clr.min(w.min_clearance_m);
        }
        total_obs += ch.obstacles.len();
        total_surf += ch.surfaces.len();
        total_coins += ch.coins.len();
        chunks.push(ch);
    }

    let fp = CorpusFingerprint {
        motif,
        seed: master_seed,
        chunk_count: chunks.len(),
        total_obstacles: total_obs,
        total_surfaces: total_surf,
        total_coins,
        certified_survival_chunks: cert_ok,
        dual_feasible_chunks: dual_ok,
        min_witness_clearance_m: if min_clr.is_finite() { min_clr } else { 0.0 },
    };
    (chunks, fp)
}
