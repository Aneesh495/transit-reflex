use serde::{Deserialize, Serialize};
use tr_world::{DifficultyStratum, WorldConfig};

use crate::patterns::{build_pattern_chunk, PatternKind, TrackChunk};
use crate::viability::{ChunkGenerator, ViabilityProver};

/// Cross-chunk handoff and lead-time diagnostics for bounded chunk generation.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ChunkBoundaryAudit {
    pub total_chunks_audited: usize,
    pub certified_survival_chunks: usize,
    pub dual_feasible_chunks: usize,
    pub conflict_chunks: usize,
    pub lead_time_violations: usize,
    pub min_witness_clearance_m: f64,
}

/// Audits a sequence of chunks for lead-time bounds, constrained overlap, and witness validity.
pub fn audit_chunk_stream(
    seed: u64,
    stratum: DifficultyStratum,
    count: usize,
    config: &WorldConfig,
) -> ChunkBoundaryAudit {
    let gen = ChunkGenerator::new(seed, stratum, config.clone());
    let mut certified = 0usize;
    let mut dual = 0usize;
    let mut conflict = 0usize;
    let mut lead_violations = 0usize;
    let mut min_clr = f64::INFINITY;

    for idx in 0..count {
        let z0 = (idx as f64) * config.chunk_length_m;
        let chunk: TrackChunk = gen.next_certified_chunk(idx as u64, z0);

        // Verify no static obstacle sits inside the entry lead buffer `[z_start, z_start + lead_buffer_m]`.
        let entry_viol = chunk.obstacles.iter().any(|o| {
            !o.kind.is_moving() && o.bounds.min.z < chunk.z_start + chunk.lead_buffer_m
        });
        if entry_viol {
            lead_violations += 1;
        }

        if let Some(w) = &chunk.witness {
            certified += 1;
            min_clr = min_clr.min(w.min_clearance_m);
            if w.avoid_coins_feasible {
                dual += 1;
            } else {
                conflict += 1;
            }
        }
    }

    ChunkBoundaryAudit {
        total_chunks_audited: count,
        certified_survival_chunks: certified,
        dual_feasible_chunks: dual,
        conflict_chunks: conflict,
        lead_time_violations: lead_violations,
        min_witness_clearance_m: if min_clr.is_finite() { min_clr } else { 0.0 },
    }
}

/// Evaluates all pattern archetypes including impossible and dual-conflict stress seeds.
pub fn catalog_pattern_matrix(seed: u64, config: &WorldConfig) -> Vec<(PatternKind, bool, bool)> {
    let all = [
        PatternKind::OpenSlalom,
        PatternKind::SimultaneousHeadroomFloor,
        PatternKind::NarrowJumpWindow,
        PatternKind::LateralBlockageFork,
        PatternKind::DifferentialSpeedPinch,
        PatternKind::RampEndingHazard,
        PatternKind::OccludedBehindTram,
        PatternKind::DualCoinConflictWall,
        PatternKind::ImpossibleFullWall,
    ];

    all.iter()
        .enumerate()
        .map(|(i, &pat)| {
            let mut ch = build_pattern_chunk(
                i as u64,
                seed,
                DifficultyStratum::Adversarial,
                pat,
                0.0,
                config,
            );
            let surv = ViabilityProver::certify_chunk(&mut ch, config);
            let avoid = ch
                .witness
                .as_ref()
                .map(|w| w.avoid_coins_feasible)
                .unwrap_or(false);
            (pat, surv, avoid)
        })
        .collect()
}
