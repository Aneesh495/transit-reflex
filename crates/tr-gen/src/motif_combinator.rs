use serde::{Deserialize, Serialize};
use tr_world::{DifficultyStratum, Lane, WorldConfig};

use crate::overlap_graph::{verify_chunk_handoff, ChunkHandoffEdge};
use crate::patterns::{build_pattern_chunk, PatternKind, TrackChunk};
use crate::viability::ViabilityProver;

/// Composite sequence of adversarial patterns stitched and proven end-to-end as one rail segment.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StitchedMotifChain {
    pub seed: u64,
    pub stratum: DifficultyStratum,
    pub chunks: Vec<TrackChunk>,
    pub handoff_edges: Vec<ChunkHandoffEdge>,
    pub reachable_lane_matrix: [[bool; 3]; 3],
    pub any_entry_reaches_exit: bool,
    pub dual_feasible_chain: bool,
}

impl StitchedMotifChain {
    /// Summarizes boolean 3x3 reachability transition matrix over the full stitched chain.
    pub fn reachable_lane_count(&self) -> usize {
        self.reachable_lane_matrix
            .iter()
            .flatten()
            .filter(|&&ok| ok)
            .count()
    }
}

fn lane_passability_in_chunk(chunk: &TrackChunk) -> [[bool; 3]; 3] {
    let mut adj = [[false; 3]; 3];
    for from in Lane::ALL {
        for to in Lane::ALL {
            let blocked_direct = chunk.obstacles.iter().any(|o| {
                o.kind == tr_world::ObstacleKind::FullPillar && o.lane == to && o.lane == from
            });
            let seam_blocked = if from.0 + 1 == to.0 {
                chunk
                    .forks
                    .iter()
                    .any(|f| f.seam == from.0 && f.allowed_dir < 0)
            } else if to.0 + 1 == from.0 {
                chunk
                    .forks
                    .iter()
                    .any(|f| f.seam == to.0 && f.allowed_dir > 0)
            } else if from == to {
                blocked_direct
            } else {
                false
            };
            adj[from.index()][to.index()] = !seam_blocked;
        }
    }
    adj
}

fn bool_mat_mul(a: &[[bool; 3]; 3], b: &[[bool; 3]; 3]) -> [[bool; 3]; 3] {
    let mut out = [[false; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            let mut ok = false;
            for k in 0..3 {
                if a[i][k] && b[k][j] {
                    ok = true;
                    break;
                }
            }
            out[i][j] = ok;
        }
    }
    out
}

/// Stitches an ordered sequence of `PatternKind` templates, certifies viability and handoffs,
/// and computes the exact boolean reachability semigroup matrix from chain entry to exit.
pub fn build_and_verify_motif_chain(
    seed: u64,
    stratum: DifficultyStratum,
    patterns: &[PatternKind],
    config: &WorldConfig,
) -> StitchedMotifChain {
    let mut chunks = Vec::with_capacity(patterns.len());
    let mut edges = Vec::new();
    let mut reach = [[true, false, false], [false, true, false], [false, false, true]];
    let mut dual_ok = true;

    for (idx, &pat) in patterns.iter().enumerate() {
        let z0 = (idx as f64) * config.chunk_length_m;
        let mut ch = build_pattern_chunk(idx as u64, seed.wrapping_add(idx as u64), stratum, pat, z0, config);
        let certified = ViabilityProver::certify_chunk(&mut ch, config);
        if !certified || !ch.witness.as_ref().is_some_and(|w| w.avoid_coins_feasible) {
            dual_ok = false;
        }

        let step_mat = lane_passability_in_chunk(&ch);
        reach = bool_mat_mul(&reach, &step_mat);

        if let Some(prev) = chunks.last() {
            edges.push(verify_chunk_handoff(prev, &ch, config));
        }
        chunks.push(ch);
    }

    let any_exit = reach.iter().flatten().any(|&v| v)
        && edges.iter().all(|e| e.handoff_connected)
        && chunks.iter().all(|c| c.witness.is_some());

    StitchedMotifChain {
        seed,
        stratum,
        chunks,
        handoff_edges: edges,
        reachable_lane_matrix: reach,
        any_entry_reaches_exit: any_exit,
        dual_feasible_chain: dual_ok,
    }
}

/// Standard 4-chunk composite endurance motif stress schedule.
pub fn standard_adversarial_motif_sequence() -> Vec<PatternKind> {
    vec![
        PatternKind::OpenSlalom,
        PatternKind::SimultaneousHeadroomFloor,
        PatternKind::RampEndingHazard,
        PatternKind::DifferentialSpeedPinch,
    ]
}
