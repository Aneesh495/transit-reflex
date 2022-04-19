use serde::{Deserialize, Serialize};
use tr_world::{Lane, WorldConfig};

use crate::patterns::TrackChunk;
use crate::viability::ViabilityProver;

/// Directed transition edge between adjacent chunks `k -> k + 1` specifying which entry/exit
/// lanes preserve a valid witness under declared latency and speed bounds.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ChunkHandoffEdge {
    pub from_chunk: u64,
    pub to_chunk: u64,
    pub viable_entry_lanes: Vec<Lane>,
    pub dual_feasible_entry_lanes: Vec<Lane>,
    pub min_boundary_clearance_m: f64,
    pub handoff_connected: bool,
}

/// Validates multi-chunk stitchability by proving that at least one viable entry lane
/// in chunk `k + 1` matches an achievable exit lane of chunk `k`.
pub fn verify_chunk_handoff(
    prev: &TrackChunk,
    next: &TrackChunk,
    config: &WorldConfig,
) -> ChunkHandoffEdge {
    let mut viable_entries = Vec::new();
    let mut dual_entries = Vec::new();
    let mut min_clr = f64::INFINITY;

    for &lane in &Lane::ALL {
        if let Some((_, clr, _)) = ViabilityProver::prove_chunk(next, lane, config, false) {
            viable_entries.push(lane);
            min_clr = min_clr.min(clr);
            if ViabilityProver::prove_chunk(next, lane, config, true).is_some() {
                dual_entries.push(lane);
            }
        }
    }

    let prev_exit = prev.witness.as_ref().map(|w| w.exit_lane);
    let connected = match prev_exit {
        Some(el) => viable_entries.contains(&el),
        None => !viable_entries.is_empty(),
    };

    ChunkHandoffEdge {
        from_chunk: prev.chunk_index,
        to_chunk: next.chunk_index,
        viable_entry_lanes: viable_entries,
        dual_feasible_entry_lanes: dual_entries,
        min_boundary_clearance_m: if min_clr.is_finite() { min_clr } else { 0.0 },
        handoff_connected: connected,
    }
}

/// Audits a multi-chunk sequence for end-to-end handoff graph connectivity.
pub fn audit_handoff_chain(chunks: &[TrackChunk], config: &WorldConfig) -> Vec<ChunkHandoffEdge> {
    if chunks.len() < 2 {
        return Vec::new();
    }
    chunks
        .windows(2)
        .map(|w| verify_chunk_handoff(&w[0], &w[1], config))
        .collect()
}
