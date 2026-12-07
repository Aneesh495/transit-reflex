use serde::{Deserialize, Serialize};
use tr_planner::PolicyMode;

/// Explicit lifecycle event counters for continuous and segmented real-time runs.
#[derive(Debug, Clone, PartialEq, Eq, Default, Serialize, Deserialize)]
pub struct SessionLifecycleCounters {
    pub pauses: u64,
    pub resumes: u64,
    pub disconnects: u64,
    pub restarts: u64,
    pub restores: u64,
    pub deaths: u64,
    pub revives_attempted: u64,
}

impl SessionLifecycleCounters {
    /// Returns true only if the run was completely uninterrupted with zero deaths, resets, revives, or pauses.
    pub fn is_strictly_uninterrupted(&self) -> bool {
        self.pauses == 0
            && self.resumes == 0
            && self.disconnects == 0
            && self.restarts == 0
            && self.restores == 0
            && self.deaths == 0
            && self.revives_attempted == 0
    }
}

/// Single continuous segment inside a segmented soak or restored showcase run.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SoakSegmentRecord {
    pub segment_index: u64,
    pub policy_mode: PolicyMode,
    pub seed: u64,
    pub start_tick: u64,
    pub end_tick: u64,
    pub wall_elapsed_secs: f64,
    pub sim_duration_secs: f64,
    pub distance_m: f64,
    pub coins_collected: u64,
    pub near_misses: u64,
    pub start_state_hash: String,
    pub end_state_hash: String,
}

/// Compact run-length-encoded action stream for long replay archives.
pub fn rle_encode_actions(actions: &[u8]) -> Vec<u8> {
    let mut out = Vec::new();
    let mut idx = 0usize;
    while idx < actions.len() {
        let val = actions[idx];
        let mut run = 1u8;
        while idx + (run as usize) < actions.len() && actions[idx + (run as usize)] == val && run < 255 {
            run += 1;
        }
        out.push(run);
        out.push(val);
        idx += run as usize;
    }
    out
}

/// Decodes an RLE-encoded action stream back into exact per-tick action codes.
pub fn rle_decode_actions(encoded: &[u8]) -> Result<Vec<u8>, String> {
    if encoded.len() % 2 != 0 {
        return Err("corrupted RLE stream length".into());
    }
    let mut out = Vec::new();
    for pair in encoded.chunks_exact(2) {
        let run = pair[0] as usize;
        let val = pair[1];
        if run == 0 {
            return Err("invalid zero-length RLE run".into());
        }
        out.extend(std::iter::repeat_n(val, run));
    }
    Ok(out)
}
