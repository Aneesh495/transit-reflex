use std::collections::VecDeque;

use serde::{Deserialize, Serialize};

use crate::checkpoint::WorldCheckpoint;
use crate::world::WorldState;

/// Compact cryptographic anchor entry emitted periodically for segmented resume verification.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CheckpointAnchorEntry {
    pub tick: u64,
    pub distance_m: f64,
    pub coins_collected: u64,
    pub payload_sha256: String,
    pub state_hash: String,
}

/// Bounded ring ledger validating checkpoint determinism, monotonic tick order, and resume parity.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CheckpointAnchorLedger {
    pub capacity: usize,
    pub entries: VecDeque<CheckpointAnchorEntry>,
    pub total_recorded: u64,
    pub monotonicity_violations: usize,
}

impl Default for CheckpointAnchorLedger {
    fn default() -> Self {
        Self::new(64)
    }
}

impl CheckpointAnchorLedger {
    /// Creates an anchor ledger storing at most `capacity` recent verified checkpoints.
    pub fn new(capacity: usize) -> Self {
        let cap = capacity.max(4);
        Self {
            capacity: cap,
            entries: VecDeque::with_capacity(cap),
            total_recorded: 0,
            monotonicity_violations: 0,
        }
    }

    /// Captures and verifies `world` as an atomic `WorldCheckpoint` anchor before storing metadata.
    pub fn record_world(
        &mut self,
        world: &WorldState,
        source_sha: impl Into<String>,
    ) -> Result<WorldCheckpoint, String> {
        let cp = WorldCheckpoint::capture(world, source_sha.into())?;
        cp.verify_integrity()?;

        if let Some(last) = self.entries.back() {
            if cp.next_tick <= last.tick {
                self.monotonicity_violations += 1;
            }
        }
        if self.entries.len() >= self.capacity {
            self.entries.pop_front();
        }
        self.total_recorded += 1;
        self.entries.push_back(CheckpointAnchorEntry {
            tick: cp.next_tick,
            distance_m: world.player.distance_m,
            coins_collected: world.player.coins_collected,
            payload_sha256: cp.bundle_sha256.clone(),
            state_hash: world.state_hash_hex(),
        });
        Ok(cp)
    }

    /// Returns true if all recorded anchors form a strictly increasing tick sequence.
    pub fn is_chain_valid(&self) -> bool {
        self.monotonicity_violations == 0
    }
}
