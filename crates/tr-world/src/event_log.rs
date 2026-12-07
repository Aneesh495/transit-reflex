use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};

use crate::world::TickEvent;

/// Chained cryptographic event ledger preserving every death, coin contact, near miss,
/// and fork-block event in deterministic sequence.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct EventLedger {
    pub events: Vec<TickEvent>,
    pub rolling_digest_hex: String,
    pub coin_count: u64,
    pub near_miss_count: u64,
    pub crash_count: u64,
    pub fork_block_count: u64,
}

impl Default for EventLedger {
    fn default() -> Self {
        Self {
            events: Vec::new(),
            rolling_digest_hex: "0".repeat(64),
            coin_count: 0,
            near_miss_count: 0,
            crash_count: 0,
            fork_block_count: 0,
        }
    }
}

impl EventLedger {
    /// Appends an event and chains its serialized payload into `rolling_digest_hex`.
    pub fn record(&mut self, ev: TickEvent) {
        match &ev {
            TickEvent::CoinCollected { .. } => self.coin_count += 1,
            TickEvent::NearMiss { .. } => self.near_miss_count += 1,
            TickEvent::Crash(_) => self.crash_count += 1,
            TickEvent::ForkTransitionBlocked { .. } => self.fork_block_count += 1,
        }
        let bytes = serde_json::to_vec(&ev).unwrap_or_default();
        let mut h = Sha256::new();
        h.update(self.rolling_digest_hex.as_bytes());
        h.update(&bytes);
        self.rolling_digest_hex = h.finalize().iter().map(|b| format!("{:02x}", b)).collect();
        self.events.push(ev);
    }

    /// Appends a batch of events from a single simulation step.
    pub fn record_all(&mut self, batch: &[TickEvent]) {
        for ev in batch {
            self.record(ev.clone());
        }
    }

    /// Exports ledger summary lines in CSV format for offline spreadsheet inspection.
    pub fn to_csv(&self) -> String {
        let mut out = String::from("index,kind,tick,detail\n");
        for (idx, ev) in self.events.iter().enumerate() {
            match ev {
                TickEvent::CoinCollected { tick, coin_id, value, .. } => {
                    out.push_str(&format!("{},coin,{},id={} val={}\n", idx, tick, coin_id, value));
                }
                TickEvent::NearMiss { tick, obstacle_id, clearance_m } => {
                    out.push_str(&format!("{},near_miss,{},obs={} clr={:.4}\n", idx, tick, obstacle_id, clearance_m));
                }
                TickEvent::ForkTransitionBlocked { tick, fork_id, from_lane, attempted_dir } => {
                    out.push_str(&format!("{},fork_block,{},fork={} lane={} dir={}\n", idx, tick, fork_id, from_lane, attempted_dir));
                }
                TickEvent::Crash(c) => {
                    out.push_str(&format!("{},crash,{},reason={:?} toi={:.4}\n", idx, c.tick, c.reason, c.toi));
                }
            }
        }
        out
    }
}
