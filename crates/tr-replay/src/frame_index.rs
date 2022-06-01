use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};

use crate::ReplayBundle;

/// Indexed seek anchor allowing O(log N) lookup into long multi-million-tick replays.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct KeyframeAnchor {
    pub tick: u64,
    pub distance_mm: i64,
    pub state_hash: String,
    pub prefix_action_digest: String,
}

/// Binary-searchable replay index plus chain hash summary.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ReplaySeekIndex {
    pub bundle_run_id: String,
    pub total_ticks: u64,
    pub anchors: Vec<KeyframeAnchor>,
}

impl ReplaySeekIndex {
    /// Constructs a seek table anchored at every checkpoint recorded in `bundle`.
    pub fn build(bundle: &ReplayBundle, stride_ticks: usize) -> Self {
        let mut anchors = Vec::new();
        let stride = stride_ticks.max(1);
        let mut h = Sha256::new();

        for (i, &act) in bundle.actions.iter().enumerate() {
            h.update([act]);
            if i % stride == 0 || i + 1 == bundle.actions.len() {
                let tick = (i as u64) + 1;
                let cp_ref = bundle.checkpoints.iter().find(|c| c.tick == tick);
                let hash = cp_ref
                    .map(|c| c.state_hash.clone())
                    .unwrap_or_else(|| bundle.final_state_hash.clone());
                let dist_mm = cp_ref
                    .map(|c| (c.distance_m * 1000.0).round() as i64)
                    .unwrap_or(0);
                let digest_bytes = h.clone().finalize();
                let prefix_digest: String = digest_bytes
                    .iter()
                    .take(8)
                    .map(|b| format!("{:02x}", b))
                    .collect();
                anchors.push(KeyframeAnchor {
                    tick,
                    distance_mm: dist_mm,
                    state_hash: hash,
                    prefix_action_digest: prefix_digest,
                });
            }
        }

        Self {
            bundle_run_id: bundle.run_id.clone(),
            total_ticks: bundle.total_ticks,
            anchors,
        }
    }

    /// Finds the latest keyframe anchor with `anchor.tick <= target_tick` in O(log N) time.
    pub fn lookup_anchor_before(&self, target_tick: u64) -> Option<&KeyframeAnchor> {
        if self.anchors.is_empty() {
            return None;
        }
        let pos = self.anchors.partition_point(|a| a.tick <= target_tick);
        if pos == 0 {
            None
        } else {
            Some(&self.anchors[pos - 1])
        }
    }
}

/// Deterministic difference summary between two replay bundles (e.g., Collect vs Avoid on same seed).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ReplayDiffReport {
    pub shared_seed: bool,
    pub first_divergent_tick: Option<u64>,
    pub total_action_diffs: usize,
    pub coin_delta: i64,
    pub death_delta: i64,
}

/// Compares two replay action streams tick-by-tick to find first policy divergence and outcome deltas.
pub fn diff_replay_bundles(a: &ReplayBundle, b: &ReplayBundle) -> ReplayDiffReport {
    let min_len = a.actions.len().min(b.actions.len());
    let mut first_div = None;
    let mut diffs = 0usize;
    for idx in 0..min_len {
        if a.actions[idx] != b.actions[idx] {
            if first_div.is_none() {
                first_div = Some((idx as u64) + 1);
            }
            diffs += 1;
        }
    }
    diffs += a.actions.len().abs_diff(b.actions.len());
    if first_div.is_none() && a.actions.len() != b.actions.len() {
        first_div = Some((min_len as u64) + 1);
    }

    ReplayDiffReport {
        shared_seed: a.seed == b.seed,
        first_divergent_tick: first_div,
        total_action_diffs: diffs,
        coin_delta: (a.coins_collected as i64) - (b.coins_collected as i64),
        death_delta: (a.deaths_count as i64) - (b.deaths_count as i64),
    }
}
