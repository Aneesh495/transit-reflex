use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};

use crate::ReplayBundle;

/// Merkle commitment node covering a contiguous range of simulation ticks `[start_tick, end_tick)`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ReplayMerkleLeaf {
    pub window_index: usize,
    pub start_tick: u64,
    pub end_tick: u64,
    pub action_rle_bytes: usize,
    pub window_digest: String,
}

/// Hierarchical cryptographic commitment proving contiguous integrity across multi-hour replays.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct MerkleReplayArchive {
    pub run_id: String,
    pub seed: u64,
    pub total_ticks: u64,
    pub window_size_ticks: usize,
    pub leaves: Vec<ReplayMerkleLeaf>,
    pub merkle_root_sha256: String,
    pub compact_ratio: String,
}

fn sha256_pair_hex(left_hex: &str, right_hex: &str) -> String {
    let mut h = Sha256::new();
    h.update(left_hex.as_bytes());
    h.update(b":");
    h.update(right_hex.as_bytes());
    h.finalize().iter().map(|b| format!("{:02x}", b)).collect()
}

fn compress_window_actions(actions: &[u8]) -> Vec<u8> {
    if actions.is_empty() {
        return Vec::new();
    }
    let mut out = Vec::new();
    let mut cur = actions[0];
    let mut run = 1u8;
    for &b in &actions[1..] {
        if b == cur && run < u8::MAX {
            run += 1;
        } else {
            out.push(run);
            out.push(cur);
            cur = b;
            run = 1;
        }
    }
    out.push(run);
    out.push(cur);
    out
}

/// Compacts `bundle` into fixed-size tick windows sealed by a binary SHA-256 Merkle tree.
pub fn build_merkle_replay_archive(
    bundle: &ReplayBundle,
    window_size_ticks: usize,
) -> MerkleReplayArchive {
    let win = window_size_ticks.max(60);
    let mut leaves = Vec::new();
    let mut total_rle_bytes = 0usize;

    for (idx, chunk) in bundle.actions.chunks(win).enumerate() {
        let start_tick = (idx * win) as u64;
        let end_tick = start_tick + (chunk.len() as u64);
        let compressed = compress_window_actions(chunk);
        total_rle_bytes += compressed.len();

        let mut h = Sha256::new();
        h.update(bundle.seed.to_le_bytes());
        h.update(start_tick.to_le_bytes());
        h.update(end_tick.to_le_bytes());
        h.update(chunk);
        let digest: String = h.finalize().iter().map(|b| format!("{:02x}", b)).collect();

        leaves.push(ReplayMerkleLeaf {
            window_index: idx,
            start_tick,
            end_tick,
            action_rle_bytes: compressed.len(),
            window_digest: digest,
        });
    }

    let merkle_root_sha256 = compute_merkle_root(&leaves);
    let raw_bytes = bundle.actions.len().max(1);
    let ratio = (total_rle_bytes as f64) / (raw_bytes as f64);

    MerkleReplayArchive {
        run_id: bundle.run_id.clone(),
        seed: bundle.seed,
        total_ticks: bundle.total_ticks,
        window_size_ticks: win,
        leaves,
        merkle_root_sha256,
        compact_ratio: format!("{:.3}x", ratio),
    }
}

/// Computes binary SHA-256 Merkle root over `leaves` (duplicating odd trailing nodes deterministically).
pub fn compute_merkle_root(leaves: &[ReplayMerkleLeaf]) -> String {
    if leaves.is_empty() {
        let mut h = Sha256::new();
        h.update(b"EMPTY_REPLAY_MERKLE");
        return h.finalize().iter().map(|b| format!("{:02x}", b)).collect();
    }

    let mut layer: Vec<String> = leaves.iter().map(|l| l.window_digest.clone()).collect();
    while layer.len() > 1 {
        let mut next = Vec::with_capacity((layer.len() + 1) / 2);
        let mut i = 0;
        while i < layer.len() {
            let left = &layer[i];
            let right = if i + 1 < layer.len() {
                &layer[i + 1]
            } else {
                left
            };
            next.push(sha256_pair_hex(left, right));
            i += 2;
        }
        layer = next;
    }
    layer[0].clone()
}

/// Verifies that an archive's stored Merkle root matches independent recomputation from its leaf windows.
pub fn verify_merkle_archive_integrity(archive: &MerkleReplayArchive) -> bool {
    if archive.leaves.is_empty() && archive.total_ticks > 0 {
        return false;
    }
    let expected = compute_merkle_root(&archive.leaves);
    if expected != archive.merkle_root_sha256 {
        return false;
    }
    // Check monotonic contiguous tick coverage without gaps or overlaps.
    let mut expected_start = 0u64;
    for (idx, leaf) in archive.leaves.iter().enumerate() {
        if leaf.window_index != idx || leaf.start_tick != expected_start || leaf.end_tick < leaf.start_tick {
            return false;
        }
        expected_start = leaf.end_tick;
    }
    expected_start == archive.total_ticks
}
