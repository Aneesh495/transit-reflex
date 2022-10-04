pub mod binary_codec;
pub mod delta_stream;
pub mod diff_visualizer;
pub mod event_timeline;
pub mod forensic_audit;
pub mod frame_index;
pub mod replay_filters;
pub mod segmented;
pub mod soak_ledger;
pub mod stream_compactor;

pub use binary_codec::{decode_binary_replay, encode_binary_replay, BinaryReplayHeader};
pub use delta_stream::{crc32_ieee, DeltaSnapshotStream, QuantizedDeltaFrame};
pub use diff_visualizer::{analyze_paired_replay_divergence, ReplayDivergenceReport};
pub use event_timeline::{build_replay_timeline, ReplayEventTimeline, TimelineEventRecord};
pub use forensic_audit::{
    audit_replay_forensics, AttributionClass, ClearanceQuantiles, ForensicIncidentWindow,
    ReplayForensicSummary,
};
pub use frame_index::{diff_replay_bundles, KeyframeAnchor, ReplayDiffReport, ReplaySeekIndex};
pub use replay_filters::{
    compute_action_markov_summary, query_replay_window, ActionMarkovSummary,
    ReplayWindowQueryReport,
};
pub use segmented::{
    rle_decode_actions, rle_encode_actions, SessionLifecycleCounters, SoakSegmentRecord,
};
pub use soak_ledger::{audit_soak_continuity, SoakContinuityReport};
pub use stream_compactor::{
    build_merkle_replay_archive, compute_merkle_root, verify_merkle_archive_integrity,
    MerkleReplayArchive, ReplayMerkleLeaf,
};

use std::fs;
use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use tr_gen::ChunkGenerator;
use tr_obs::LatencyBuffer;
use tr_planner::PolicyMode;
use tr_world::{
    step_world, Action, CrashInfo, DifficultyStratum, ThemeVariant, TickEvent, WorldConfig,
    WorldState,
};

/// Checkpoint hash reference embedded inside a replay stream.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ReplayCheckpointRef {
    pub tick: u64,
    pub state_hash: String,
    pub distance_m: f64,
}

/// Complete deterministic replay bundle preserving inputs, timing, deaths, coins, and near misses.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ReplayBundle {
    pub format_version: u32,
    pub run_id: String,
    pub source_sha: String,
    pub seed: u64,
    pub stratum: DifficultyStratum,
    pub theme: ThemeVariant,
    pub policy_mode: PolicyMode,
    pub config: WorldConfig,
    pub wall_start_unix_ms: u64,
    pub wall_end_unix_ms: u64,
    pub wall_elapsed_secs: f64,
    pub sim_duration_secs: f64,
    pub speed_ratio: f64,
    pub total_ticks: u64,
    pub resets_count: u64,
    pub pause_count: u64,
    pub resume_count: u64,
    pub disconnect_count: u64,
    pub restart_count: u64,
    pub restore_count: u64,
    pub segmented_run: bool,
    pub segment_index: u64,
    pub deaths_count: u64,
    pub coins_collected: u64,
    pub reachable_coin_opportunities: u64,
    pub collection_opportunity_fraction: f64,
    pub avoidable_coins_on_route: u64,
    pub near_misses: u64,
    /// Per-tick controller actions encoded as `Action::to_u8()`.
    pub actions: Vec<u8>,
    pub checkpoints: Vec<ReplayCheckpointRef>,
    pub death_events: Vec<CrashInfo>,
    /// `(tick, coin_id, value)`
    pub coin_events: Vec<(u64, u64, u32)>,
    /// `(tick, obstacle_id, clearance_m)`
    pub near_miss_events: Vec<(u64, u64, f64)>,
    pub final_state_hash: String,
    pub bundle_sha256: String,
}

impl ReplayBundle {
    /// Computes canonical SHA-256 digest over the deterministic replay payload.
    pub fn compute_payload_sha256(&self) -> String {
        let mut h = Sha256::new();
        h.update(self.format_version.to_le_bytes());
        h.update(self.seed.to_le_bytes());
        h.update(self.total_ticks.to_le_bytes());
        h.update(self.deaths_count.to_le_bytes());
        h.update(self.coins_collected.to_le_bytes());
        h.update(self.near_misses.to_le_bytes());
        h.update(&self.actions);
        h.update(self.final_state_hash.as_bytes());
        h.finalize().iter().map(|b| format!("{:02x}", b)).collect()
    }

    /// Recomputes and stores `bundle_sha256`.
    pub fn seal(&mut self) {
        self.bundle_sha256 = self.compute_payload_sha256();
    }
}

/// Output of independently re-executing a `ReplayBundle` from tick 0.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ReplayExecutionResult {
    pub total_ticks: u64,
    pub deaths_count: u64,
    pub coins_collected: u64,
    pub near_misses: u64,
    pub final_state_hash: String,
    pub death_events: Vec<CrashInfo>,
    pub coin_events: Vec<(u64, u64, u32)>,
    pub near_miss_events: Vec<(u64, u64, f64)>,
    pub checkpoint_mismatches: Vec<u64>,
}

/// Deterministically re-executes `bundle` from tick 0 against `WorldState`, `ChunkGenerator`,
/// and `LatencyBuffer`. Handles single-episode or multi-reset trajectories cleanly.
pub fn replay_bundle(bundle: &ReplayBundle) -> Result<ReplayExecutionResult, String> {
    if bundle.actions.len() as u64 != bundle.total_ticks {
        return Err(format!(
            "action stream length {} != declared total_ticks {}",
            bundle.actions.len(),
            bundle.total_ticks
        ));
    }

    let mut gen = ChunkGenerator::new(bundle.seed, bundle.stratum, bundle.config.clone());
    let mut world = WorldState::new(
        bundle.seed,
        bundle.stratum,
        bundle.theme,
        bundle.config.clone(),
    );
    let mut lat = LatencyBuffer::new(bundle.config.control_latency_ticks);

    let mut deaths = 0u64;
    let mut total_coins = 0u64;
    let mut total_near_misses = 0u64;
    let mut death_events = Vec::new();
    let mut coin_events = Vec::new();
    let mut near_miss_events = Vec::new();
    let mut checkpoint_mismatches = Vec::new();

    let mut episode_idx = 0u64;
    let mut cp_cursor = 0usize;

    for (tick_idx, &raw_act) in bundle.actions.iter().enumerate() {
        let act = Action::from_u8(raw_act)
            .ok_or_else(|| format!("invalid action code {} at tick {}", raw_act, tick_idx))?;
        gen.ensure_horizon(&mut world);
        let applied = lat.push_and_pop(act);
        let out = step_world(&mut world, applied);

        for ev in &out.events {
            match ev {
                TickEvent::CoinCollected {
                    tick,
                    coin_id,
                    value,
                    ..
                } => {
                    total_coins += 1;
                    coin_events.push((*tick, *coin_id, *value));
                }
                TickEvent::NearMiss {
                    tick,
                    obstacle_id,
                    clearance_m,
                } => {
                    total_near_misses += 1;
                    near_miss_events.push((*tick, *obstacle_id, *clearance_m));
                }
                TickEvent::Crash(info) => {
                    deaths += 1;
                    death_events.push(info.clone());
                }
                TickEvent::ForkTransitionBlocked { .. } => {}
            }
        }

        let global_tick = (tick_idx as u64) + 1;
        while cp_cursor < bundle.checkpoints.len() && bundle.checkpoints[cp_cursor].tick == global_tick {
            if bundle.checkpoints[cp_cursor].state_hash != out.state_hash {
                checkpoint_mismatches.push(global_tick);
            }
            cp_cursor += 1;
        }

        world.prune_behind();

        if !out.alive && (tick_idx + 1) < bundle.actions.len() {
            episode_idx += 1;
            let next_seed = tr_math::derive_seed(bundle.seed, 0x5253_5431, episode_idx);
            gen = ChunkGenerator::new(next_seed, bundle.stratum, bundle.config.clone());
            world = WorldState::new(
                next_seed,
                bundle.stratum,
                bundle.theme,
                bundle.config.clone(),
            );
            lat = LatencyBuffer::new(bundle.config.control_latency_ticks);
        }
    }

    Ok(ReplayExecutionResult {
        total_ticks: bundle.total_ticks,
        deaths_count: deaths,
        coins_collected: total_coins,
        near_misses: total_near_misses,
        final_state_hash: world.state_hash_hex(),
        death_events,
        coin_events,
        near_miss_events,
        checkpoint_mismatches,
    })
}

/// Bounded rotating storage manager enforcing byte caps for continuous soak logs/checkpoints.
#[derive(Debug, Clone)]
pub struct StorageRotator {
    pub dir: PathBuf,
    pub max_files: usize,
    pub max_total_bytes: u64,
}

impl StorageRotator {
    pub fn new(dir: impl AsRef<Path>, max_files: usize, max_total_bytes: u64) -> Self {
        Self {
            dir: dir.as_ref().to_path_buf(),
            max_files: max_files.max(1),
            max_total_bytes: max_total_bytes.max(1024),
        }
    }

    /// Writes a rotated artifact and prunes oldest files when `max_files` or `max_total_bytes` is exceeded.
    pub fn write_rotated(&self, filename: &str, bytes: &[u8]) -> Result<PathBuf, String> {
        fs::create_dir_all(&self.dir).map_err(|e| e.to_string())?;
        let target = self.dir.join(filename);
        let tmp = self.dir.join(format!("{}.tmp", filename));
        fs::write(&tmp, bytes).map_err(|e| e.to_string())?;
        fs::rename(&tmp, &target).map_err(|e| e.to_string())?;
        self.enforce_limits()?;
        Ok(target)
    }

    /// Enforces `max_files` and `max_total_bytes` by removing oldest non-tmp files by name order.
    pub fn enforce_limits(&self) -> Result<(usize, u64), String> {
        let mut entries: Vec<(String, PathBuf, u64)> = Vec::new();
        for entry in fs::read_dir(&self.dir).map_err(|e| e.to_string())? {
            let entry = entry.map_err(|e| e.to_string())?;
            let path = entry.path();
            if path.is_file() {
                let name = entry.file_name().to_string_lossy().to_string();
                if name.ends_with(".tmp") {
                    continue;
                }
                let size = entry.metadata().map_err(|e| e.to_string())?.len();
                entries.push((name, path, size));
            }
        }
        entries.sort_by(|a, b| a.0.cmp(&b.0));

        let mut total_bytes: u64 = entries.iter().map(|e| e.2).sum();
        let mut count = entries.len();
        let mut idx = 0usize;
        while (count > self.max_files || total_bytes > self.max_total_bytes) && idx < entries.len() {
            let _ = fs::remove_file(&entries[idx].1);
            total_bytes = total_bytes.saturating_sub(entries[idx].2);
            count = count.saturating_sub(1);
            idx += 1;
        }
        Ok((count, total_bytes))
    }
}
