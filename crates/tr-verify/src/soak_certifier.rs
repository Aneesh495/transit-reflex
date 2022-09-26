use serde::{Deserialize, Serialize};
use tr_replay::{
    audit_soak_continuity, build_merkle_replay_archive, verify_merkle_archive_integrity,
    ReplayBundle, SessionLifecycleCounters, SoakSegmentRecord,
};

/// Required wall-clock continuity duration for full per-mode endurance gate (`86,400 s = 24 h`).
pub const FULL_ENDURANCE_GATE_SECS: f64 = 86_400.0;

/// Audit verdict summarizing both finite real-time cadence checks and honest open gate status.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct EnduranceSoakCertificate {
    pub run_id: String,
    pub merkle_root_sha256: String,
    pub merkle_verified: bool,
    pub segments_count: usize,
    pub total_wall_secs: f64,
    pub total_sim_secs: f64,
    pub speed_ratio: f64,
    pub continuous_tick_chain: bool,
    pub continuous_hash_chain: bool,
    pub full_24h_endurance_satisfied: bool,
    pub remaining_endurance_secs: f64,
    pub status_label: String,
}

impl EnduranceSoakCertificate {
    /// Formats a clean human-readable status note never conflating finite runs with 24h runs.
    pub fn to_markdown(&self) -> String {
        format!(
            "- Run `{}`: `{:.2}s` wall (`{:.2}s` sim, `{:.3}x`), Merkle verified=`{}`, Continuous=`{}`, Full 24h (`86,400s`) Satisfied=`{}` (open remaining: `{:.1}s`)",
            self.run_id,
            self.total_wall_secs,
            self.total_sim_secs,
            self.speed_ratio,
            self.merkle_verified,
            self.continuous_tick_chain && self.continuous_hash_chain,
            self.full_24h_endurance_satisfied,
            self.remaining_endurance_secs
        )
    }
}

/// Evaluates Merkle continuity, monotonic lifecycle counters, and real-time cadence ratios
/// while explicitly recording remaining open wall-clock seconds toward the 86,400s gate.
pub fn certify_soak_endurance(
    bundle: &ReplayBundle,
    segments: &[SoakSegmentRecord],
    counters: SessionLifecycleCounters,
) -> EnduranceSoakCertificate {
    let merkle = build_merkle_replay_archive(bundle, 600);
    let merkle_verified = verify_merkle_archive_integrity(&merkle);
    let cont = audit_soak_continuity(segments, counters);

    let total_wall: f64 = segments.iter().map(|s| s.wall_elapsed_secs.max(0.0)).sum();
    let total_sim: f64 = segments.iter().map(|s| s.sim_duration_secs.max(0.0)).sum();
    let effective_wall = if total_wall > 0.0 {
        total_wall
    } else {
        bundle.wall_elapsed_secs.max(0.0)
    };
    let effective_sim = if total_sim > 0.0 {
        total_sim
    } else {
        bundle.sim_duration_secs.max(0.0)
    };

    let ratio = if effective_wall > 1e-6 {
        effective_sim / effective_wall
    } else {
        0.0
    };

    let satisfied_24h = cont.uninterrupted_24h_eligible && effective_wall >= FULL_ENDURANCE_GATE_SECS;
    let remaining = (FULL_ENDURANCE_GATE_SECS - effective_wall).max(0.0);
    let status_label = if satisfied_24h && merkle_verified {
        "verified-24h-endurance".to_string()
    } else if merkle_verified && cont.continuous_tick_chain && cont.continuous_hash_chain {
        "verified-finite-soak-24h-gate-open".to_string()
    } else {
        "continuity-audit-failed".to_string()
    };

    EnduranceSoakCertificate {
        run_id: bundle.run_id.clone(),
        merkle_root_sha256: merkle.merkle_root_sha256,
        merkle_verified,
        segments_count: segments.len(),
        total_wall_secs: effective_wall,
        total_sim_secs: effective_sim,
        speed_ratio: ratio,
        continuous_tick_chain: cont.continuous_tick_chain,
        continuous_hash_chain: cont.continuous_hash_chain,
        full_24h_endurance_satisfied: satisfied_24h,
        remaining_endurance_secs: remaining,
        status_label,
    }
}
