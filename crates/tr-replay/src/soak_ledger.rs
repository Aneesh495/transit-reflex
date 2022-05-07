use serde::{Deserialize, Serialize};

use crate::segmented::{SessionLifecycleCounters, SoakSegmentRecord};

/// Continuity verdict across multiple segmented or uninterrupted soak slices.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SoakContinuityReport {
    pub segment_count: usize,
    pub total_ticks: u64,
    pub total_wall_secs: f64,
    pub aggregate_speed_ratio: f64,
    pub continuous_tick_chain: bool,
    pub continuous_hash_chain: bool,
    pub lifecycle: SessionLifecycleCounters,
    pub uninterrupted_24h_eligible: bool,
    pub open_gap_reason: Option<String>,
}

/// Audits a chronologically ordered slice of `SoakSegmentRecord` entries for monotonic ticks,
/// unbroken state-hash linkage, wall-time monotonicity, and strict 24h continuous gate eligibility.
pub fn audit_soak_continuity(
    segments: &[SoakSegmentRecord],
    lifecycle: SessionLifecycleCounters,
) -> SoakContinuityReport {
    if segments.is_empty() {
        return SoakContinuityReport {
            segment_count: 0,
            total_ticks: 0,
            total_wall_secs: 0.0,
            aggregate_speed_ratio: 0.0,
            continuous_tick_chain: false,
            continuous_hash_chain: false,
            lifecycle,
            uninterrupted_24h_eligible: false,
            open_gap_reason: Some("no soak segments recorded".into()),
        };
    }

    let mut total_ticks = 0u64;
    let mut total_wall = 0.0_f64;
    let mut continuous_ticks = true;
    let mut continuous_hashes = true;

    for (i, seg) in segments.iter().enumerate() {
        if seg.end_tick < seg.start_tick
            || seg.wall_elapsed_secs <= 0.0
            || !seg.wall_elapsed_secs.is_finite()
        {
            continuous_ticks = false;
        }
        let seg_ticks = seg.end_tick.saturating_sub(seg.start_tick);
        total_ticks += seg_ticks;
        total_wall += seg.wall_elapsed_secs;
        if i > 0 {
            let prev = &segments[i - 1];
            if seg.start_tick != prev.end_tick {
                continuous_ticks = false;
            }
            if seg.start_state_hash != prev.end_state_hash {
                continuous_hashes = false;
            }
        }
    }

    let sim_secs = (total_ticks as f64) / 60.0;
    let speed_ratio = if total_wall > 0.0 {
        sim_secs / total_wall
    } else {
        0.0
    };

    let unbroken_86400 = segments.len() == 1
        && lifecycle.is_strictly_uninterrupted()
        && total_wall >= 86_400.0
        && continuous_ticks
        && continuous_hashes;

    let open_gap = if unbroken_86400 {
        None
    } else if !lifecycle.is_strictly_uninterrupted() {
        Some("session lifecycle experienced pause/disconnect/restart/restore interruptions".into())
    } else if total_wall < 86_400.0 {
        Some(format!(
            "finite {:.1}s soak executed; full continuous 86400s wall-clock run remains open gate",
            total_wall
        ))
    } else if segments.len() > 1 {
        Some("multi-segment run marked segmented rather than uninterrupted single-session".into())
    } else {
        Some("hash or tick discontinuity observed".into())
    };

    SoakContinuityReport {
        segment_count: segments.len(),
        total_ticks,
        total_wall_secs: total_wall,
        aggregate_speed_ratio: speed_ratio,
        continuous_tick_chain: continuous_ticks,
        continuous_hash_chain: continuous_hashes,
        lifecycle,
        uninterrupted_24h_eligible: unbroken_86400,
        open_gap_reason: open_gap,
    }
}
