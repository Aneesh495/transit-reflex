use serde::{Deserialize, Serialize};
use tr_world::WorldConfig;

use crate::session::LiveSession;

/// Structured subsystem health and real-time cadence report emitted on `/api/health/detail`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DetailedHealthSnapshot {
    pub status: String,
    pub source_sha: String,
    pub tick: u64,
    pub paused: bool,
    pub alive: bool,
    pub fps_smoothed: f64,
    pub real_elapsed_secs: f64,
    pub sim_duration_secs: f64,
    pub speed_ratio: f64,
    pub review_buffer_fill: usize,
    pub review_buffer_capacity: usize,
    pub trace_recorder_fill: usize,
    pub trace_recorder_capacity: usize,
    pub latency_ticks_configured: u16,
    pub resets_count: u64,
    pub deaths_count: u64,
    pub restores_count: u64,
    pub cadence_healthy: bool,
}

/// Computes a detailed health and real-time timing diagnostic snapshot for `session`.
pub fn build_detailed_health(session: &LiveSession, config: &WorldConfig) -> DetailedHealthSnapshot {
    let real_secs = session.session_start.elapsed().as_secs_f64();
    let sim_secs = (session.world.clock.tick as f64) * config.dt_secs;
    let speed_ratio = if real_secs > 1e-4 {
        sim_secs / real_secs
    } else {
        1.0
    };
    let review_fill = session.review_buffer.frames().len();
    let trace_fill = session.trace_recorder.steps.len();
    let cadence_healthy = session.fps_smoothed >= 15.0 && session.fps_smoothed.is_finite();

    DetailedHealthSnapshot {
        status: if cadence_healthy { "healthy" } else { "degraded" }.to_string(),
        source_sha: session.source_sha.clone(),
        tick: session.world.clock.tick,
        paused: session.paused,
        alive: session.world.player.alive,
        fps_smoothed: session.fps_smoothed,
        real_elapsed_secs: real_secs,
        sim_duration_secs: sim_secs,
        speed_ratio,
        review_buffer_fill: review_fill,
        review_buffer_capacity: 180,
        trace_recorder_fill: trace_fill,
        trace_recorder_capacity: session.trace_recorder.capacity,
        latency_ticks_configured: config.control_latency_ticks,
        resets_count: session.counters.restarts,
        deaths_count: session.counters.deaths,
        restores_count: session.counters.restores,
        cadence_healthy,
    }
}
