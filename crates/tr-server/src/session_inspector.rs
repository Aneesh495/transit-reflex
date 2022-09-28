use serde::{Deserialize, Serialize};
use tr_world::Posture;

use crate::session::LiveSession;

/// Live windowed telemetry statistics served on `/api/session/stats`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SessionWindowStats {
    pub tick: u64,
    pub total_steps_buffered: usize,
    pub mean_clearance_m: f64,
    pub min_clearance_m: f64,
    pub rolling_share: f64,
    pub airborne_share: f64,
    pub standing_share: f64,
    pub fallback_rate: f64,
    pub coin_opportunity_fraction: f64,
    pub rate_limiter_admission: f64,
}

/// Computes live window statistics over buffered `SessionTraceRecorder` frames and `LiveSession`.
pub fn summarize_live_session_stats(session: &LiveSession) -> SessionWindowStats {
    let steps = &session.trace_recorder.steps;
    let total = steps.len();

    let mut sum_clr = 0.0f64;
    let mut clr_cnt = 0usize;
    let mut min_clr = f64::INFINITY;
    let mut roll_cnt = 0usize;
    let mut air_cnt = 0usize;
    let mut stand_cnt = 0usize;

    for s in steps {
        if s.min_clearance_m.is_finite() && s.min_clearance_m < 900.0 {
            sum_clr += s.min_clearance_m;
            clr_cnt += 1;
            if s.min_clearance_m < min_clr {
                min_clr = s.min_clearance_m;
            }
        }
        match s.posture {
            Posture::Rolling => roll_cnt += 1,
            Posture::Airborne => air_cnt += 1,
            Posture::Standing => stand_cnt += 1,
        }
    }

    let nf = total.max(1) as f64;
    let fallback_rate = if session.last_decision.as_ref().is_some_and(|d| d.used_fallback) {
        1.0
    } else {
        0.0
    };
    let opp_frac = if session.reachable_opportunities > 0 {
        (session.world.player.coins_collected as f64) / (session.reachable_opportunities as f64)
    } else {
        0.0
    };

    SessionWindowStats {
        tick: session.world.clock.tick,
        total_steps_buffered: total,
        mean_clearance_m: if clr_cnt > 0 { sum_clr / (clr_cnt as f64) } else { 0.0 },
        min_clearance_m: if min_clr.is_finite() { min_clr } else { 0.0 },
        rolling_share: (roll_cnt as f64) / nf,
        airborne_share: (air_cnt as f64) / nf,
        standing_share: (stand_cnt as f64) / nf,
        fallback_rate,
        coin_opportunity_fraction: opp_frac.clamp(0.0, 1.0),
        rate_limiter_admission: session.rate_limiter.admission_rate(),
    }
}
