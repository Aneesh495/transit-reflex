use serde::{Deserialize, Serialize};
use tr_world::WorldConfig;

/// Operating margin curve quantifying maximum controllable corridor speed for fixed lead distances.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SpeedSafetyEnvelopePoint {
    pub forward_speed_mps: f64,
    pub latency_travel_m: f64,
    pub switch_travel_m: f64,
    pub required_sight_distance_m: f64,
    pub sight_margin_m: f64,
    pub horizon_feasible: bool,
}

/// Complete velocity feasibility curve spanning `[v_fwd_min, v_fwd_max]` and beyond.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SpeedEnvelopeAudit {
    pub declared_v_min: f64,
    pub declared_v_max: f64,
    pub control_latency_ticks: u16,
    pub observation_horizon_m: f64,
    pub theoretical_max_safe_speed_mps: f64,
    pub all_declared_speeds_feasible: bool,
    pub curve: Vec<SpeedSafetyEnvelopePoint>,
}

/// Evaluates analytical stopping/evasion distance vs observation horizon across corridor speeds.
pub fn analyze_speed_safety_envelope(
    steps: usize,
    opposing_tram_speed_mps: f64,
    config: &WorldConfig,
) -> SpeedEnvelopeAudit {
    let n = steps.max(4);
    let dt = config.dt_secs;
    let latency_secs = (config.control_latency_ticks as f64) * dt;
    let switch_secs = (config.lane_switch_ticks as f64) * dt;
    let total_react_secs = latency_secs + switch_secs;
    let opp_v = opposing_tram_speed_mps.abs();

    let mut curve = Vec::with_capacity(n);
    let mut all_declared_ok = true;

    for i in 0..n {
        let frac = (i as f64) / ((n - 1) as f64);
        let v = config.v_fwd_min + frac * (config.v_fwd_max - config.v_fwd_min);
        let closing = v + opp_v;
        let lat_dist = closing * latency_secs;
        let sw_dist = closing * switch_secs;
        let req_sight = lat_dist + sw_dist + config.capsule_radius * 2.0;
        let margin = config.observation_horizon_m - req_sight;
        let ok = margin >= 0.0;
        if !ok {
            all_declared_ok = false;
        }
        curve.push(SpeedSafetyEnvelopePoint {
            forward_speed_mps: v,
            latency_travel_m: lat_dist,
            switch_travel_m: sw_dist,
            required_sight_distance_m: req_sight,
            sight_margin_m: margin,
            horizon_feasible: ok,
        });
    }

    let max_closing = (config.observation_horizon_m - config.capsule_radius * 2.0).max(0.0)
        / total_react_secs.max(1e-4);
    let theoretical_max = (max_closing - opp_v).max(0.0);

    SpeedEnvelopeAudit {
        declared_v_min: config.v_fwd_min,
        declared_v_max: config.v_fwd_max,
        control_latency_ticks: config.control_latency_ticks,
        observation_horizon_m: config.observation_horizon_m,
        theoretical_max_safe_speed_mps: theoretical_max,
        all_declared_speeds_feasible: all_declared_ok,
        curve,
    }
}
