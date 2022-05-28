use serde::{Deserialize, Serialize};
use tr_math::Vec3;

use crate::config::{WorldConfig, LANE_WIDTH};

/// Single sampled point along an analytical lane switch, jump, or roll trajectory profile.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct MotionSamplePoint {
    pub tick: u16,
    pub time_secs: f64,
    pub offset_x_m: f64,
    pub height_y_m: f64,
    pub lateral_vel_mps: f64,
    pub vertical_vel_mps: f64,
}

/// Complete kinematic curve summary used by both viability checks and UI documentation.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MotionProfileTable {
    pub jump_curve: Vec<MotionSamplePoint>,
    pub lane_switch_curve: Vec<MotionSamplePoint>,
    pub peak_jump_height_m: f64,
    pub peak_lateral_speed_mps: f64,
    pub jump_flight_ticks: u16,
    pub safe_lane_clear_tick: u16,
}

/// Computes exact per-tick analytical trajectories of jump elevation and cosine lane shifts
/// matching the fixed-step integration inside `step_world`.
pub fn build_motion_profile_table(cfg: &WorldConfig) -> MotionProfileTable {
    let dt = cfg.dt_secs;
    let mut jump_curve = Vec::new();
    let mut y = 0.0_f64;
    let mut vy = cfg.jump_velocity;
    let mut peak_y = 0.0_f64;
    let mut tick = 0u16;

    while tick == 0 || y > 0.0 {
        jump_curve.push(MotionSamplePoint {
            tick,
            time_secs: (tick as f64) * dt,
            offset_x_m: 0.0,
            height_y_m: y,
            lateral_vel_mps: 0.0,
            vertical_vel_mps: vy,
        });
        peak_y = peak_y.max(y);
        let next_y = y + vy * dt + 0.5 * cfg.gravity * dt * dt;
        vy += cfg.gravity * dt;
        tick += 1;
        if next_y <= 0.0 {
            jump_curve.push(MotionSamplePoint {
                tick,
                time_secs: (tick as f64) * dt,
                offset_x_m: 0.0,
                height_y_m: 0.0,
                lateral_vel_mps: 0.0,
                vertical_vel_mps: 0.0,
            });
            break;
        }
        y = next_y;
        if tick > 180 {
            break;
        }
    }
    let jump_flight_ticks = tick;

    let mut lane_switch_curve = Vec::new();
    let mut peak_vx = 0.0_f64;
    let mut prev_x = 0.0_f64;
    let mut clear_tick = cfg.lane_switch_ticks;
    let total = cfg.lane_switch_ticks.max(1) as f64;
    for t in 1..=cfg.lane_switch_ticks {
        let done = (t as f64) / total;
        let smooth = 0.5 - 0.5 * (std::f64::consts::PI * done).cos();
        let x = LANE_WIDTH * smooth;
        let vx = (x - prev_x) / dt;
        peak_vx = peak_vx.max(vx);
        if x >= LANE_WIDTH * 0.5 && clear_tick == cfg.lane_switch_ticks {
            clear_tick = t;
        }
        lane_switch_curve.push(MotionSamplePoint {
            tick: t,
            time_secs: (t as f64) * dt,
            offset_x_m: x,
            height_y_m: 0.0,
            lateral_vel_mps: vx,
            vertical_vel_mps: 0.0,
        });
        prev_x = x;
    }

    MotionProfileTable {
        jump_curve,
        lane_switch_curve,
        peak_jump_height_m: peak_y,
        peak_lateral_speed_mps: peak_vx,
        jump_flight_ticks,
        safe_lane_clear_tick: clear_tick,
    }
}

/// Evaluates whether a vertical hurdle of top elevation `hurdle_max_y` admits a clean landing
/// across forward velocity `v_fwd` given controller latency `control_latency_ticks`.
pub fn minimum_reaction_distance_m(
    v_fwd: f64,
    opp_vz: f64,
    action_lead_ticks: u16,
    cfg: &WorldConfig,
) -> f64 {
    let total_ticks = cfg.control_latency_ticks + action_lead_ticks;
    let lead_secs = (total_ticks as f64) * cfg.dt_secs;
    let rel_speed = (v_fwd - opp_vz).max(1.0);
    rel_speed * lead_secs + cfg.capsule_radius * 2.0
}

/// Estimates specific mechanical kinetic + potential energy per unit runner mass `(J/kg)`.
pub fn runner_specific_energy(pos: Vec3, vel: Vec3, cfg: &WorldConfig) -> f64 {
    0.5 * vel.len_sq() + (-cfg.gravity) * pos.y.max(0.0)
}
