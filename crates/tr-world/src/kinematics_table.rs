use serde::{Deserialize, Serialize};
use tr_math::Vec3;

use crate::config::{WorldConfig, LANE_X};
use crate::entities::Lane;

/// Analytical closed-form kinematic predictions for jump arcs, lane transitions, and ramp timing.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct KinematicEnvelope {
    pub jump_apex_height_m: f64,
    pub jump_time_to_apex_secs: f64,
    pub jump_total_airtime_secs: f64,
    pub jump_horizontal_span_min_m: f64,
    pub jump_horizontal_span_max_m: f64,
    pub lane_switch_duration_secs: f64,
    pub lane_switch_max_lateral_speed_mps: f64,
    pub latency_blind_distance_max_m: f64,
}

impl KinematicEnvelope {
    /// Derives exact closed-form kinematic bounds directly from `WorldConfig`.
    pub fn from_config(cfg: &WorldConfig) -> Self {
        let g = -cfg.gravity;
        let t_apex = cfg.jump_velocity / g;
        let apex = (cfg.jump_velocity * cfg.jump_velocity) / (2.0 * g);
        let airtime = 2.0 * t_apex;
        let switch_secs = (cfg.lane_switch_ticks as f64) * cfg.dt_secs;
        let max_lat_v = (std::f64::consts::FRAC_PI_2 * (LANE_X[2] - LANE_X[1])) / switch_secs;
        let lat_delay_secs = (cfg.control_latency_ticks as f64) * cfg.dt_secs;
        Self {
            jump_apex_height_m: apex,
            jump_time_to_apex_secs: t_apex,
            jump_total_airtime_secs: airtime,
            jump_horizontal_span_min_m: cfg.v_fwd_min * airtime,
            jump_horizontal_span_max_m: cfg.v_fwd_max * airtime,
            lane_switch_duration_secs: switch_secs,
            lane_switch_max_lateral_speed_mps: max_lat_v,
            latency_blind_distance_max_m: cfg.v_fwd_max * lat_delay_secs,
        }
    }

    /// Computes exact vertical height above take-off at elapsed airborne time `t >= 0`
    /// under ballistic gravity (before fast-fall roll).
    pub fn ballistic_y(&self, t_secs: f64, cfg: &WorldConfig) -> f64 {
        (cfg.jump_velocity * t_secs + 0.5 * cfg.gravity * t_secs * t_secs).max(0.0)
    }

    /// Evaluates lateral cosine-eased position at tick `step in [0, lane_switch_ticks]`.
    pub fn lateral_switch_x(from: Lane, to: Lane, step: u16, cfg: &WorldConfig) -> f64 {
        let frac = ((step as f64) / (cfg.lane_switch_ticks.max(1) as f64)).clamp(0.0, 1.0);
        let s = 0.5 - 0.5 * (std::f64::consts::PI * frac).cos();
        let x0 = from.x_center();
        let x1 = to.x_center();
        x0 + (x1 - x0) * s
    }

    /// Computes earliest tick offset when an oncoming vehicle moving at `v_obs` (`<= 0`)
    /// at `obs_z` intersects a runner moving at `v_player` at `player_z`.
    pub fn time_to_intercept_secs(
        player_z: f64,
        v_player: f64,
        obs_z: f64,
        v_obs: f64,
    ) -> Option<f64> {
        let rel_v = v_player - v_obs;
        if rel_v <= 1e-6 || obs_z < player_z {
            return None;
        }
        Some((obs_z - player_z) / rel_v)
    }

    /// Samples a ballistic jump trajectory in 3D space starting at `origin` with `v_fwd`.
    pub fn sample_jump_arc(origin: Vec3, v_fwd: f64, cfg: &WorldConfig, samples: usize) -> Vec<Vec3> {
        let count = samples.max(3);
        let airtime = 2.0 * cfg.jump_velocity / (-cfg.gravity);
        (0..count)
            .map(|i| {
                let t = airtime * ((i as f64) / ((count - 1) as f64));
                let y = origin.y + (cfg.jump_velocity * t + 0.5 * cfg.gravity * t * t).max(0.0);
                Vec3::new(origin.x, y, origin.z + v_fwd * t)
            })
            .collect()
    }
}
