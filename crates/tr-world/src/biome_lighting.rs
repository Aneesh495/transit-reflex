use serde::{Deserialize, Serialize};
use tr_math::Vec3;

use crate::config::{ThemeVariant, WorldConfig};
use crate::scenery::ThemeLightingProfile;

/// Dynamic camera spring-damper response coupled to forward speed and lateral rail banking.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CameraRigState {
    pub fov_deg: f64,
    pub lag_z_m: f64,
    pub elevation_y_m: f64,
    pub bank_tilt_rad: f64,
    pub shake_amplitude: f64,
}

impl Default for CameraRigState {
    fn default() -> Self {
        Self {
            fov_deg: 62.0,
            lag_z_m: 6.2,
            elevation_y_m: 3.6,
            bank_tilt_rad: 0.0,
            shake_amplitude: 0.0,
        }
    }
}

impl CameraRigState {
    /// Updates camera rig kinematics from instantaneous velocity, lateral rate, and near-miss impulses.
    pub fn step(
        &mut self,
        vel: Vec3,
        near_miss_impulse: bool,
        cfg: &WorldConfig,
        dt: f64,
    ) {
        let speed_norm = ((vel.z - cfg.v_fwd_min) / (cfg.v_fwd_max - cfg.v_fwd_min).max(1.0))
            .clamp(0.0, 1.0);
        let target_fov = 62.0 + speed_norm * 10.5;
        let target_lag = 6.2 - speed_norm * 0.65;
        let target_bank = (-vel.x * 0.022).clamp(-0.18, 0.18);

        let alpha = (dt * 8.5).clamp(0.0, 1.0);
        self.fov_deg += (target_fov - self.fov_deg) * alpha;
        self.lag_z_m += (target_lag - self.lag_z_m) * alpha;
        self.bank_tilt_rad += (target_bank - self.bank_tilt_rad) * (dt * 12.0).clamp(0.0, 1.0);

        if near_miss_impulse {
            self.shake_amplitude = 0.14;
        } else {
            self.shake_amplitude = (self.shake_amplitude - dt * 0.55).max(0.0);
        }
    }
}

/// Atmospheric LUT entry combining distance fog attenuation and rail bounce albedo.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct AtmosphereBand {
    pub z_distance_m: f64,
    pub fog_factor: f64,
    pub horizon_blend: [f32; 3],
    pub ambient_lift: f64,
}

/// Precomputes an atmospheric distance table for shader or offline ray diagnostics.
pub fn compute_atmosphere_lut(
    theme: ThemeVariant,
    max_dist_m: f64,
    samples: usize,
) -> Vec<AtmosphereBand> {
    let profile = ThemeLightingProfile::for_theme(theme);
    let n = samples.max(4);
    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        let frac = (i as f64) / ((n - 1) as f64);
        let z = frac * max_dist_m;
        let fog = 1.0 - (-(profile.fog_density as f64) * z * 0.085).exp();
        let fog_f = fog as f32;
        let horizon_blend = [
            profile.sky_horizon_rgb[0] * fog_f + profile.sky_top_rgb[0] * (1.0 - fog_f),
            profile.sky_horizon_rgb[1] * fog_f + profile.sky_top_rgb[1] * (1.0 - fog_f),
            profile.sky_horizon_rgb[2] * fog_f + profile.sky_top_rgb[2] * (1.0 - fog_f),
        ];
        out.push(AtmosphereBand {
            z_distance_m: z,
            fog_factor: fog.clamp(0.0, 1.0),
            horizon_blend,
            ambient_lift: 0.18 + 0.14 * (1.0 - frac),
        });
    }
    out
}

/// Generates structural catenary overhead bridge spans across `[z_start, z_end]`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CatenaryGantrySpan {
    pub span_index: u64,
    pub z_center_m: f64,
    pub bridge_height_m: f64,
    pub signal_beacon_rgb: [f32; 3],
}

pub fn generate_catenary_spans(
    z_start: f64,
    z_end: f64,
    spacing_m: f64,
    theme: ThemeVariant,
) -> Vec<CatenaryGantrySpan> {
    let step = spacing_m.max(8.0);
    let profile = ThemeLightingProfile::for_theme(theme);
    let first = (z_start / step).floor() as i64;
    let last = (z_end / step).ceil() as i64;
    let mut out = Vec::new();
    for k in first..=last {
        if k < 0 {
            continue;
        }
        out.push(CatenaryGantrySpan {
            span_index: k as u64,
            z_center_m: (k as f64) * step,
            bridge_height_m: 4.5 + ((k % 3) as f64) * 0.25,
            signal_beacon_rgb: profile.rail_glow_rgb,
        });
    }
    out
}
