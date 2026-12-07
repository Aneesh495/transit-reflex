use serde::{Deserialize, Serialize};
use tr_math::Vec3;

use crate::actions::Posture;
use crate::config::{ThemeVariant, LANE_X};
use crate::world::PlayerState;

/// Procedural theme visual lighting & material descriptor shared by software rasterizer and WebGL2 renderer.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ThemeLightingProfile {
    pub theme: ThemeVariant,
    pub sky_top_rgb: [f32; 3],
    pub sky_horizon_rgb: [f32; 3],
    pub viaduct_rgb: [f32; 3],
    pub rail_glow_rgb: [f32; 3],
    pub sun_dir: Vec3,
    pub fog_density: f32,
}

impl ThemeLightingProfile {
    pub fn for_theme(theme: ThemeVariant) -> Self {
        match theme {
            ThemeVariant::MagRailSector9 => Self {
                theme,
                sky_top_rgb: [0.05, 0.08, 0.16],
                sky_horizon_rgb: [0.14, 0.22, 0.34],
                viaduct_rgb: [0.16, 0.19, 0.24],
                rail_glow_rgb: [0.18, 0.78, 0.96],
                sun_dir: Vec3::new(0.45, 0.82, 0.35).normalized(),
                fog_density: 0.011,
            },
            ThemeVariant::CopperViaduct => Self {
                theme,
                sky_top_rgb: [0.14, 0.08, 0.07],
                sky_horizon_rgb: [0.34, 0.20, 0.14],
                viaduct_rgb: [0.25, 0.20, 0.18],
                rail_glow_rgb: [0.95, 0.56, 0.22],
                sun_dir: Vec3::new(-0.4, 0.75, 0.5).normalized(),
                fog_density: 0.013,
            },
            ThemeVariant::FrostConduit => Self {
                theme,
                sky_top_rgb: [0.58, 0.72, 0.86],
                sky_horizon_rgb: [0.82, 0.90, 0.96],
                viaduct_rgb: [0.52, 0.58, 0.65],
                rail_glow_rgb: [0.12, 0.62, 0.84],
                sun_dir: Vec3::new(0.3, 0.9, -0.3).normalized(),
                fog_density: 0.009,
            },
            ThemeVariant::AmberYard => Self {
                theme,
                sky_top_rgb: [0.16, 0.13, 0.06],
                sky_horizon_rgb: [0.42, 0.32, 0.14],
                viaduct_rgb: [0.30, 0.27, 0.21],
                rail_glow_rgb: [0.98, 0.80, 0.22],
                sun_dir: Vec3::new(0.5, 0.7, 0.5).normalized(),
                fog_density: 0.012,
            },
        }
    }
}

/// Articulated runner animation pose for Kestrel-04 derived deterministically from simulation kinematics.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct RunnerPose {
    pub stride_phase_rad: f64,
    pub torso_pitch_rad: f64,
    pub bank_roll_rad: f64,
    pub crouch_scale_y: f64,
    pub thruster_intensity: f64,
}

impl RunnerPose {
    /// Derives articulated pose angles from `PlayerState`.
    pub fn from_player(p: &PlayerState) -> Self {
        let stride_phase_rad = (p.distance_m * 0.85) % (std::f64::consts::TAU);
        let bank_roll_rad = (-p.vel.x * 0.045).clamp(-0.32, 0.32);
        let (torso_pitch_rad, crouch_scale_y, thruster_intensity) = match p.posture {
            Posture::Standing => (0.12, 1.0, 0.2),
            Posture::Airborne => (-0.18 + (p.vel.y * 0.025).clamp(-0.25, 0.25), 0.94, 0.95),
            Posture::Rolling => (1.15, 0.45, 0.65),
        };
        Self {
            stride_phase_rad,
            torso_pitch_rad,
            bank_roll_rad,
            crouch_scale_y,
            thruster_intensity,
        }
    }
}

/// Structural track sleeper / catenary portal anchor emitted for 3D scene synchronization.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ViaductBay {
    pub bay_index: u64,
    pub z_center: f64,
    pub has_catenary_arch: bool,
    pub rail_x: [f64; 3],
}

/// Generates deterministic viaduct bay anchors spanning `[z_min, z_max]`.
pub fn generate_viaduct_bays(z_min: f64, z_max: f64, spacing_m: f64) -> Vec<ViaductBay> {
    let step = spacing_m.max(2.0);
    let i0 = (z_min / step).floor() as i64;
    let i1 = (z_max / step).ceil() as i64;
    let mut bays = Vec::new();
    for idx in i0.max(0)..=i1.max(0) {
        let b = idx as u64;
        bays.push(ViaductBay {
            bay_index: b,
            z_center: (b as f64) * step,
            has_catenary_arch: b % 4 == 0,
            rail_x: LANE_X,
        });
    }
    bays
}
