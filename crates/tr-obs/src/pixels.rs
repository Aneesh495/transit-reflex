use serde::{Deserialize, Serialize};
use tr_math::{Aabb3, Mat4, Vec3};
use tr_world::{Lane, ObstacleKind, ThemeVariant, WorldState, LANE_X};

/// Width and height of synthetic camera observation frames.
pub const PIXEL_W: usize = 84;
pub const PIXEL_H: usize = 64;

/// Skin-specific RGBA color palette for rendering synthetic camera frames.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SkinPalette {
    pub sky: [u8; 3],
    pub rail_bed: [u8; 3],
    pub hurdle: [u8; 3],
    pub gantry: [u8; 3],
    pub pillar: [u8; 3],
    pub tram: [u8; 3],
    pub coin: [u8; 3],
}

impl SkinPalette {
    /// Returns distinct visual themes used to test skin-independent pixel detection.
    pub fn for_theme(theme: ThemeVariant) -> Self {
        match theme {
            ThemeVariant::MagRailSector9 => Self {
                sky: [14, 22, 38],
                rail_bed: [42, 48, 58],
                hurdle: [230, 88, 42],
                gantry: [242, 198, 55],
                pillar: [92, 110, 134],
                tram: [44, 156, 219],
                coin: [255, 220, 72],
            },
            ThemeVariant::CopperViaduct => Self {
                sky: [34, 20, 18],
                rail_bed: [64, 52, 46],
                hurdle: [198, 120, 56],
                gantry: [110, 210, 188],
                pillar: [120, 88, 72],
                tram: [204, 72, 92],
                coin: [124, 248, 192],
            },
            ThemeVariant::FrostConduit => Self {
                sky: [196, 218, 236],
                rail_bed: [134, 148, 166],
                hurdle: [46, 84, 148],
                gantry: [176, 62, 132],
                pillar: [76, 94, 114],
                tram: [28, 128, 108],
                coin: [255, 164, 48],
            },
            ThemeVariant::AmberYard => Self {
                sky: [42, 34, 14],
                rail_bed: [78, 72, 54],
                hurdle: [224, 62, 48],
                gantry: [72, 188, 240],
                pillar: [108, 102, 88],
                tram: [232, 152, 34],
                coin: [184, 255, 92],
            },
        }
    }
}

/// Software-rasterized camera observation with RGB color and linear depth channels.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PixelFrame {
    pub tick: u64,
    pub width: usize,
    pub height: usize,
    pub theme: ThemeVariant,
    /// RGB bytes `(width * height * 3)`.
    pub rgb: Vec<u8>,
    /// Linear camera-space Z depth in meters (`width * height`), `f32::INFINITY` for sky.
    pub depth_m: Vec<f32>,
}

/// Decoded visual detection from `PixelFrame` with confidence and fallback flag.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PixelDetection {
    pub lane: Lane,
    pub estimated_kind: ObstacleKind,
    pub estimated_distance_m: f64,
    pub estimated_rel_speed: f64,
    pub class_confidence: f64,
    pub occlusion_confidence: f64,
}

/// Complete output of the pixel-observation decoder.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PixelObsSummary {
    pub tick: u64,
    pub detections: Vec<PixelDetection>,
    pub min_confidence: f64,
    pub fallback_triggered: bool,
    pub fallback_reason: Option<String>,
}

/// Renders a synthetic frustum view of the corridor using only camera projection and depth buffering.
pub fn render_pixel_frame(world: &WorldState) -> PixelFrame {
    let pal = SkinPalette::for_theme(world.theme);
    let mut rgb = vec![0u8; PIXEL_W * PIXEL_H * 3];
    let mut depth_m = vec![f32::INFINITY; PIXEL_W * PIXEL_H];

    // Fill sky gradient and rail bed using exact perspective projection of ground plane `y = 0`.
    let eye = Vec3::new(
        world.player.pos.x * 0.75,
        world.player.pos.y + 2.35,
        world.player.pos.z - 2.2,
    );
    let target = Vec3::new(
        world.player.pos.x * 0.5,
        world.player.pos.y + 1.2,
        world.player.pos.z + 18.0,
    );
    let view = Mat4::look_at(eye, target, Vec3::UNIT_Y);
    let proj = Mat4::perspective(62.0_f64.to_radians(), (PIXEL_W as f64) / (PIXEL_H as f64), 0.5, 80.0);
    let vp = proj.mul_mat4(view);

    // Horizon row where `y = 0` at `z = +inf` projects.
    let forward = (target - eye).normalized();
    let half_fov_y = (62.0_f64 * 0.5).to_radians().tan();
    let up_vec = Vec3::UNIT_Y.cross(forward).cross(forward).normalized() * -1.0;
    let cam_pitch_sin = forward.y;

    for y in 0..PIXEL_H {
        let ndc_y = 1.0 - 2.0 * ((y as f64 + 0.5) / (PIXEL_H as f64));
        let ray_y = cam_pitch_sin + ndc_y * half_fov_y * (1.0 - cam_pitch_sin * cam_pitch_sin).sqrt();
        let is_ground = ray_y < -0.02;
        let _ = up_vec;
        for x in 0..PIXEL_W {
            let idx = y * PIXEL_W + x;
            let c = if is_ground { pal.rail_bed } else { pal.sky };
            rgb[idx * 3] = c[0];
            rgb[idx * 3 + 1] = c[1];
            rgb[idx * 3 + 2] = c[2];
            if is_ground {
                let ground_d = ((-eye.y) / ray_y).clamp(0.5, 80.0) as f32;
                depth_m[idx] = ground_d;
            }
        }
    }

    // Rasterize active obstacles in frustum using projected AABB screen rectangles + Z-buffer.
    for obs in &world.obstacles {
        if !obs.active {
            continue;
        }
        let dz = obs.bounds.min.z - world.player.pos.z;
        if dz < -1.0 || dz > world.config.observation_horizon_m {
            continue;
        }
        let color = match obs.kind {
            ObstacleKind::LowHurdle => pal.hurdle,
            ObstacleKind::HighGantry => pal.gantry,
            ObstacleKind::FullPillar | ObstacleKind::ForkDivider => pal.pillar,
            ObstacleKind::ExpressTram | ObstacleKind::FreightCar | ObstacleKind::SweepDrone => pal.tram,
        };
        rasterize_aabb(&vp, obs.bounds, eye.z, color, &mut rgb, &mut depth_m);
    }

    // Rasterize FluxCoins as compact glowing markers.
    for coin in &world.coins {
        if coin.collected {
            continue;
        }
        let dz = coin.pos.z - world.player.pos.z;
        if dz < -0.5 || dz > world.config.observation_horizon_m {
            continue;
        }
        let b = Aabb3::from_center_half_extents(
            coin.pos,
            Vec3::new(coin.radius, coin.radius, coin.radius),
        );
        rasterize_aabb(&vp, b, eye.z, pal.coin, &mut rgb, &mut depth_m);
    }

    PixelFrame {
        tick: world.clock.tick,
        width: PIXEL_W,
        height: PIXEL_H,
        theme: world.theme,
        rgb,
        depth_m,
    }
}

fn rasterize_aabb(
    vp: &Mat4,
    b: Aabb3,
    eye_z: f64,
    color: [u8; 3],
    rgb: &mut [u8],
    depth_m: &mut [f32],
) {
    let corners = [
        Vec3::new(b.min.x, b.min.y, b.min.z),
        Vec3::new(b.max.x, b.min.y, b.min.z),
        Vec3::new(b.min.x, b.max.y, b.min.z),
        Vec3::new(b.max.x, b.max.y, b.min.z),
        Vec3::new(b.min.x, b.min.y, b.max.z),
        Vec3::new(b.max.x, b.min.y, b.max.z),
        Vec3::new(b.min.x, b.max.y, b.max.z),
        Vec3::new(b.max.x, b.max.y, b.max.z),
    ];

    let mut min_sx = f64::INFINITY;
    let mut max_sx = f64::NEG_INFINITY;
    let mut min_sy = f64::INFINITY;
    let mut max_sy = f64::NEG_INFINITY;
    let mut any_proj = false;

    for &c in &corners {
        if let Some((ndc, _)) = vp.project_point(c) {
            any_proj = true;
            let sx = (ndc.x * 0.5 + 0.5) * (PIXEL_W as f64);
            let sy = (0.5 - ndc.y * 0.5) * (PIXEL_H as f64);
            min_sx = min_sx.min(sx);
            max_sx = max_sx.max(sx);
            min_sy = min_sy.min(sy);
            max_sy = max_sy.max(sy);
        }
    }
    if !any_proj {
        return;
    }

    let x0 = (min_sx.floor() as isize).clamp(0, PIXEL_W as isize - 1) as usize;
    let x1 = (max_sx.ceil() as isize).clamp(0, PIXEL_W as isize - 1) as usize;
    let y0 = (min_sy.floor() as isize).clamp(0, PIXEL_H as isize - 1) as usize;
    let y1 = (max_sy.ceil() as isize).clamp(0, PIXEL_H as isize - 1) as usize;
    let z_front = (b.min.z - eye_z).max(0.5) as f32;

    for y in y0..=y1 {
        for x in x0..=x1 {
            let idx = y * PIXEL_W + x;
            if z_front < depth_m[idx] {
                depth_m[idx] = z_front;
                // Subtle depth shading preserved across all themes.
                let shade = (1.0 - (z_front / 90.0).clamp(0.0, 0.55)) as f32;
                rgb[idx * 3] = ((color[0] as f32) * shade) as u8;
                rgb[idx * 3 + 1] = ((color[1] as f32) * shade) as u8;
                rgb[idx * 3 + 2] = ((color[2] as f32) * shade) as u8;
            }
        }
    }
}

/// Skin-independent vision decoder operating purely on depth + spatial occupancy bands
/// of `PixelFrame` (and previous frame for temporal velocity estimation).
pub struct PixelVisionDecoder {
    pub confidence_threshold: f64,
    prev_lane_depths: [Option<f64>; 3],
}

impl Default for PixelVisionDecoder {
    fn default() -> Self {
        Self {
            confidence_threshold: 0.62,
            prev_lane_depths: [None; 3],
        }
    }
}

impl PixelVisionDecoder {
    /// Decodes lane-wise obstacle geometry, class confidence, and occlusion confidence
    /// strictly from `PixelFrame` depth & camera intrinsics (skin-independent).
    pub fn decode(&mut self, frame: &PixelFrame, dt_secs: f64) -> PixelObsSummary {
        let mut detections = Vec::new();
        let mut min_conf = 1.0_f64;

        let half_fov_y = (62.0_f64 * 0.5).to_radians().tan();
        let aspect = (PIXEL_W as f64) / (PIXEL_H as f64);
        let cam_pitch_sin = Vec3::new(0.0, -1.15, 20.2).normalized().y;
        let cos_pitch = (1.0 - cam_pitch_sin * cam_pitch_sin).sqrt();

        let mut lane_closest_depth = [f64::INFINITY; 3];
        let mut lane_upper_px = [0usize; 3];
        let mut lane_lower_px = [0usize; 3];
        let mut lane_total_px = [0usize; 3];

        // Inspect depth discontinuities relative to expected ground-plane depth across the frame.
        for y in 6..60 {
            let ndc_y = 1.0 - 2.0 * ((y as f64 + 0.5) / (PIXEL_H as f64));
            let ray_y = cam_pitch_sin + ndc_y * half_fov_y * cos_pitch;
            let expected_floor_depth = if ray_y < -0.02 {
                ((-2.35) / ray_y).clamp(0.5, 80.0) as f32
            } else {
                80.0
            };

            for x in 0..PIXEL_W {
                let d = frame.depth_m[y * PIXEL_W + x];
                if d.is_finite() && d + 0.8 < expected_floor_depth && d < 60.0 {
                    let ndc_x = 2.0 * ((x as f64 + 0.5) / (PIXEL_W as f64)) - 1.0;
                    let d64 = d as f64;
                    let approx_world_x = ndc_x * d64 * half_fov_y * aspect;
                    let lane_idx = if (-3.8..=-1.35).contains(&approx_world_x) {
                        0usize
                    } else if (-1.15..=1.15).contains(&approx_world_x) {
                        1usize
                    } else if (1.35..=3.8).contains(&approx_world_x) {
                        2usize
                    } else {
                        continue;
                    };

                    lane_total_px[lane_idx] += 1;
                    if d64 < lane_closest_depth[lane_idx] {
                        lane_closest_depth[lane_idx] = d64;
                    }
                    if ndc_y > -0.06 {
                        lane_upper_px[lane_idx] += 1;
                    } else {
                        lane_lower_px[lane_idx] += 1;
                    }
                }
            }
        }

        for lane_idx in 0..3 {
            let total_fg_pixels = lane_total_px[lane_idx];
            let closest_fg_depth = lane_closest_depth[lane_idx];
            let lane = Lane(lane_idx as u8);

            if total_fg_pixels >= 6 && closest_fg_depth < 60.0 {
                let upper_ratio = (lane_upper_px[lane_idx] as f64) / (total_fg_pixels as f64);
                let lower_ratio = (lane_lower_px[lane_idx] as f64) / (total_fg_pixels as f64);

                let (kind, class_conf): (ObstacleKind, f64) =
                    if upper_ratio > 0.68 && lower_ratio < 0.32 {
                        (ObstacleKind::HighGantry, 0.88)
                    } else if lower_ratio > 0.68 && upper_ratio < 0.32 {
                        (ObstacleKind::LowHurdle, 0.87)
                    } else if total_fg_pixels > 160 {
                        (ObstacleKind::ExpressTram, 0.84)
                    } else {
                        (ObstacleKind::FullPillar, 0.78)
                    };

                // Estimate relative closure speed from frame-to-frame depth delta.
                let rel_speed = match self.prev_lane_depths[lane_idx] {
                    Some(prev_d) if (prev_d - closest_fg_depth).abs() < 4.0 => {
                        (prev_d - closest_fg_depth) / dt_secs
                    }
                    _ => 20.0,
                };
                self.prev_lane_depths[lane_idx] = Some(closest_fg_depth);

                // Occlusion confidence drops when a massive close foreground object fills the lane band.
                let fill_frac = (total_fg_pixels as f64) / ((PIXEL_W * PIXEL_H / 4) as f64);
                let occ_conf = (1.0 - (fill_frac - 0.55).max(0.0) * 1.1).clamp(0.25, 0.98);
                let combined = class_conf.min(occ_conf);
                min_conf = min_conf.min(combined);

                detections.push(PixelDetection {
                    lane,
                    estimated_kind: kind,
                    estimated_distance_m: (closest_fg_depth - 2.2).max(0.0),
                    estimated_rel_speed: rel_speed,
                    class_confidence: class_conf,
                    occlusion_confidence: occ_conf,
                });
            } else {
                self.prev_lane_depths[lane_idx] = None;
            }
        }

        let fallback = min_conf < self.confidence_threshold;
        let reason = if fallback {
            Some(format!(
                "pixel confidence {:.2} below threshold {:.2}; engaging safe fallback",
                min_conf, self.confidence_threshold
            ))
        } else {
            None
        };

        let _ = LANE_X[0];

        PixelObsSummary {
            tick: frame.tick,
            detections,
            min_confidence: min_conf,
            fallback_triggered: fallback,
            fallback_reason: reason,
        }
    }
}
