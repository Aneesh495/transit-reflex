use serde::{Deserialize, Serialize};
use tr_math::Vec3;

use crate::pixels::{PixelFrame, PIXEL_H, PIXEL_W};

/// Reconstructed 3D corridor point back-projected from synthetic `84x64` depth frame.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ProjectedVoxelSample {
    pub px: usize,
    pub py: usize,
    pub depth_m: f64,
    pub local_pos: Vec3,
}

/// Ground-plane and foreground corridor elevation map reconstructed purely from range pixels.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DepthPointCloudSummary {
    pub tick: u64,
    pub valid_points: usize,
    pub closest_obstacle_m: f64,
    pub ground_elevation_residual_m: f64,
    pub lane_occupied_fractions: [f64; 3],
    pub samples: Vec<ProjectedVoxelSample>,
}

/// Unprojects pixel depth buffer into runner-relative 3D space `(x_lateral, y_up, z_forward)`.
pub fn unproject_pixel_depth_cloud(
    frame: &PixelFrame,
    fov_v_deg: f64,
    max_samples: usize,
) -> DepthPointCloudSummary {
    let w = frame.width.max(1);
    let h = frame.height.max(1);
    let aspect = (w as f64) / (h as f64);
    let tan_half_v = (0.5 * fov_v_deg.to_radians()).tan().max(0.1);
    let tan_half_h = tan_half_v * aspect;
    let eye_y = 1.65f64;

    let mut samples = Vec::new();
    let mut closest = 99.9f64;
    let mut ground_err_sum = 0.0f64;
    let mut ground_cnt = 0usize;
    let mut lane_occ = [0usize; 3];
    let mut lane_tot = [0usize; 3];
    let mut valid_points = 0usize;

    let stride = if max_samples >= PIXEL_W * PIXEL_H {
        1
    } else {
        ((PIXEL_W * PIXEL_H) / max_samples.max(64)).max(1)
    };

    for py in 0..h {
        let ndc_y = 1.0 - 2.0 * ((py as f64 + 0.5) / (h as f64));
        for px in 0..w {
            let idx = py * w + px;
            let d = frame.depth_m.get(idx).copied().unwrap_or(99.9) as f64;
            if !d.is_finite() || d >= 75.0 || d <= 0.1 {
                continue;
            }
            valid_points += 1;
            let ndc_x = 2.0 * ((px as f64 + 0.5) / (w as f64)) - 1.0;

            let local_x = ndc_x * d * tan_half_h;
            let local_y = eye_y + ndc_y * d * tan_half_v;
            let local_pos = Vec3::new(local_x, local_y, d);

            // Classify lateral corridor bin (-3.75 .. -1.25 | -1.25 .. +1.25 | +1.25 .. +3.75).
            if local_x.abs() <= 4.0 {
                let li = if local_x < -1.25 {
                    0
                } else if local_x <= 1.25 {
                    1
                } else {
                    2
                };
                lane_tot[li] += 1;
                if local_y >= 0.25 && local_y <= 3.0 && d <= 50.0 {
                    lane_occ[li] += 1;
                    if d < closest {
                        closest = d;
                    }
                } else if local_y.abs() < 0.25 {
                    ground_err_sum += local_y.abs();
                    ground_cnt += 1;
                }
            }

            if idx % stride == 0 && samples.len() < max_samples {
                samples.push(ProjectedVoxelSample {
                    px,
                    py,
                    depth_m: d,
                    local_pos,
                });
            }
        }
    }

    let lane_fracs = [
        (lane_occ[0] as f64) / (lane_tot[0].max(1) as f64),
        (lane_occ[1] as f64) / (lane_tot[1].max(1) as f64),
        (lane_occ[2] as f64) / (lane_tot[2].max(1) as f64),
    ];

    DepthPointCloudSummary {
        tick: frame.tick,
        valid_points,
        closest_obstacle_m: closest,
        ground_elevation_residual_m: if ground_cnt > 0 {
            ground_err_sum / (ground_cnt as f64)
        } else {
            0.0
        },
        lane_occupied_fractions: lane_fracs,
        samples,
    }
}
