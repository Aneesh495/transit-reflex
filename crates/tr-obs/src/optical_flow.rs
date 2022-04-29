use serde::{Deserialize, Serialize};
use tr_world::Lane;

use crate::pixels::{PixelFrame, PIXEL_H, PIXEL_W};

/// Summary of skin-independent Sobel edge energy and block-matched downward looming flow per lane.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct OpticalFlowSummary {
    pub tick: u64,
    pub lane_edge_energy: [f64; 3],
    pub lane_looming_vy: [f64; 3],
    pub lane_horizontal_vx: [f64; 3],
    pub looming_hazard_score: [f64; 3],
}

/// Converts RGB triplets into normalized perceptual luma `[0.0, 1.0]`.
pub fn frame_luminance(frame: &PixelFrame) -> Vec<f64> {
    let n = frame.width * frame.height;
    let mut luma = Vec::with_capacity(n);
    for px in frame.rgb.chunks_exact(3) {
        let y = (0.299 * (px[0] as f64) + 0.587 * (px[1] as f64) + 0.114 * (px[2] as f64)) / 255.0;
        luma.push(y);
    }
    luma
}

/// Computes horizontal/vertical Sobel gradient magnitude `[0.0, 1.0]` invariant under constant color shifts.
pub fn sobel_edge_magnitude(luma: &[f64], w: usize, h: usize) -> Vec<f64> {
    let mut mag = vec![0.0_f64; w * h];
    if w < 3 || h < 3 || luma.len() < w * h {
        return mag;
    }
    for y in 1..(h - 1) {
        for x in 1..(w - 1) {
            let p = |dx: isize, dy: isize| -> f64 {
                luma[((y as isize + dy) as usize) * w + ((x as isize + dx) as usize)]
            };
            let gx = -p(-1, -1) + p(1, -1) - 2.0 * p(-1, 0) + 2.0 * p(1, 0) - p(-1, 1) + p(1, 1);
            let gy = -p(-1, -1) - 2.0 * p(0, -1) - p(1, -1) + p(-1, 1) + 2.0 * p(0, 1) + p(1, 1);
            mag[y * w + x] = (gx * gx + gy * gy).sqrt().min(1.0);
        }
    }
    mag
}

/// Estimates coarse optical flow vectors between consecutive rendered frames (`prev` -> `curr`) per corridor lane
/// using gradient-weighted SAD block matching over 6x6 patches inside the forward horizon band.
pub fn estimate_lane_optical_flow(prev: &PixelFrame, curr: &PixelFrame) -> OpticalFlowSummary {
    let w = curr.width.min(PIXEL_W);
    let h = curr.height.min(PIXEL_H);
    let l0 = frame_luminance(prev);
    let l1 = frame_luminance(curr);
    let e0 = sobel_edge_magnitude(&l0, w, h);
    let e1 = sobel_edge_magnitude(&l1, w, h);

    let mut lane_edge = [0.0_f64; 3];
    let mut lane_vy = [0.0_f64; 3];
    let mut lane_vx = [0.0_f64; 3];
    let mut lane_counts = [0usize; 3];

    let patch = 6usize;
    let search = 2isize;
    let y_start = (h / 3).max(4);
    let y_end = (h * 4 / 5).min(h.saturating_sub(patch + 3));

    for by in (y_start..y_end).step_by(patch) {
        for bx in (4..w.saturating_sub(patch + 4)).step_by(patch) {
            let cx = bx + patch / 2;
            let lane_idx = if cx < w / 3 {
                Lane::LEFT.0 as usize
            } else if cx < (2 * w) / 3 {
                Lane::CENTER.0 as usize
            } else {
                Lane::RIGHT.0 as usize
            };

            let mut patch_edge = 0.0_f64;
            for py in 0..patch {
                for px in 0..patch {
                    patch_edge += e1[(by + py) * w + (bx + px)];
                }
            }
            patch_edge /= (patch * patch) as f64;
            lane_edge[lane_idx] += patch_edge;

            // Best integer displacement minimizing Sobel edge SAD (skin-theme invariant).
            let mut best_dx = 0isize;
            let mut best_dy = 0isize;
            let mut best_sad = f64::INFINITY;

            for dy in -search..=search {
                for dx in -search..=search {
                    let mut sad = 0.0_f64;
                    for py in 0..patch {
                        let yy = (by + py) as isize + dy;
                        if yy < 0 || yy >= h as isize {
                            sad += 1.0;
                            continue;
                        }
                        for px in 0..patch {
                            let xx = (bx + px) as isize + dx;
                            if xx < 0 || xx >= w as isize {
                                sad += 1.0;
                                continue;
                            }
                            let v_prev = e0[by * w + py * w + bx + px];
                            let v_curr = e1[(yy as usize) * w + (xx as usize)];
                            sad += (v_curr - v_prev).abs();
                        }
                    }
                    if sad < best_sad {
                        best_sad = sad;
                        best_dx = dx;
                        best_dy = dy;
                    }
                }
            }

            lane_vx[lane_idx] += (best_dx as f64) * patch_edge;
            lane_vy[lane_idx] += (best_dy as f64) * patch_edge;
            lane_counts[lane_idx] += 1;
        }
    }

    let mut looming_hazard_score = [0.0_f64; 3];
    for i in 0..3 {
        let c = (lane_counts[i].max(1)) as f64;
        let w_edge = lane_edge[i].max(1e-6);
        lane_vx[i] /= w_edge;
        lane_vy[i] /= w_edge;
        lane_edge[i] /= c;
        // Downward optical expansion + edge density indicates approaching mass in lane.
        looming_hazard_score[i] = (lane_edge[i] * 3.0 + lane_vy[i].max(0.0) * 0.25).clamp(0.0, 1.0);
    }

    OpticalFlowSummary {
        tick: curr.tick,
        lane_edge_energy: lane_edge,
        lane_looming_vy: lane_vy,
        lane_horizontal_vx: lane_vx,
        looming_hazard_score,
    }
}
