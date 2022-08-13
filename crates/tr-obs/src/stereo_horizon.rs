use serde::{Deserialize, Serialize};
use tr_world::Lane;

use crate::pixels::{PixelFrame, PIXEL_H, PIXEL_W};

/// Multi-band depth and edge confidence estimate for one longitudinal lane cell.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct HorizonBandEstimate {
    pub lane: Lane,
    pub band_index: usize,
    pub z_near_m: f64,
    pub z_far_m: f64,
    pub min_depth_m: f64,
    pub depth_discontinuity_m: f64,
    pub edge_contrast: f64,
    pub occlusion_probability: f64,
}

/// Consolidated 3-lane depth-fusion horizon readout extracted from rendered `84x64` pixels.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct OcclusionRiskField {
    pub tick: u64,
    pub bands: Vec<HorizonBandEstimate>,
    pub lane_occlusion_risk: [f64; 3],
    pub lane_min_depth_m: [f64; 3],
    pub horizon_clear_confidence: f64,
}

fn band_depth_limits(band: usize) -> (f64, f64) {
    match band {
        0 => (0.0, 10.0),
        1 => (10.0, 22.0),
        2 => (22.0, 36.0),
        3 => (36.0, 52.0),
        _ => (52.0, 72.0),
    }
}

fn rgb_luma(frame: &PixelFrame, x: usize, y: usize) -> f64 {
    let idx = (y * frame.width + x) * 3;
    if idx + 2 >= frame.rgb.len() {
        return 0.0;
    }
    let r = frame.rgb[idx] as f64 / 255.0;
    let g = frame.rgb[idx + 1] as f64 / 255.0;
    let b = frame.rgb[idx + 2] as f64 / 255.0;
    0.299 * r + 0.587 * g + 0.114 * b
}

/// Fuses rendered pixel luminance edges with synthetic range-finder samples across 3 lanes x 5 range bands.
pub fn analyze_horizon_depth_bands(frame: &PixelFrame) -> OcclusionRiskField {
    let w = frame.width.max(PIXEL_W).min(frame.width);
    let h = frame.height.max(PIXEL_H).min(frame.height);
    let lane_w = (w / 3).max(1);
    let horizon_y_top = h / 5;
    let horizon_y_bot = (h * 4) / 5;

    let mut bands = Vec::with_capacity(15);
    let mut lane_risk = [0.0f64; 3];
    let mut lane_min = [99.9f64; 3];

    for lane in Lane::ALL {
        let li = lane.index();
        let x0 = li * lane_w;
        let x1 = if li == 2 { w } else { (li + 1) * lane_w };

        for band_idx in 0..5 {
            let (z_near, z_far) = band_depth_limits(band_idx);
            let mut min_d = f64::INFINITY;
            let mut max_d = 0.0f64;
            let mut edge_sum = 0.0f64;
            let mut count = 0usize;

            for y in horizon_y_top..horizon_y_bot {
                for x in x0..x1 {
                    let px_idx = y * frame.width + x;
                    let d = frame.depth_m.get(px_idx).copied().unwrap_or(99.9) as f64;
                    if d >= z_near && d <= z_far {
                        if d < min_d {
                            min_d = d;
                        }
                        if d > max_d {
                            max_d = d;
                        }
                        if x + 1 < x1 && y + 1 < horizon_y_bot {
                            let dx = (rgb_luma(frame, x + 1, y) - rgb_luma(frame, x, y)).abs();
                            let dy = (rgb_luma(frame, x, y + 1) - rgb_luma(frame, x, y)).abs();
                            edge_sum += (dx + dy) * 0.5;
                        }
                        count += 1;
                    }
                }
            }

            let obs_min_d = if min_d.is_finite() { min_d } else { z_far };
            let disc = if count > 0 { (max_d - obs_min_d).max(0.0) } else { 0.0 };
            let mean_edge = if count > 0 { edge_sum / (count as f64) } else { 0.0 };

            // Higher occlusion when near silhouette blocks large fraction of vertical column with sharp step.
            let density_ratio = (count as f64) / ((lane_w * (horizon_y_bot - horizon_y_top)).max(1) as f64);
            let occ_prob = ((density_ratio * 1.4) + (disc / 20.0) * 0.25 + mean_edge * 0.5).clamp(0.0, 1.0);

            if obs_min_d < lane_min[li] && count > 0 {
                lane_min[li] = obs_min_d;
            }
            if occ_prob > lane_risk[li] {
                lane_risk[li] = occ_prob;
            }

            bands.push(HorizonBandEstimate {
                lane,
                band_index: band_idx,
                z_near_m: z_near,
                z_far_m: z_far,
                min_depth_m: obs_min_d,
                depth_discontinuity_m: disc,
                edge_contrast: mean_edge,
                occlusion_probability: occ_prob,
            });
        }
    }

    let min_clear_confidence = 1.0 - (lane_risk.iter().copied().fold(0.0f64, f64::min));
    OcclusionRiskField {
        tick: frame.tick,
        bands,
        lane_occlusion_risk: lane_risk,
        lane_min_depth_m: lane_min,
        horizon_clear_confidence: min_clear_confidence.clamp(0.0, 1.0),
    }
}
