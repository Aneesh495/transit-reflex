use serde::{Deserialize, Serialize};

use crate::optical_flow::{frame_luminance, sobel_edge_magnitude};
use crate::pixels::{PixelFrame, PIXEL_H, PIXEL_W};

/// Strong perspective rail line detected purely in screen pixel space `(theta_rad, rho_px)`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct HoughRailLine {
    pub theta_rad: f64,
    pub rho_px: f64,
    pub votes: usize,
    pub vanishing_x_norm: f64,
}

/// Complete theme-invariant pixel Hough transform lane & vanishing-point detection result.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct HoughLaneDetection {
    pub tick: u64,
    pub top_lines: Vec<HoughRailLine>,
    pub estimated_vanishing_x_norm: f64,
    pub corridor_symmetry_score: f64,
}

/// Runs luminance-gradient Sobel + standard polar Hough accumulator over `frame` strictly from pixels
/// without reading simulator lane state, estimating perspective converging rail guides.
pub fn detect_hough_rail_lines(frame: &PixelFrame, max_lines: usize) -> HoughLaneDetection {
    let w = frame.width.min(PIXEL_W);
    let h = frame.height.min(PIXEL_H);
    let luma = frame_luminance(frame);
    let edges = sobel_edge_magnitude(&luma, w, h);

    let theta_bins = 36usize;
    let max_rho = ((w * w + h * h) as f64).sqrt().ceil() as isize;
    let rho_bins = (max_rho * 2 + 1) as usize;
    let mut accum = vec![0usize; theta_bins * rho_bins];

    for y in (h / 3)..(h.saturating_sub(2)) {
        for x in 2..(w.saturating_sub(2)) {
            if edges[y * w + x] < 0.22 {
                continue;
            }
            for ti in 0..theta_bins {
                let theta = -0.78 + (ti as f64) * (1.56 / ((theta_bins - 1) as f64));
                let rho = (x as f64) * theta.cos() + (y as f64) * theta.sin();
                let ri = (rho.round() as isize + max_rho).clamp(0, rho_bins as isize - 1) as usize;
                accum[ti * rho_bins + ri] += 1;
            }
        }
    }

    let mut peaks = Vec::new();
    for ti in 0..theta_bins {
        let theta = -0.78 + (ti as f64) * (1.56 / ((theta_bins - 1) as f64));
        for ri in 0..rho_bins {
            let votes = accum[ti * rho_bins + ri];
            if votes < 8 {
                continue;
            }
            let rho = (ri as isize - max_rho) as f64;
            let hy = (h as f64) * 0.35;
            let vx = if theta.cos().abs() > 0.15 {
                ((rho - hy * theta.sin()) / theta.cos()) / (w as f64)
            } else {
                0.5
            };
            peaks.push(HoughRailLine {
                theta_rad: theta,
                rho_px: rho,
                votes,
                vanishing_x_norm: vx.clamp(0.0, 1.0),
            });
        }
    }

    peaks.sort_by(|a, b| b.votes.cmp(&a.votes));
    peaks.truncate(max_lines.max(1));

    let est_vx = if peaks.is_empty() {
        0.5
    } else {
        let w_sum: f64 = peaks.iter().map(|l| (l.votes as f64) * l.vanishing_x_norm).sum();
        let tot_v: f64 = peaks.iter().map(|l| l.votes as f64).sum();
        (w_sum / tot_v.max(1.0)).clamp(0.0, 1.0)
    };
    let symmetry = 1.0 - ((est_vx - 0.5).abs() * 2.0).clamp(0.0, 1.0);

    HoughLaneDetection {
        tick: frame.tick,
        top_lines: peaks,
        estimated_vanishing_x_norm: est_vx,
        corridor_symmetry_score: symmetry,
    }
}
