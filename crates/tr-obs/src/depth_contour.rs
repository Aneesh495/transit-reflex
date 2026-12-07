use serde::{Deserialize, Serialize};
use tr_world::Lane;

use crate::optical_flow::{frame_luminance, sobel_edge_magnitude};
use crate::pixels::{PixelFrame, PIXEL_H, PIXEL_W};

/// Connected-component foreground contour region extracted strictly from rendered camera pixels.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ContourBlob {
    pub lane: Lane,
    pub min_x: usize,
    pub max_x: usize,
    pub min_y: usize,
    pub max_y: usize,
    pub pixel_area: usize,
    pub aspect_ratio: f64,
    pub mean_edge_strength: f64,
}

/// Pure-vision silhouette & horizon summary invariant to corridor theme color shifts.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DepthContourFrame {
    pub tick: u64,
    pub estimated_horizon_row: usize,
    pub contours: Vec<ContourBlob>,
}

/// Estimates the background horizon band and extracts foreground silhouette contours strictly via
/// luminance gradient density + 4-connected region growing (no world coordinates read).
pub fn extract_depth_contours(frame: &PixelFrame) -> DepthContourFrame {
    let w = frame.width.min(PIXEL_W);
    let h = frame.height.min(PIXEL_H);
    let luma = frame_luminance(frame);
    let edges = sobel_edge_magnitude(&luma, w, h);

    // Estimate horizon row as row with sharp sky-to-corridor edge peak in upper half.
    let mut best_row = h / 3;
    let mut best_row_energy = -1.0_f64;
    for y in 4..(h / 2) {
        let mut row_e = 0.0;
        for x in 4..(w - 4) {
            row_e += edges[y * w + x];
        }
        if row_e > best_row_energy {
            best_row_energy = row_e;
            best_row = y;
        }
    }

    // Foreground binary mask via adaptive threshold on local Sobel + center-row chroma contrast.
    let mut fg = vec![false; w * h];
    let bg_r = frame.rgb[0] as f64;
    let bg_g = frame.rgb[1] as f64;
    let bg_b = frame.rgb[2] as f64;
    for y in best_row.max(6)..(h.saturating_sub(2)) {
        for x in 2..(w.saturating_sub(2)) {
            let idx = y * w + x;
            let px = &frame.rgb[idx * 3..idx * 3 + 3];
            let dc = ((px[0] as f64 - bg_r).abs()
                + (px[1] as f64 - bg_g).abs()
                + (px[2] as f64 - bg_b).abs())
                / 765.0;
            if edges[idx] > 0.16 || dc > 0.22 {
                fg[idx] = true;
            }
        }
    }

    let mut visited = vec![false; w * h];
    let mut contours = Vec::new();
    let mut queue = Vec::with_capacity(64);

    for sy in best_row.max(6)..(h.saturating_sub(2)) {
        for sx in 2..(w.saturating_sub(2)) {
            let start_idx = sy * w + sx;
            if !fg[start_idx] || visited[start_idx] {
                continue;
            }
            visited[start_idx] = true;
            queue.clear();
            queue.push((sx, sy));

            let mut min_x = sx;
            let mut max_x = sx;
            let mut min_y = sy;
            let mut max_y = sy;
            let mut area = 0usize;
            let mut edge_sum = 0.0_f64;
            let mut head = 0usize;

            while head < queue.len() {
                let (cx, cy) = queue[head];
                head += 1;
                area += 1;
                edge_sum += edges[cy * w + cx];
                min_x = min_x.min(cx);
                max_x = max_x.max(cx);
                min_y = min_y.min(cy);
                max_y = max_y.max(cy);

                let nbrs = [
                    (cx.wrapping_sub(1), cy),
                    (cx + 1, cy),
                    (cx, cy.wrapping_sub(1)),
                    (cx, cy + 1),
                ];
                for (nx, ny) in nbrs {
                    if nx >= 2 && nx < w - 2 && ny >= best_row && ny < h - 2 {
                        let nidx = ny * w + nx;
                        if fg[nidx] && !visited[nidx] {
                            visited[nidx] = true;
                            queue.push((nx, ny));
                        }
                    }
                }
            }

            if area >= 6 {
                let mid_x = (min_x + max_x) / 2;
                let lane = if mid_x < w / 3 {
                    Lane::LEFT
                } else if mid_x < (2 * w) / 3 {
                    Lane::CENTER
                } else {
                    Lane::RIGHT
                };
                let bw = (max_x - min_x + 1) as f64;
                let bh = (max_y - min_y + 1) as f64;
                contours.push(ContourBlob {
                    lane,
                    min_x,
                    max_x,
                    min_y,
                    max_y,
                    pixel_area: area,
                    aspect_ratio: bw / bh.max(1.0),
                    mean_edge_strength: edge_sum / (area as f64),
                });
            }
        }
    }

    contours.sort_by(|a, b| b.pixel_area.cmp(&a.pixel_area));
    DepthContourFrame {
        tick: frame.tick,
        estimated_horizon_row: best_row,
        contours,
    }
}
