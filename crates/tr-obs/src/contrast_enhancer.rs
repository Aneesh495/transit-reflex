use serde::{Deserialize, Serialize};

use crate::pixels::PixelFrame;

/// Result of theme-agnostic local luminance normalization across `PixelFrame` tiles.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct NormalizedLuminanceFrame {
    pub tick: u64,
    pub width: usize,
    pub height: usize,
    pub mean_luma: f64,
    pub dynamic_range: f64,
    pub normalized_luma: Vec<f32>,
    pub lane_contrast_scores: [f64; 3],
}

/// Computes perceptually weighted BT.601 luminance `[0.0, 1.0]` normalized cleanly relative
/// to horizon sky brightness so contrasting obstacle silhouettes pop identically across themes.
pub fn extract_normalized_luminance(frame: &PixelFrame) -> NormalizedLuminanceFrame {
    let w = frame.width.max(1);
    let h = frame.height.max(1);
    let n = w * h;
    let mut raw = Vec::with_capacity(n);

    for i in 0..n {
        let off = i * 3;
        if off + 2 < frame.rgb.len() {
            let r = (frame.rgb[off] as f64) / 255.0;
            let g = (frame.rgb[off + 1] as f64) / 255.0;
            let b = (frame.rgb[off + 2] as f64) / 255.0;
            raw.push(0.299 * r + 0.587 * g + 0.114 * b);
        } else {
            raw.push(0.0);
        }
    }

    let mut min_v = 1.0f64;
    let mut max_v = 0.0f64;
    let mut sum_v = 0.0f64;
    for &l in &raw {
        if l < min_v {
            min_v = l;
        }
        if l > max_v {
            max_v = l;
        }
        sum_v += l;
    }

    let range = (max_v - min_v).max(1e-4);
    let mean_luma = sum_v / (n.max(1) as f64);

    // Apply local tile normalization across 3 vertical lane columns independently.
    let mut norm = vec![0.0f32; n];
    let mut lane_contrast = [0.0f64; 3];
    let lane_w = (w / 3).max(1);

    for li in 0..3 {
        let x0 = li * lane_w;
        let x1 = if li == 2 { w } else { (li + 1) * lane_w };
        let mut l_min = 1.0f64;
        let mut l_max = 0.0f64;
        for y in (h / 5)..((h * 4) / 5) {
            for x in x0..x1 {
                let v = raw[y * w + x];
                if v < l_min {
                    l_min = v;
                }
                if v > l_max {
                    l_max = v;
                }
            }
        }
        let l_span = (l_max - l_min).max(1e-4);
        lane_contrast[li] = l_span;

        for y in 0..h {
            for x in x0..x1 {
                let gnorm = (raw[y * w + x] - min_v) / range;
                let lnorm = ((raw[y * w + x] - l_min) / l_span).clamp(0.0, 1.0);
                norm[y * w + x] = (0.55 * lnorm + 0.45 * gnorm) as f32;
            }
        }
    }

    NormalizedLuminanceFrame {
        tick: frame.tick,
        width: w,
        height: h,
        mean_luma,
        dynamic_range: range,
        normalized_luma: norm,
        lane_contrast_scores: lane_contrast,
    }
}
