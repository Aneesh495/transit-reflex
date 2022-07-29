use serde::{Deserialize, Serialize};

use crate::optical_flow::frame_luminance;
use crate::pixels::{PixelFrame, PIXEL_H, PIXEL_W};

/// Fixed-dimension pure-pixel spatial-pyramid Histogram of Oriented Gradients descriptor (2x2 cells x 8 bins = 32D).
pub const HOG_DIM: usize = 32;

/// Theme-invariant structural texture & gradient orientation feature summary extracted from RGB pixels.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PixelHogDescriptor {
    pub tick: u64,
    pub pyramid_hog: [f32; HOG_DIM],
    pub upper_lower_contrast_ratio: f32,
}

/// Computes a 2x2 grid x 8 orientation-bin L2-normalized Histogram of Oriented Gradients descriptor
/// purely from luminance gradients in `frame`, invariant across corridor theme color palettes.
pub fn extract_pixel_hog(frame: &PixelFrame) -> PixelHogDescriptor {
    let w = frame.width.min(PIXEL_W);
    let h = frame.height.min(PIXEL_H);
    let luma = frame_luminance(frame);
    let mut bins = [0.0_f32; HOG_DIM];

    if w < 4 || h < 4 || luma.len() < w * h {
        return PixelHogDescriptor {
            tick: frame.tick,
            pyramid_hog: bins,
            upper_lower_contrast_ratio: 0.0,
        };
    }

    let mut upper_e = 0.0_f64;
    let mut lower_e = 0.0_f64;
    let mid_x = w / 2;
    let mid_y = h / 2;

    for y in 1..(h - 1) {
        for x in 1..(w - 1) {
            let gx = luma[y * w + (x + 1)] - luma[y * w + (x - 1)];
            let gy = luma[(y + 1) * w + x] - luma[(y - 1) * w + x];
            let mag = (gx * gx + gy * gy).sqrt();
            if mag < 1e-4 {
                continue;
            }
            let ang = gy.atan2(gx); // [-pi, pi]
            let norm = (ang + std::f64::consts::PI) / (2.0 * std::f64::consts::PI);
            let ori_bin = ((norm * 8.0).floor() as usize).min(7);
            let cell_r = if y < mid_y { 0 } else { 1 };
            let cell_c = if x < mid_x { 0 } else { 1 };
            let cell_idx = cell_r * 2 + cell_c;
            bins[cell_idx * 8 + ori_bin] += mag as f32;

            if y < mid_y {
                upper_e += mag;
            } else {
                lower_e += mag;
            }
        }
    }

    // Cell-wise L2-Hys normalization for illumination invariance.
    for cell in 0..4 {
        let base = cell * 8;
        let sq: f32 = bins[base..base + 8].iter().map(|v| v * v).sum();
        let inv = 1.0 / (sq + 1e-6).sqrt();
        for b in 0..8 {
            bins[base + b] *= inv;
        }
    }

    let ratio = (lower_e / (upper_e + lower_e + 1e-9)) as f32;
    PixelHogDescriptor {
        tick: frame.tick,
        pyramid_hog: bins,
        upper_lower_contrast_ratio: ratio,
    }
}
