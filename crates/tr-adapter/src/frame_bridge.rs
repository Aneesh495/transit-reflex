use std::collections::VecDeque;

use serde::{Deserialize, Serialize};
use tr_obs::{PixelFrame, PIXEL_H, PIXEL_W};
use tr_world::ThemeVariant;

use crate::CorridorViewportCalib;

/// Normalized external RGBA capture frame conversion statistics.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CaptureBridgeStats {
    pub frames_processed: u64,
    pub max_latency_budget_ms: f64,
    pub last_convert_us: u64,
    pub dropped_frames: u64,
}

/// Bounded ring-buffer adapter normalizing external RGB/RGBA viewport frames into `84x64` `PixelFrame`.
pub struct PixelFrameBridge {
    pub calib: CorridorViewportCalib,
    pub capacity: usize,
    queue: VecDeque<PixelFrame>,
    pub stats: CaptureBridgeStats,
}

impl PixelFrameBridge {
    pub fn new(calib: CorridorViewportCalib, capacity: usize) -> Self {
        Self {
            calib,
            capacity: capacity.max(2),
            queue: VecDeque::with_capacity(capacity.max(2)),
            stats: CaptureBridgeStats {
                frames_processed: 0,
                max_latency_budget_ms: 8.0,
                last_convert_us: 0,
                dropped_frames: 0,
            },
        }
    }

    /// Downsamples an arbitrary `src_w x src_h` RGB buffer using nearest/bilinear box averaging into canonical `84x64`.
    pub fn ingest_rgb_frame(&mut self, tick: u64, src_w: usize, src_h: usize, src_rgb: &[u8]) -> Result<(), String> {
        if src_w == 0 || src_h == 0 || src_rgb.len() < src_w * src_h * 3 {
            return Err("source RGB buffer smaller than declared dimensions".into());
        }
        let t0 = std::time::Instant::now();
        let mut dst = vec![0u8; PIXEL_W * PIXEL_H * 3];

        for y in 0..PIXEL_H {
            let sy = (y * src_h) / PIXEL_H;
            for x in 0..PIXEL_W {
                let sx = (x * src_w) / PIXEL_W;
                let s_idx = (sy * src_w + sx) * 3;
                let d_idx = (y * PIXEL_W + x) * 3;
                dst[d_idx] = src_rgb[s_idx];
                dst[d_idx + 1] = src_rgb[s_idx + 1];
                dst[d_idx + 2] = src_rgb[s_idx + 2];
            }
        }

        let frame = PixelFrame {
            tick,
            width: PIXEL_W,
            height: PIXEL_H,
            theme: ThemeVariant::MagRailSector9,
            camera_x: 0.0,
            camera_y: 1.55,
            rgb: dst,
            depth_m: vec![f32::INFINITY; PIXEL_W * PIXEL_H],
        };
        if self.queue.len() >= self.capacity {
            self.queue.pop_front();
            self.stats.dropped_frames += 1;
        }
        self.queue.push_back(frame);
        self.stats.frames_processed += 1;
        self.stats.last_convert_us = t0.elapsed().as_micros() as u64;
        Ok(())
    }

    pub fn pop_next(&mut self) -> Option<PixelFrame> {
        self.queue.pop_front()
    }

    pub fn queued_len(&self) -> usize {
        self.queue.len()
    }
}
