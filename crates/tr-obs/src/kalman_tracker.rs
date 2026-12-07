use serde::{Deserialize, Serialize};
use tr_world::{Lane, ObstacleKind};

use crate::pixels::{PixelDetection, PixelObsSummary};

/// Per-lane alpha-beta visual state tracker smoothing noisy `PixelDetection` distances
/// and relative closing velocities across consecutive frames.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LaneTrack {
    pub lane: Lane,
    pub active: bool,
    pub est_distance_m: f64,
    pub est_closing_speed_mps: f64,
    pub kind: ObstacleKind,
    pub confidence: f64,
    pub age_frames: u32,
    pub missed_frames: u32,
}

impl LaneTrack {
    pub fn empty(lane: Lane) -> Self {
        Self {
            lane,
            active: false,
            est_distance_m: 99.0,
            est_closing_speed_mps: 0.0,
            kind: ObstacleKind::FullPillar,
            confidence: 0.0,
            age_frames: 0,
            missed_frames: 0,
        }
    }
}

/// Multi-frame pixel track filter enforcing temporal coherence and occlusion uncertainty decay.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AlphaBetaPixelTracker {
    pub alpha: f64,
    pub beta: f64,
    pub tracks: [LaneTrack; 3],
}

impl Default for AlphaBetaPixelTracker {
    fn default() -> Self {
        Self {
            alpha: 0.65,
            beta: 0.18,
            tracks: [
                LaneTrack::empty(Lane::LEFT),
                LaneTrack::empty(Lane::CENTER),
                LaneTrack::empty(Lane::RIGHT),
            ],
        }
    }
}

impl AlphaBetaPixelTracker {
    /// Updates all 3 lane tracks from the latest `PixelObsSummary` over step `dt_secs`.
    pub fn update(&mut self, summary: &PixelObsSummary, dt_secs: f64) -> &[LaneTrack; 3] {
        let dt = dt_secs.max(1e-4);
        let mut seen = [false; 3];

        for det in &summary.detections {
            let idx = det.lane.index();
            seen[idx] = true;
            self.assimilate(idx, det, dt);
        }

        for (idx, &was_seen) in seen.iter().enumerate() {
            if !was_seen && self.tracks[idx].active {
                let tr = &mut self.tracks[idx];
                tr.est_distance_m = (tr.est_distance_m - tr.est_closing_speed_mps * dt).max(0.0);
                tr.missed_frames += 1;
                tr.confidence *= 0.72;
                if tr.missed_frames > 4 || tr.est_distance_m <= 0.1 {
                    *tr = LaneTrack::empty(Lane(idx as u8));
                }
            }
        }
        &self.tracks
    }

    fn assimilate(&mut self, idx: usize, det: &PixelDetection, dt: f64) {
        let tr = &mut self.tracks[idx];
        if !tr.active || (det.estimated_distance_m - tr.est_distance_m).abs() > 5.0 {
            tr.active = true;
            tr.est_distance_m = det.estimated_distance_m;
            tr.est_closing_speed_mps = det.estimated_rel_speed;
            tr.kind = det.estimated_kind;
            tr.confidence = det.class_confidence.min(det.occlusion_confidence);
            tr.age_frames = 1;
            tr.missed_frames = 0;
        } else {
            let pred_d = tr.est_distance_m - tr.est_closing_speed_mps * dt;
            let residual = det.estimated_distance_m - pred_d;
            tr.est_distance_m = (pred_d + self.alpha * residual).max(0.0);
            tr.est_closing_speed_mps =
                (tr.est_closing_speed_mps - (self.beta / dt) * residual).clamp(0.0, 65.0);
            tr.kind = det.estimated_kind;
            tr.confidence = (0.5 * tr.confidence + 0.5 * det.class_confidence.min(det.occlusion_confidence)).clamp(0.0, 1.0);
            tr.age_frames += 1;
            tr.missed_frames = 0;
        }
    }
}
