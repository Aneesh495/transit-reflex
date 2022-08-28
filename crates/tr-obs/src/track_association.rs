use serde::{Deserialize, Serialize};
use tr_world::{Lane, ObstacleKind};

use crate::pixels::{PixelDetection, PixelObsSummary};

/// Persistent vision-level object tracklet maintained via nearest-neighbor Mahalanobis gating.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PersistentVisionTrack {
    pub track_id: u64,
    pub lane: Lane,
    pub kind: ObstacleKind,
    pub estimated_distance_m: f64,
    pub estimated_closing_mps: f64,
    pub confidence: f64,
    pub age_ticks: u64,
    pub missed_ticks: u64,
    pub occlusion_hold: bool,
}

/// Data-association summary across a multi-tick vision rollout.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AssociationMetricsReport {
    pub frames_processed: u64,
    pub total_detections: usize,
    pub tracks_created: u64,
    pub tracks_matched: u64,
    pub tracks_coasted_occluded: u64,
    pub id_switches: u64,
    pub mean_track_confidence: f64,
}

/// Multi-object nearest-neighbor tracker associating `PixelDetection` outputs over time
/// while coasting occluded tracks safely through short dark intervals behind trams.
#[derive(Debug, Clone)]
pub struct VisionTrackAssociator {
    pub tracks: Vec<PersistentVisionTrack>,
    next_id: u64,
    max_gate_m: f64,
    max_coast_ticks: u64,
    frames_processed: u64,
    total_detections: usize,
    tracks_matched: u64,
    tracks_coasted: u64,
    id_switches: u64,
}

impl Default for VisionTrackAssociator {
    fn default() -> Self {
        Self {
            tracks: Vec::new(),
            next_id: 1,
            max_gate_m: 6.5,
            max_coast_ticks: 8,
            frames_processed: 0,
            total_detections: 0,
            tracks_matched: 0,
            tracks_coasted: 0,
            id_switches: 0,
        }
    }
}

impl VisionTrackAssociator {
    /// Updates track states using `summary` observations and advancing existing hypotheses by `dt_secs`.
    pub fn step(&mut self, summary: &PixelObsSummary, player_vz: f64, dt_secs: f64) -> &[PersistentVisionTrack] {
        self.frames_processed += 1;
        self.total_detections += summary.detections.len();

        // 1. Predict step for existing tracks along longitudinal axis.
        for tr in &mut self.tracks {
            let speed = tr.estimated_closing_mps.max(player_vz * 0.5);
            tr.estimated_distance_m = (tr.estimated_distance_m - speed * dt_secs).max(-2.0);
            tr.age_ticks += 1;
            tr.missed_ticks += 1;
        }

        // 2. Build gated assignment cost matrix (track_idx, det_idx, distance_cost).
        let mut pairs: Vec<(usize, usize, f64)> = Vec::new();
        for (ti, tr) in self.tracks.iter().enumerate() {
            for (di, det) in summary.detections.iter().enumerate() {
                if tr.lane != det.lane {
                    continue;
                }
                let dz = (tr.estimated_distance_m - det.estimated_distance_m).abs();
                if dz <= self.max_gate_m {
                    let class_pen = if tr.kind == det.estimated_kind { 0.0 } else { 1.5 };
                    pairs.push((ti, di, dz + class_pen));
                }
            }
        }
        pairs.sort_by(|a, b| a.2.total_cmp(&b.2));

        let mut track_used = vec![false; self.tracks.len()];
        let mut det_used = vec![false; summary.detections.len()];

        for (ti, di, _) in pairs {
            if track_used[ti] || det_used[di] {
                continue;
            }
            track_used[ti] = true;
            det_used[di] = true;
            self.tracks_matched += 1;

            let det: &PixelDetection = &summary.detections[di];
            let tr = &mut self.tracks[ti];
            let dt = dt_secs.max(1e-3);
            let measured_vel = (tr.estimated_distance_m - det.estimated_distance_m) / dt + tr.estimated_closing_mps;
            let blended_vel = 0.7 * tr.estimated_closing_mps + 0.3 * measured_vel.clamp(5.0, 75.0);

            if tr.kind != det.estimated_kind && tr.confidence > 0.65 && det.class_confidence > 0.65 {
                self.id_switches += 1;
            }
            tr.kind = det.estimated_kind;
            tr.estimated_distance_m = det.estimated_distance_m;
            tr.estimated_closing_mps = blended_vel;
            tr.confidence = (0.65 * tr.confidence + 0.35 * det.class_confidence).clamp(0.0, 1.0);
            tr.missed_ticks = 0;
            tr.occlusion_hold = det.occlusion_confidence > 0.4;
        }

        // 3. Coast unmatched tracks that still lie in front of the runner cleanly.
        for (ti, tr) in self.tracks.iter_mut().enumerate() {
            if !track_used[ti] && tr.missed_ticks <= self.max_coast_ticks && tr.estimated_distance_m > 0.5 {
                tr.occlusion_hold = true;
                tr.confidence = (tr.confidence * 0.9).max(0.15);
                self.tracks_coasted += 1;
            }
        }

        // Prune expired or behind-camera tracks.
        self.tracks
            .retain(|tr| tr.missed_ticks <= self.max_coast_ticks && tr.estimated_distance_m >= -0.5);

        // 4. Spawn new tracks for unmatched foreground detections.
        for (di, det) in summary.detections.iter().enumerate() {
            if det_used[di] {
                continue;
            }
            let init_closing = if det.estimated_kind.is_moving() {
                player_vz + 12.0
            } else {
                player_vz
            };
            self.tracks.push(PersistentVisionTrack {
                track_id: self.next_id,
                lane: det.lane,
                kind: det.estimated_kind,
                estimated_distance_m: det.estimated_distance_m,
                estimated_closing_mps: init_closing,
                confidence: det.class_confidence,
                age_ticks: 1,
                missed_ticks: 0,
                occlusion_hold: det.occlusion_confidence > 0.4,
            });
            self.next_id += 1;
        }

        &self.tracks
    }

    /// Returns cumulative multi-object tracking diagnostics.
    pub fn summarize(&self) -> AssociationMetricsReport {
        let mean_conf = if self.tracks.is_empty() {
            1.0
        } else {
            self.tracks.iter().map(|t| t.confidence).sum::<f64>() / (self.tracks.len() as f64)
        };
        AssociationMetricsReport {
            frames_processed: self.frames_processed,
            total_detections: self.total_detections,
            tracks_created: self.next_id.saturating_sub(1),
            tracks_matched: self.tracks_matched,
            tracks_coasted_occluded: self.tracks_coasted,
            id_switches: self.id_switches,
            mean_track_confidence: mean_conf,
        }
    }
}
