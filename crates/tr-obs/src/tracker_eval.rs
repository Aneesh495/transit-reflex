use serde::{Deserialize, Serialize};
use tr_math::StreamingStats;

use crate::kalman_tracker::LaneTrack;
use crate::pixels::PixelObsSummary;
use crate::structured::StructuredObs;

/// Offline pure-vision tracker accuracy evaluation metrics comparing decoded pixel tracklets
/// against ground-truth visible `StructuredObs` objects strictly after controller execution.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct VisionTrackerEvalReport {
    pub frames_evaluated: u64,
    pub total_gt_visible: usize,
    pub matched_detections: usize,
    pub detection_recall: f64,
    pub lane_match_rate: f64,
    pub range_rmse_m: f64,
    pub mean_confidence: f64,
}

/// Accumulates frame-by-frame precision/recall and longitudinal range RMSE over an evaluation episode.
#[derive(Debug, Clone, Default)]
pub struct VisionTrackerEvaluator {
    frames: u64,
    gt_count: usize,
    matched_count: usize,
    lane_matches: usize,
    sq_err_sum: f64,
    conf_stats: StreamingStats,
}

impl VisionTrackerEvaluator {
    pub fn record_step(
        &mut self,
        gt: &StructuredObs,
        pixel_summary: &PixelObsSummary,
        tracks: &[LaneTrack; 3],
    ) {
        self.frames += 1;
        let z0 = gt.player_pos.z;

        for det in &pixel_summary.detections {
            self.conf_stats.push(det.class_confidence);
        }

        // Compare visible ground-truth obstacles within camera depth band [2m, 55m] against tracks/detections.
        for ob in &gt.obstacles {
            let dz = ob.bounds.min.z - z0;
            if !(2.0..=55.0).contains(&dz) {
                continue;
            }
            self.gt_count += 1;

            let best_det = pixel_summary
                .detections
                .iter()
                .filter(|d| (d.estimated_distance_m - dz).abs() <= 6.5)
                .min_by(|a, b| {
                    (a.estimated_distance_m - dz)
                        .abs()
                        .total_cmp(&(b.estimated_distance_m - dz).abs())
                });

            if let Some(det) = best_det {
                self.matched_count += 1;
                if det.lane == ob.lane {
                    self.lane_matches += 1;
                }
                let err = det.estimated_distance_m - dz;
                self.sq_err_sum += err * err;
            } else if tracks[ob.lane.index()].active
                && (tracks[ob.lane.index()].est_distance_m - dz).abs() <= 7.0
            {
                self.matched_count += 1;
                self.lane_matches += 1;
                let err = tracks[ob.lane.index()].est_distance_m - dz;
                self.sq_err_sum += err * err;
            }
        }
    }

    pub fn summarize(&self) -> VisionTrackerEvalReport {
        let recall = if self.gt_count > 0 {
            (self.matched_count as f64) / (self.gt_count as f64)
        } else {
            1.0
        };
        let lane_rate = if self.matched_count > 0 {
            (self.lane_matches as f64) / (self.matched_count as f64)
        } else {
            1.0
        };
        let rmse = if self.matched_count > 0 {
            (self.sq_err_sum / (self.matched_count as f64)).sqrt()
        } else {
            0.0
        };
        VisionTrackerEvalReport {
            frames_evaluated: self.frames,
            total_gt_visible: self.gt_count,
            matched_detections: self.matched_count,
            detection_recall: recall,
            lane_match_rate: lane_rate,
            range_rmse_m: rmse,
            mean_confidence: if self.conf_stats.count > 0 {
                self.conf_stats.mean
            } else {
                1.0
            },
        }
    }
}
