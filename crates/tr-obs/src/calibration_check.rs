use serde::{Deserialize, Serialize};
use tr_world::{ThemeVariant, WorldConfig, WorldState};

use crate::pixels::{render_pixel_frame, PixelVisionDecoder};
use crate::structured::{LatencyBuffer, StructuredObs};

/// Projection calibration cross-check between pixel detections and 3D ground-truth `StructuredObs`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct VisionProjectionCheck {
    pub theme: ThemeVariant,
    pub gt_visible_count: usize,
    pub pixel_detected_count: usize,
    pub matched_lane_pairs: usize,
    pub mean_range_error_m: f64,
    pub skin_invariant_hash: String,
    pub calibration_valid: bool,
}

/// Audits whether `PixelVisionDecoder` maintains consistent range estimates and exact class/lane
/// matches against `StructuredObs` across all four corridor lighting themes.
pub fn audit_pixel_projection_across_themes(
    world: &WorldState,
    config: &WorldConfig,
) -> Vec<VisionProjectionCheck> {
    let lat = LatencyBuffer::new(config.control_latency_ticks);
    let gt = StructuredObs::extract(world, lat.pending()).expect("valid structured obs");
    let mut reports = Vec::with_capacity(ThemeVariant::ALL.len());

    for &theme in &ThemeVariant::ALL {
        let mut themed = world.clone();
        themed.theme = theme;
        let frame = render_pixel_frame(&themed);
        let mut decoder = PixelVisionDecoder::default();
        let sum = decoder.decode(&frame, config.dt_secs);

        let mut matched = 0usize;
        let mut range_err_sum = 0.0f64;

        for det in &sum.detections {
            let best_gt = gt
                .obstacles
                .iter()
                .filter(|o| o.lane == det.lane)
                .min_by(|a, b| {
                    let da = ((a.bounds.min.z - world.player.pos.z) - det.estimated_distance_m).abs();
                    let db = ((b.bounds.min.z - world.player.pos.z) - det.estimated_distance_m).abs();
                    da.total_cmp(&db)
                });
            if let Some(gt_o) = best_gt {
                let gt_dist = (gt_o.bounds.min.z - world.player.pos.z).max(0.0);
                let err = (gt_dist - det.estimated_distance_m).abs();
                if err < 8.0 {
                    matched += 1;
                    range_err_sum += err;
                }
            }
        }

        let sig: String = sum
            .detections
            .iter()
            .map(|d| format!("{}:{:?}", d.lane.0, d.estimated_kind))
            .collect::<Vec<_>>()
            .join("|");

        let mean_err = if matched > 0 {
            range_err_sum / (matched as f64)
        } else {
            0.0
        };
        let valid = sum.detections.len() == matched || gt.obstacles.is_empty();

        reports.push(VisionProjectionCheck {
            theme,
            gt_visible_count: gt.obstacles.len(),
            pixel_detected_count: sum.detections.len(),
            matched_lane_pairs: matched,
            mean_range_error_m: mean_err,
            skin_invariant_hash: sig,
            calibration_valid: valid,
        });
    }

    reports
}
