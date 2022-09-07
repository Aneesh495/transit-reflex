use serde::{Deserialize, Serialize};
use tr_world::Lane;

use crate::subway_profile::CorridorViewportCalib;

/// Single image-plane to normalized corridor coordinate correspondence pair.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct LaneCalibrationPoint {
    pub norm_x: f64,
    pub target_lane_coord: f64,
}

/// Result of ordinary least-squares 1D linear projective fit mapping normalized screen `x`
/// to corridor lane coordinates (`left = 0.0`, `center = 1.0`, `right = 2.0`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LaneCalibrationSolution {
    pub slope: f64,
    pub intercept: f64,
    pub rmse_lane_units: f64,
    pub left_right_seam_x: f64,
    pub center_right_seam_x: f64,
    pub fitted_calib: CorridorViewportCalib,
}

/// Solves regular least-squares affine mapping `y = a * x + b` from sample pairs `(norm_x, lane_coord)`
/// and derives normalized viewport split boundaries matching `CorridorViewportCalib`.
pub fn fit_viewport_lane_calibration(
    points: &[LaneCalibrationPoint],
) -> Result<LaneCalibrationSolution, String> {
    if points.len() < 2 {
        return Err("at least 2 correspondence points required for calibration fit".into());
    }

    let n = points.len() as f64;
    let mut sum_x = 0.0f64;
    let mut sum_y = 0.0f64;
    let mut sum_xx = 0.0f64;
    let mut sum_xy = 0.0f64;

    for pt in points {
        if !pt.norm_x.is_finite() || !pt.target_lane_coord.is_finite() {
            return Err("non-finite calibration coordinate".into());
        }
        sum_x += pt.norm_x;
        sum_y += pt.target_lane_coord;
        sum_xx += pt.norm_x * pt.norm_x;
        sum_xy += pt.norm_x * pt.target_lane_coord;
    }

    let denom = n * sum_xx - sum_x * sum_x;
    if denom.abs() < 1e-12 {
        return Err("degenerate collinear calibration points".into());
    }

    let slope = (n * sum_xy - sum_x * sum_y) / denom;
    let intercept = (sum_y - slope * sum_x) / n;

    if slope <= 0.1 {
        return Err(format!("non-monotonic fitted lane slope {:.4}", slope));
    }

    let mut sq_err = 0.0f64;
    for pt in points {
        let pred = slope * pt.norm_x + intercept;
        let d = pred - pt.target_lane_coord;
        sq_err += d * d;
    }
    let rmse = (sq_err / n).sqrt();

    // Seams sit at lane_coord = 0.5 (Left|Center) and 1.5 (Center|Right).
    let seam_lc = ((0.5 - intercept) / slope).clamp(0.1, 0.49);
    let seam_cr = ((1.5 - intercept) / slope).clamp(seam_lc + 0.05, 0.9);

    let outer_left = ((-0.5 - intercept) / slope).clamp(0.02, seam_lc - 0.05);
    let outer_right = ((2.5 - intercept) / slope).clamp(seam_cr + 0.05, 0.98);
    let fitted_calib = CorridorViewportCalib {
        lane_x_norm_edges: [outer_left, seam_lc, seam_cr, outer_right],
        ..CorridorViewportCalib::default()
    };

    Ok(LaneCalibrationSolution {
        slope,
        intercept,
        rmse_lane_units: rmse,
        left_right_seam_x: seam_lc,
        center_right_seam_x: seam_cr,
        fitted_calib,
    })
}

/// Validates that fitted seams classify canonical lane centers accurately.
pub fn verify_calibration_classification(sol: &LaneCalibrationSolution) -> bool {
    let lc = sol.fitted_calib.map_norm_x_to_lane(0.15) == Lane::LEFT;
    let cc = sol.fitted_calib.map_norm_x_to_lane(0.50) == Lane::CENTER;
    let rc = sol.fitted_calib.map_norm_x_to_lane(0.85) == Lane::RIGHT;
    lc && cc && rc
}
