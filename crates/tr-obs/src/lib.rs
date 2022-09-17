//! Observation modes and contract enforcement for Transit Reflex:
//! finite-horizon structured observations with occlusion raycasting, latency buffers,
//! and skin-independent pixel-frame rendering and decoding.

pub mod calibration_check;
pub mod contrast_enhancer;
pub mod depth_contour;
pub mod depth_projection;
pub mod hough_lanes;
pub mod kalman_tracker;
pub mod optical_flow;
pub mod pixel_features;
pub mod pixels;
pub mod stereo_horizon;
pub mod structured;
pub mod track_association;
pub mod tracker_eval;

pub use calibration_check::{audit_pixel_projection_across_themes, VisionProjectionCheck};
pub use contrast_enhancer::{extract_normalized_luminance, NormalizedLuminanceFrame};
pub use depth_contour::{extract_depth_contours, ContourBlob, DepthContourFrame};
pub use depth_projection::{
    unproject_pixel_depth_cloud, DepthPointCloudSummary, ProjectedVoxelSample,
};
pub use hough_lanes::{detect_hough_rail_lines, HoughLaneDetection, HoughRailLine};
pub use kalman_tracker::{AlphaBetaPixelTracker, LaneTrack};
pub use optical_flow::{
    estimate_lane_optical_flow, frame_luminance, sobel_edge_magnitude, OpticalFlowSummary,
};
pub use pixel_features::{extract_pixel_hog, PixelHogDescriptor, HOG_DIM};
pub use pixels::{
    render_pixel_frame, PixelDetection, PixelFrame, PixelObsSummary, PixelVisionDecoder,
    SkinPalette, PIXEL_H, PIXEL_W,
};
pub use stereo_horizon::{analyze_horizon_depth_bands, HorizonBandEstimate, OcclusionRiskField};
pub use structured::{
    LatencyBuffer, ObsError, ObservedCoin, ObservedObstacle, StructuredObs,
};
pub use track_association::{
    AssociationMetricsReport, PersistentVisionTrack, VisionTrackAssociator,
};
pub use tracker_eval::{VisionTrackerEvalReport, VisionTrackerEvaluator};
