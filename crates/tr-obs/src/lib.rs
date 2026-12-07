//! Observation modes and contract enforcement for Transit Reflex:
//! finite-horizon structured observations with occlusion raycasting, latency buffers,
//! and skin-independent pixel-frame rendering and decoding.

pub mod depth_contour;
pub mod kalman_tracker;
pub mod optical_flow;
pub mod pixels;
pub mod structured;

pub use depth_contour::{extract_depth_contours, ContourBlob, DepthContourFrame};
pub use kalman_tracker::{AlphaBetaPixelTracker, LaneTrack};
pub use optical_flow::{
    estimate_lane_optical_flow, frame_luminance, sobel_edge_magnitude, OpticalFlowSummary,
};
pub use pixels::{
    render_pixel_frame, PixelDetection, PixelFrame, PixelObsSummary, PixelVisionDecoder,
    SkinPalette, PIXEL_H, PIXEL_W,
};
pub use structured::{
    LatencyBuffer, ObsError, ObservedCoin, ObservedObstacle, StructuredObs,
};
