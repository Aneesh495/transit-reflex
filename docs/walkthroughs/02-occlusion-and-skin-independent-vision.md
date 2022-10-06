# Walkthrough 02: Occlusion-Limited Observations and Skin-Independent Pixel Vision

This walkthrough explains how Transit Reflex isolates observation-limited controllers from world truth and evaluates vision invariance across lighting themes.

## Observation Extraction Stages

1. **Line-of-Sight Frustum Raycasting (`crates/tr-math/src/ray.rs`, `crates/tr-obs/src/structured.rs`)**: `StructuredObs::extract` builds a `FrustumSensor` at eye height (`y + 1.55 m`) with forward horizon range `68.0 m`. Tall occluders (`ExpressTram`, `FreightCar`, `FullPillar`) cast shadows along corridor rails so hidden obstacles behind them are withheld (`occluded_count` increments without leaking geometry into `obstacles`).
2. **Feature Purity Verification (`crates/tr-learned/src/features.rs`)**: `extract_features` computes the 36-dimensional observation vector strictly from `StructuredObs` fields. `feature_extractor_has_zero_privileged_occluded_leakage` confirms zero vector change when occluded hazards are mutated behind an `ExpressTram`.
3. **Pixel-Sensor Rendering (`crates/tr-obs/src/pixels.rs`)**: `render_pixel_frame` renders an `84x64` RGB frame + synthetic range channel across four `ThemeVariant` palettes (`MagRailSector9`, `CopperViaduct`, `FrostConduit`, `AmberYard`).
4. **Classical Vision Stack (`crates/tr-obs/src/pixel_features.rs`, `optical_flow.rs`, `hough_lanes.rs`, `kalman_tracker.rs`, `stereo_horizon.rs`)**: `PixelVisionDecoder` combines luminance gradients, Sobel edge energy, depth discontinuities, alpha-beta Kalman tracking, Hough rail localization, and HOG pyramid features to classify lanes without hardcoding RGB skin constants.
5. **Conservative Vision Agent (`crates/tr-planner/src/pixel_agent.rs`)**: `PixelFrameAgent::decide_from_pixels` reconstructs synthetic bounds purely from pixel detections and routes them through `SafeTimedPlanner` fallback safety logic.
