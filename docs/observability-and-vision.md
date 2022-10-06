# Observation Boundaries and Skin-Independent Pixel Vision

A core scientific principle of Transit Reflex is **observation parity**: scorable autonomous agents may observe only what a physical forward-looking runner can legitimately sense under actuation latency.

## Structured Observation (`StructuredObs`)

Extracted via `StructuredObs::extract(world, pending_actions)` (`crates/tr-obs/src/structured.rs`):

- **Horizon Bound**: Only active obstacles, surfaces, forks, and coins inside forward range `horizon_m = 68.0 m` (`>= z_player - 0.5 m`) are considered.
- **Line-of-Sight Occlusion**: `FrustumSensor::evaluate_visibility` casts eye rays from `(pos.x, pos.y + 1.55, pos.z + 0.1)` against tall occluders (`FullPillar`, `ExpressTram`, `FreightCar`). Obstacles falling below visibility threshold `0.2` behind a taller foreground hazard are withheld from `StructuredObs::obstacles` and counted only in metadata `occluded_count` without leaking lane/bounds/type.
- **Validation**: `StructuredObs::validate` rejects `NaN`/infinite states, out-of-range horizons, and mismatched latency queues with explicit `ObsError`.

## Skin-Independent Pixel Vision (`84x64` Sensor)

`PixelFrameAgent` navigates purely from rendered `84x64` frames (`render_pixel_frame`, `crates/tr-obs/src/pixels.rs`) across all four visual palettes (`MagRailSector9`, `CopperViaduct`, `FrostConduit`, `AmberYard`):

1. `extract_pixel_hog` computes spatial pyramid oriented gradient histograms independent of absolute RGB offsets.
2. `estimate_lane_optical_flow` and `sobel_edge_magnitude` measure inter-frame motion energy per lane column.
3. `detect_hough_rail_lines` tracks corridor rail symmetry without theme-specific color thresholds.
4. `extract_depth_contours` and `analyze_horizon_depth_bands` cluster foreground range discontinuities into discrete obstacle hypotheses (`LowHurdle`, `HighGantry`, `ExpressTram`, `FullPillar`).
5. `AlphaBetaPixelTracker` maintains velocity estimates across consecutive ticks; when minimum detection confidence falls below threshold, `PixelFrameAgent` triggers its conservative safety fallback policy.
