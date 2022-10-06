# ADR-005: Skin-Independent Pixel-Vision Rendering and Classical Decoder Pipeline

- Status: Accepted
- Date: 2026-12-06

## Context

Training or hardcoding pixel heuristics against specific biome colors (e.g., orange hazard barriers vs blue trams) causes brittle failure when visual themes change. Pixel-based endless-runner autonomy must generalize identically across distinct lighting palettes and track skins.

## Decision

`PixelVisionDecoder` (`crates/tr-obs/src/pixels.rs`) combines depth-discontinuity segmentation, 2D Sobel/luminance gradient energy, optical flow lane counters, alpha-beta Kalman tracking, Hough rail-line localization, and HOG pyramid features without hardcoding theme RGB constants. `PixelFrameAgent` consumes `84x64` frames under four distinct `ThemeVariant` skins (`MagRailSector9`, `CopperViaduct`, `FrostConduit`, `AmberYard`) and falls back conservatively when detector confidence drops.

## Consequences

1. Automated tests assert bit-identical hazard classifications and trajectory decisions across all four theme palettes.
2. The live Arena UI exposes the exact `84x64` rendered buffer, classification confidences, and fallback indicators for real-time inspection.
