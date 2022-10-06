# ADR-011: Browser WebGL2 + WebAudio Studio Architecture Without Heavy UI Frameworks

- Status: Accepted
- Date: 2026-12-06

## Context

Heavy frontend SPA frameworks obscure WebGL2 frame timing, add bundler complexity, and hinder crisp 60 FPS procedural rendering of corridor tracks, HUD radar, collision scrubbing minimaps, and procedural sound synthesis.

## Decision

`web/src/` uses modular TypeScript bundled through `esbuild` into a static bundle served from `web/dist/` and embedded in `tr-server`. It pairs custom WebGL2 shaders (`shaders.ts`, `sky_dome.ts`, `pbr_materials.ts`, `particles.ts`, `overlays3d.ts`, `camera_rig.ts`, `scenery_meshes.ts`, `instanced_props.ts`) with Canvas2D radar/charts/minimap (`hud_canvas2d.ts`, `charts.ts`, `replay_studio.ts`) and WebAudio synthesis (`synth.ts`, `foley_dsp.ts`, `sequencer.ts`). Keyboard hotkey `G` toggles agent control cleanly while keeping `Tab` / `Shift+Tab` free for browser focus traversal.

## Consequences

1. Deterministic sub-millisecond frontend build via `tsc --noEmit && node build.mjs`.
2. Zero external CDN runtime asset dependencies during offline verification.
3. Accessible keyboard navigation verified directly by Node VM unit tests (`keyboard.test.mjs`).
