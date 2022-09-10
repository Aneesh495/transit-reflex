import { BroadcastFrame } from "../types.js";
import { DrawBoxFn } from "./instanced_props.js";

/** Renders ground contact shadow pads, speed-warp boundary lines, and lane gate indicators. */
export function drawDynamicCorridorLighting(
  frame: BroadcastFrame,
  timeSec: number,
  drawBox: DrawBoxFn,
): void {
  const p = frame.player_pos;
  const speedNorm = Math.max(0, Math.min(1, (frame.player_vel.z - 18) / 14));
  const railGlow = frame.lighting.rail_glow_rgb;

  // Runner soft ground shadow disk projected to floor elevation
  const heightFade = Math.max(0.2, 1.0 - p.y * 0.25);
  drawBox(
    { x: p.x, y: 0.012, z: p.z },
    { x: 0.72 * heightFade, y: 0.015, z: 0.72 * heightFade },
    [0.02, 0.03, 0.05],
    [0, 0, 0],
  );

  // Moving obstacle ground shadows + approaching speed ribbons
  for (const obs of frame.obstacles) {
    if (!obs.active || obs.bounds.max.z < p.z - 2 || obs.bounds.min.z > p.z + 70) {
      continue;
    }
    const cx = 0.5 * (obs.bounds.min.x + obs.bounds.max.x);
    const cz = 0.5 * (obs.bounds.min.z + obs.bounds.max.z);
    const sx = Math.max(0.4, obs.bounds.max.x - obs.bounds.min.x);
    const sz = Math.max(0.4, obs.bounds.max.z - obs.bounds.min.z);
    drawBox(
      { x: cx, y: 0.01, z: cz },
      { x: sx * 0.92, y: 0.01, z: sz * 0.96 },
      [0.02, 0.02, 0.03],
      [0, 0, 0],
    );
  }

  // High-speed edge energy bars gliding past outer viaduct parapets
  const stride = 14;
  const offset = (p.z + timeSec * speedNorm * 4) % stride;
  const startZ = Math.floor(p.z / stride) * stride - stride + offset;
  for (let z = startZ; z < p.z + 84; z += stride) {
    for (const sideX of [-3.78, 3.78]) {
      drawBox(
        { x: sideX, y: 0.68, z },
        { x: 0.06, y: 0.07, z: 1.6 + speedNorm * 2.2 },
        railGlow,
        [railGlow[0] * (0.25 + speedNorm * 0.45), railGlow[1] * (0.25 + speedNorm * 0.45), railGlow[2] * (0.25 + speedNorm * 0.45)],
      );
    }
  }
}
