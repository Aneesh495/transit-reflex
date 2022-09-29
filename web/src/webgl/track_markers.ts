import { BroadcastFrame } from "../types.js";
import { DrawBoxFn } from "./instanced_props.js";

/** Renders distance milestone bar markers every 50 meters along outer rails. */
export function drawDistanceMilestones(
  frame: BroadcastFrame,
  drawBox: DrawBoxFn,
): void {
  const pz = frame.player_pos.z;
  const step = 50;
  const start = Math.floor(pz / step) * step;
  const glow = frame.lighting.rail_glow_rgb;

  for (let z = start; z < pz + 110; z += step) {
    if (z <= 0) continue;
    drawBox(
      { x: 0, y: 0.018, z },
      { x: 7.2, y: 0.025, z: 0.35 },
      [0.85, 0.88, 0.94],
      [glow[0] * 0.4, glow[1] * 0.4, glow[2] * 0.4],
    );
  }
}
