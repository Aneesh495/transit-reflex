import { BroadcastFrame } from "../types.js";
import { DrawBoxFn } from "./scenery_meshes.js";

/** Renders flanking viaduct industrial skyline towers, monorail truss piers, and signal masts. */
export function drawProceduralCityscape(
  frame: BroadcastFrame,
  timeSec: number,
  drawBox: DrawBoxFn,
): void {
  const z0 = Math.floor(frame.player_pos.z / 32) * 32 - 16;
  const viaductCol = frame.lighting.viaduct_rgb;
  const railGlow = frame.lighting.rail_glow_rgb;

  for (let bz = z0; bz < z0 + 132; bz += 32) {
    // Structural bridge support piers beneath track bed
    for (const px of [-3.4, 3.4]) {
      drawBox(
        { x: px, y: -3.2, z: bz },
        { x: 0.72, y: 6.0, z: 0.85 },
        [viaductCol[0] * 0.72, viaductCol[1] * 0.72, viaductCol[2] * 0.72],
        [0, 0, 0],
      );
    }

    // Parallax city skyline silhouettes flanking left/right embankments
    const seed = Math.abs(Math.floor(bz / 32)) * 17;
    for (const side of [-1, 1]) {
      const h = 10.0 + ((seed + (side > 0 ? 5 : 2)) % 5) * 4.2;
      const xTower = side * (12.5 + ((seed % 3) * 2.8));
      drawBox(
        { x: xTower, y: h * 0.5 - 4.0, z: bz + 8.0 },
        { x: 4.8, y: h, z: 6.2 },
        [viaductCol[0] * 0.55, viaductCol[1] * 0.58, viaductCol[2] * 0.65],
        [railGlow[0] * 0.08, railGlow[1] * 0.08, railGlow[2] * 0.12],
      );
      // Beacon aircraft warning light on spire top
      const pulse = 0.5 + 0.5 * Math.sin(timeSec * 3.5 + bz * 0.1);
      drawBox(
        { x: xTower, y: h - 3.7, z: bz + 8.0 },
        { x: 0.45, y: 0.45, z: 0.45 },
        [railGlow[0], railGlow[1], railGlow[2]],
        [railGlow[0] * pulse, railGlow[1] * pulse, railGlow[2] * pulse],
      );
    }

    // Overhead signal semaphore light bar every 32m
    const sigCol: [number, number, number] = frame.alive
      ? [0.18, 0.92, 0.65]
      : [0.95, 0.22, 0.22];
    drawBox({ x: 0, y: 4.65, z: bz }, { x: 1.4, y: 0.22, z: 0.24 }, sigCol, sigCol);
  }
}
