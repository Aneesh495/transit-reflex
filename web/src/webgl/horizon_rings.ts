import { BroadcastFrame } from "../types.js";
import { DrawBoxFn } from "./instanced_props.js";

/** Renders luminous overhead clearance portal arches scaled subtly by tunnel speed. */
export function drawTunnelSpeedRings(
  frame: BroadcastFrame,
  timeSec: number,
  drawBox: DrawBoxFn,
): void {
  const pz = frame.player_pos.z;
  const speedNorm = Math.max(0, Math.min(1, (frame.player_vel.z - 18) / 14));
  const spacing = 36;
  const startZ = Math.floor(pz / spacing) * spacing + spacing * 0.5;
  const glow = frame.lighting.rail_glow_rgb;
  const pulse = 0.35 + 0.35 * Math.sin(timeSec * 3.8);

  for (let z = startZ; z < pz + 108; z += spacing) {
    const em: [number, number, number] = [
      glow[0] * (pulse + speedNorm * 0.3),
      glow[1] * (pulse + speedNorm * 0.3),
      glow[2] * (pulse + speedNorm * 0.3),
    ];
    drawBox({ x: 0, y: 4.95, z }, { x: 8.8, y: 0.14, z: 0.2 }, [0.22, 0.25, 0.34], em);
    drawBox({ x: -4.4, y: 2.5, z }, { x: 0.16, y: 5.0, z: 0.2 }, [0.2, 0.22, 0.28], em);
    drawBox({ x: 4.4, y: 2.5, z }, { x: 0.16, y: 5.0, z: 0.2 }, [0.2, 0.22, 0.28], em);
  }
}
