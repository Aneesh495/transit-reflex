import { BroadcastFrame } from "../types.js";
import { DrawBoxFn } from "./instanced_props.js";

/** Draws safety ribbon envelope markers ahead of active corridor trajectory. */
export function drawCorridorSafetyEnvelope(
  frame: BroadcastFrame,
  drawBox: DrawBoxFn,
): void {
  const traj = frame.decision?.predicted_trajectory;
  if (!traj || traj.length < 2) return;

  const slack = frame.decision?.safe_action_slack_secs ?? 0.5;
  const rgb: [number, number, number] =
    slack >= 0.35 ? [0.18, 0.92, 0.54] : slack >= 0.12 ? [0.98, 0.72, 0.2] : [0.95, 0.24, 0.24];

  for (let i = 0; i < traj.length; i += 2) {
    const pt = traj[i];
    drawBox(
      { x: pt.x, y: pt.y + 0.06, z: pt.z },
      { x: 0.42, y: 0.04, z: 0.42 },
      rgb,
      [rgb[0] * 0.45, rgb[1] * 0.45, rgb[2] * 0.45],
    );
  }
}
