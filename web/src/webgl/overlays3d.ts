import { BroadcastFrame } from "../types.js";

export type DrawLinesFn = (
  coords: number[],
  color: [number, number, number, number],
  mode: number,
) => void;

const LANE_X = [-2.5, 0.0, 2.5];

/** Draws 3D runner bounding capsule ribs, arrival-window danger gates, and coin-conflict markers. */
export function drawExtended3dOverlays(
  frame: BroadcastFrame,
  drawLines: DrawLinesFn,
  glLinesMode: number,
): void {
  const p = frame.player_pos;
  const h = frame.posture === "Rolling" ? 0.72 : 1.65;
  const r = 0.35;

  // 1. Wireframe silhouette around Kestrel-04 collision capsule bounds
  const capsuleVerts: number[] = [];
  const segs = 12;
  for (const yOff of [0.04, h]) {
    for (let i = 0; i < segs; i++) {
      const a0 = (i / segs) * Math.PI * 2;
      const a1 = ((i + 1) / segs) * Math.PI * 2;
      capsuleVerts.push(
        p.x + Math.cos(a0) * r,
        p.y + yOff,
        p.z + Math.sin(a0) * r,
        p.x + Math.cos(a1) * r,
        p.y + yOff,
        p.z + Math.sin(a1) * r,
      );
    }
  }
  for (let i = 0; i < 4; i++) {
    const a = (i / 4) * Math.PI * 2;
    capsuleVerts.push(
      p.x + Math.cos(a) * r,
      p.y + 0.04,
      p.z + Math.sin(a) * r,
      p.x + Math.cos(a) * r,
      p.y + h,
      p.z + Math.sin(a) * r,
    );
  }
  const capCol: [number, number, number, number] = frame.alive
    ? [0.22, 0.96, 0.72, 0.55]
    : [1.0, 0.25, 0.25, 0.85];
  drawLines(capsuleVerts, capCol, glLinesMode);

  // 2. Arrival-horizon warning gates along upcoming obstacle faces
  const gateVerts: number[] = [];
  for (const ob of frame.obstacles) {
    const dz = ob.bounds.min.z - p.z;
    if (dz < 1.0 || dz > 38.0) continue;
    const lx = LANE_X[ob.lane] ?? 0;
    const zGate = ob.bounds.min.z - 0.35;
    gateVerts.push(
      lx - 0.95, 0.05, zGate, lx - 0.95, 2.35, zGate,
      lx + 0.95, 0.05, zGate, lx + 0.95, 2.35, zGate,
      lx - 0.95, 2.35, zGate, lx + 0.95, 2.35, zGate,
    );
  }
  if (gateVerts.length > 0) {
    drawLines(gateVerts, [0.98, 0.38, 0.24, 0.52], glLinesMode);
  }

  // 3. Highlight dual-conflict warning beacon above trajectory if coin avoidance conflict detected
  if (frame.decision?.coin_conflict_detected) {
    drawLines(
      [
        p.x - 0.5, p.y + h + 0.45, p.z + 1.5, p.x + 0.5, p.y + h + 0.45, p.z + 1.5,
        p.x, p.y + h + 0.20, p.z + 1.5, p.x, p.y + h + 0.70, p.z + 1.5,
      ],
      [1.0, 0.65, 0.12, 0.95],
      glLinesMode,
    );
  }
}
