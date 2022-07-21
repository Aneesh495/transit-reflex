import { BroadcastFrame } from "../types.js";

/** High-DPI Canvas2D longitudinal `(z, y)` side-profile radar plotting upcoming hazards and capsule height. */
export class TacticalRadarCanvas {
  private canvas: HTMLCanvasElement;
  private ctx: CanvasRenderingContext2D;

  constructor(canvas: HTMLCanvasElement) {
    this.canvas = canvas;
    const ctx = canvas.getContext("2d");
    if (!ctx) throw new Error("Canvas2D context unavailable for tactical radar");
    this.ctx = ctx;
  }

  public render(frame: BroadcastFrame): void {
    const { width, height } = this.canvas;
    const ctx = this.ctx;
    ctx.fillStyle = "#060c18";
    ctx.fillRect(0, 0, width, height);

    const zBase = frame.player_pos.z;
    const zSpan = 56.0;
    const yMax = 4.2;
    const toX = (z: number) => 22 + ((z - zBase) / zSpan) * (width - 30);
    const toY = (y: number) => height - 14 - (y / yMax) * (height - 22);

    // Horizon floor & clearance reference grid
    ctx.strokeStyle = "rgba(100, 150, 210, 0.25)";
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(0, toY(0));
    ctx.lineTo(width, toY(0));
    ctx.stroke();

    for (const gridY of [1.0, 2.0, 3.0]) {
      const py = toY(gridY);
      ctx.strokeStyle = "rgba(70, 100, 145, 0.16)";
      ctx.beginPath();
      ctx.moveTo(0, py);
      ctx.lineTo(width, py);
      ctx.stroke();
    }

    // Elevated surfaces / ramps
    for (const seg of frame.surfaces) {
      if (seg.z_end < zBase - 2 || seg.z_start > zBase + zSpan) continue;
      const x0 = toX(seg.z_start);
      const x1 = toX(seg.z_end);
      ctx.strokeStyle = seg.kind === "DeckGap" ? "#ef4444" : "#38bdf8";
      ctx.lineWidth = 2.5;
      ctx.beginPath();
      ctx.moveTo(x0, toY(seg.y_start));
      ctx.lineTo(x1, toY(seg.y_end));
      ctx.stroke();
    }

    // Upcoming obstacles (active lane highlighted brighter than adjacent lanes)
    for (const ob of frame.obstacles) {
      if (ob.bounds.max.z < zBase - 1 || ob.bounds.min.z > zBase + zSpan) continue;
      const x0 = toX(ob.bounds.min.z);
      const x1 = toX(ob.bounds.max.z);
      const yTop = toY(ob.bounds.max.y);
      const yBot = toY(ob.bounds.min.y);
      const sameLane = ob.lane === frame.target_lane;
      ctx.fillStyle = sameLane ? "rgba(249, 115, 22, 0.78)" : "rgba(148, 163, 184, 0.30)";
      ctx.fillRect(x0, yTop, Math.max(3, x1 - x0), Math.max(3, yBot - yTop));
    }

    // Coins in current corridor horizon
    for (const coin of frame.coins) {
      if (coin.pos.z < zBase || coin.pos.z > zBase + zSpan) continue;
      ctx.fillStyle = coin.lane === frame.target_lane ? "#facc15" : "rgba(250, 204, 21, 0.40)";
      ctx.beginPath();
      ctx.arc(toX(coin.pos.z), toY(coin.pos.y), 2.5, 0, Math.PI * 2);
      ctx.fill();
    }

    // Predicted trajectory polyline
    if (frame.decision && frame.decision.predicted_trajectory.length >= 2) {
      ctx.strokeStyle = frame.policy_mode === "survive-avoid-coins" ? "#f59e0b" : "#22d3ee";
      ctx.lineWidth = 1.8;
      ctx.beginPath();
      frame.decision.predicted_trajectory.forEach((pt, idx) => {
        const px = toX(pt.z);
        const py = toY(pt.y + 0.35);
        if (idx === 0) ctx.moveTo(px, py);
        else ctx.lineTo(px, py);
      });
      ctx.stroke();
    }

    // Runner capsule silhouette box at zBase
    const capH = frame.posture === "Rolling" ? 0.72 : 1.65;
    const ryTop = toY(frame.player_pos.y + capH);
    const ryBot = toY(frame.player_pos.y);
    ctx.strokeStyle = frame.alive ? "#34d399" : "#ef4444";
    ctx.lineWidth = 2;
    ctx.strokeRect(toX(zBase) - 4, ryTop, 8, Math.max(4, ryBot - ryTop));

    ctx.fillStyle = "#94a3b8";
    ctx.font = "10px monospace";
    ctx.fillText(`Z+${zSpan}m Side Profile (Lane ${frame.target_lane})`, 6, 11);
  }
}
