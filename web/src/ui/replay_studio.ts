import { ReviewFrame } from "../types.js";

/** Renders a synchronized mini top-down schematic + clearance heatmap bar for scrubbed review frames. */
export function renderReviewMinimap(
  canvas: HTMLCanvasElement,
  frames: ReviewFrame[],
  selectedIdx: number,
): void {
  const ctx = canvas.getContext("2d");
  if (!ctx || frames.length === 0) return;

  const { width, height } = canvas;
  ctx.fillStyle = "#08101c";
  ctx.fillRect(0, 0, width, height);

  const n = frames.length;
  const barW = Math.max(1, width / n);
  for (let i = 0; i < n; i++) {
    const f = frames[i];
    const clr = Math.max(0, Math.min(2.0, f.min_obstacle_clearance_m));
    const h = Math.max(4, (clr / 2.0) * (height - 14));
    ctx.fillStyle = !f.alive ? "#ef4444" : clr < 0.25 ? "#f59e0b" : "#34d399";
    ctx.fillRect(i * barW, height - h, Math.max(1, barW - 0.5), h);
  }

  // Highlight selected scrub position
  const sx = (selectedIdx / Math.max(1, n - 1)) * (width - 2);
  ctx.strokeStyle = "#38bdf8";
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.moveTo(sx, 0);
  ctx.lineTo(sx, height);
  ctx.stroke();

  const cur = frames[selectedIdx];
  if (cur) {
    ctx.fillStyle = "#e2e8f0";
    ctx.font = "11px monospace";
    ctx.fillText(
      `T${cur.tick} ${cur.applied_action} clr=${cur.min_obstacle_clearance_m.toFixed(2)}m`,
      6,
      12,
    );
  }
}
