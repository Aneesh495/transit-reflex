import type { ReviewFrame } from "../types.js";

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
  if (width < 1 || height < 1) return;
  const columns = Math.min(n, width);
  const barW = width / columns;
  for (let i = 0; i < columns; i++) {
    // A pixel can cover several frames. Keep the worst clearance and any
    // crash in that bin, rather than letting a later safe frame hide it.
    const first = Math.floor(i * n / columns);
    const end = Math.floor((i + 1) * n / columns);
    let clearance = 2;
    let alive = true;
    for (let j = first; j < end; j++) {
      clearance = Math.min(clearance, Math.max(0, frames[j].min_obstacle_clearance_m));
      alive &&= frames[j].alive;
    }
    const h = Math.max(4, (clearance / 2) * (height - 14));
    ctx.fillStyle = !alive ? "#ef4444" : clearance < 0.25 ? "#f59e0b" : "#34d399";
    ctx.fillRect(i * barW, height - h, Math.max(1, barW - 0.5), h);
  }

  // The marker uses the same bin boundaries as the bars.
  const selected = Math.min(n - 1, Math.max(0, selectedIdx));
  const column = Math.ceil((selected + 1) * columns / n) - 1;
  const sx = (column + 0.5) * barW;
  ctx.strokeStyle = "#38bdf8";
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.moveTo(sx, 0);
  ctx.lineTo(sx, height);
  ctx.stroke();

  const cur = frames[selected];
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
