import { BroadcastFrame } from "../types.js";
import { TacticalRadarCanvas } from "../webgl/hud_canvas2d.js";
import { ClientLatencyTracker } from "./latency_meter.js";
import { TrajectoryStabilitySummary } from "./trajectory_inspector.js";

/** Real-time scrolling multi-trace canvas plotting Speed, Safety Slack, Clearance, and Render FPS. */
export class TelemetryChartPanel {
  private canvas: HTMLCanvasElement;
  private ctx: CanvasRenderingContext2D;
  private radar: TacticalRadarCanvas | null = null;
  private stabilitySummary = new TrajectoryStabilitySummary();
  private latencyTracker = new ClientLatencyTracker();
  private speedHist: number[] = [];
  private slackHist: number[] = [];
  private fpsHist: number[] = [];
  private maxLen = 120;

  constructor(canvas: HTMLCanvasElement) {
    this.canvas = canvas;
    const ctx = canvas.getContext("2d");
    if (!ctx) throw new Error("2D context unavailable for telemetry chart");
    this.ctx = ctx;
    const radarEl = document.getElementById("tactical-radar") as HTMLCanvasElement | null;
    if (radarEl) {
      this.radar = new TacticalRadarCanvas(radarEl);
    }
  }

  public pushFrame(frame: BroadcastFrame, renderFps: number): void {
    this.radar?.render(frame);
    this.stabilitySummary.ingest(frame);
    this.latencyTracker.sample(performance.now());
    this.speedHist.push(frame.player_vel.z);
    const slackMs = frame.decision ? frame.decision.safe_action_slack_secs * 1000.0 : 0.0;
    this.slackHist.push(Math.min(1000.0, slackMs));
    this.fpsHist.push(Math.min(120.0, renderFps));

    if (this.speedHist.length > this.maxLen) this.speedHist.shift();
    if (this.slackHist.length > this.maxLen) this.slackHist.shift();
    if (this.fpsHist.length > this.maxLen) this.fpsHist.shift();
    this.draw();
  }

  private drawSeries(vals: number[], minV: number, maxV: number, color: string): void {
    if (vals.length < 2) return;
    const { width, height } = this.canvas;
    const ctx = this.ctx;
    ctx.strokeStyle = color;
    ctx.lineWidth = 1.8;
    ctx.beginPath();
    for (let i = 0; i < vals.length; i++) {
      const x = (i / (this.maxLen - 1)) * width;
      const norm = (vals[i] - minV) / Math.max(1e-6, maxV - minV);
      const y = height - 8 - Math.max(0, Math.min(1, norm)) * (height - 18);
      if (i === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    }
    ctx.stroke();
  }

  private draw(): void {
    const { width, height } = this.canvas;
    const ctx = this.ctx;
    ctx.fillStyle = "#080f1c";
    ctx.fillRect(0, 0, width, height);

    ctx.strokeStyle = "rgba(86, 128, 178, 0.20)";
    ctx.lineWidth = 1;
    for (let i = 1; i <= 3; i++) {
      const y = (height * i) / 4;
      ctx.beginPath();
      ctx.moveTo(0, y);
      ctx.lineTo(width, y);
      ctx.stroke();
    }

    this.drawSeries(this.speedHist, 16, 32, "#38bdf8");
    this.drawSeries(this.slackHist, 0, 900, "#34d399");
    this.drawSeries(this.fpsHist, 0, 100, "#fbbf24");

    ctx.font = "11px monospace";
    const lastSpd = this.speedHist[this.speedHist.length - 1] ?? 0;
    const lastSlk = this.slackHist[this.slackHist.length - 1] ?? 0;
    const lastFps = this.fpsHist[this.fpsHist.length - 1] ?? 60;
    ctx.fillStyle = "#38bdf8";
    ctx.fillText(`v=${lastSpd.toFixed(1)}m/s`, 6, 13);
    ctx.fillStyle = "#34d399";
    ctx.fillText(`slack=${lastSlk.toFixed(0)}ms`, 96, 13);
    ctx.fillStyle = "#fbbf24";
    ctx.fillText(`fps=${lastFps.toFixed(0)}`, 196, 13);
  }
}
