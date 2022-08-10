import { TransitClient } from "../net/client.js";
import { BroadcastFrame, ReviewFrame } from "../types.js";
import { renderReviewMinimap } from "./replay_studio.js";
import { RollingTraceExporter } from "./telemetry_export.js";

/** Wires inspector tabs: Route Comparator, Pixel-Vision Preview, Collision Review, and Checkpoints. */
export class InspectorPanels {
  private client: TransitClient;
  private reviewFrames: ReviewFrame[] = [];
  private traceExporter = new RollingTraceExporter(3600);

  private elCompareOut = document.getElementById("compare-output")!;
  private elVisionMetrics = document.getElementById("vision-metrics")!;
  private elPixelCanvas = document.getElementById("pixel-preview") as HTMLCanvasElement;
  private elReviewSlider = document.getElementById("review-slider") as HTMLInputElement;
  private elReviewLabel = document.getElementById("review-frame-label")!;
  private elReviewOut = document.getElementById("review-output")!;
  private elCpStatus = document.getElementById("checkpoint-status")!;

  constructor(client: TransitClient, getLatestFrame: () => BroadcastFrame | null) {
    this.client = client;

    // Tab switching
    const tabBtns = document.querySelectorAll<HTMLButtonElement>(".tab-btn");
    const panels = document.querySelectorAll<HTMLElement>(".tab-panel");
    tabBtns.forEach((btn) => {
      btn.addEventListener("click", () => {
        const target = btn.dataset.tab!;
        tabBtns.forEach((b) => b.classList.toggle("active", b === btn));
        panels.forEach((p) => p.classList.toggle("active", p.id === target));
      });
    });

    // Route Compare button
    document.getElementById("btn-run-compare")?.addEventListener("click", async () => {
      const f = getLatestFrame();
      const seed = f ? f.seed : 20261206;
      const stratum = f ? f.stratum.toLowerCase().replace("dualfeasible", "dual-feasible") : "dual-feasible";
      this.elCompareOut.textContent = "Running Collect vs Avoid comparison...";
      try {
        const rep = await this.client.fetchCompare(seed, stratum, 6);
        this.elCompareOut.textContent = [
          `Seed: ${rep.seed} (${rep.chunks} chunks)`,
          `Collect Survived: ${rep.collect_survived} | Coins: ${rep.collect_coins} | Min Slack: ${rep.collect_min_slack_secs.toFixed(4)}s`,
          `Avoid   Survived: ${rep.avoid_survived} | Coins: ${rep.avoid_coins} | Min Slack: ${rep.avoid_min_slack_secs.toFixed(4)}s`,
          `Divergence Ticks (${rep.divergence_ticks.length}): ${rep.divergence_ticks.slice(0, 12).join(", ")}`,
          `Avoid Conflicts Detected: ${rep.avoid_conflicts_detected}`,
        ].join("\n");
      } catch (err) {
        this.elCompareOut.textContent = `Compare error: ${String(err)}`;
      }
    });

    // Pixel Vision refresh
    document.getElementById("btn-refresh-pixel")?.addEventListener("click", () => {
      void this.refreshPixelPreview();
    });

    // Collision Review fetch & scrub
    const loadReview = async () => {
      try {
        const res = await this.client.fetchReview();
        this.reviewFrames = res.frames;
        if (this.reviewFrames.length === 0) {
          this.elReviewOut.textContent = "Buffer empty.";
          return;
        }
        this.elReviewSlider.min = "0";
        this.elReviewSlider.max = String(this.reviewFrames.length - 1);
        this.elReviewSlider.value = String(this.reviewFrames.length - 1);
        this.renderReviewFrame(this.reviewFrames.length - 1);
      } catch (err) {
        this.elReviewOut.textContent = `Review fetch error: ${String(err)}`;
      }
    };
    document.getElementById("btn-load-review")?.addEventListener("click", () => void loadReview());
    document.getElementById("btn-crash-review")?.addEventListener("click", () => {
      document.querySelector<HTMLButtonElement>('[data-tab="tab-review"]')?.click();
      void loadReview();
    });
    this.elReviewSlider.addEventListener("input", () => {
      const idx = Number(this.elReviewSlider.value);
      this.renderReviewFrame(idx);
    });

    // Checkpoint Export / Restore & Replay Export
    document.getElementById("btn-export-cp")?.addEventListener("click", () => {
      window.location.href = "/api/checkpoint/export";
      this.elCpStatus.textContent = "Downloaded atomic verified checkpoint.";
    });
    document.getElementById("btn-export-replay")?.addEventListener("click", () => {
      window.location.href = "/api/replay/export";
      this.elCpStatus.textContent = "Downloaded full replay bundle.";
    });
    document.getElementById("btn-export-server-csv")?.addEventListener("click", () => {
      window.location.href = "/api/session/trace.csv";
      this.elCpStatus.textContent = "Downloaded server session telemetry CSV.";
    });
    document.getElementById("btn-export-server-jsonl")?.addEventListener("click", () => {
      window.location.href = "/api/session/trace";
      this.elCpStatus.textContent = "Downloaded server session telemetry JSONL.";
    });
    document.getElementById("btn-export-local-trace")?.addEventListener("click", () => {
      const f = getLatestFrame();
      if (f) this.traceExporter.pushFrame(f);
      const blob = new Blob([this.traceExporter.toCsv()], { type: "text/csv" });
      const url = URL.createObjectURL(blob);
      const a = document.createElement("a");
      a.href = url;
      a.download = "transit_reflex_client_trace.csv";
      a.click();
      URL.revokeObjectURL(url);
      this.elCpStatus.textContent = this.traceExporter.summaryLine();
    });
    const cpInput = document.getElementById("inp-import-cp") as HTMLInputElement;
    cpInput.addEventListener("change", async () => {
      const file = cpInput.files?.[0];
      if (!file) return;
      try {
        const text = await file.text();
        const restored = await this.client.restoreCheckpoint(text);
        this.elCpStatus.textContent = `Restored exact tick ${restored.tick} (hash ${restored.state_hash.slice(0, 12)})`;
      } catch (err) {
        this.elCpStatus.textContent = `Checkpoint restore rejected: ${String(err)}`;
      } finally {
        cpInput.value = "";
      }
    });
  }

  public async refreshPixelPreview(): Promise<void> {
    try {
      const data = await this.client.fetchPixelPreview();
      const ctx = this.elPixelCanvas.getContext("2d");
      if (ctx) {
        const raw = Uint8Array.from(atob(data.rgb_base64), (c) => c.charCodeAt(0));
        const img = ctx.createImageData(data.width, data.height);
        for (let i = 0; i < data.width * data.height; i++) {
          img.data[i * 4] = raw[i * 3];
          img.data[i * 4 + 1] = raw[i * 3 + 1];
          img.data[i * 4 + 2] = raw[i * 3 + 2];
          img.data[i * 4 + 3] = 255;
        }
        const tmp = document.createElement("canvas");
        tmp.width = data.width;
        tmp.height = data.height;
        tmp.getContext("2d")!.putImageData(img, 0, 0);
        ctx.imageSmoothingEnabled = false;
        ctx.clearRect(0, 0, this.elPixelCanvas.width, this.elPixelCanvas.height);
        ctx.drawImage(tmp, 0, 0, this.elPixelCanvas.width, this.elPixelCanvas.height);
      }

      if (data.summary) {
        const lines = [
          `Tick: ${data.tick} | Theme: ${data.theme}`,
          `Min Confidence: ${data.summary.min_confidence.toFixed(2)} | Fallback: ${data.summary.fallback_triggered}`,
          ...data.summary.detections.map(
            (d) =>
              `Lane ${d.lane}: ${d.estimated_kind} @ ${d.estimated_distance_m.toFixed(1)}m (cls ${d.class_confidence.toFixed(2)}, occ ${d.occlusion_confidence.toFixed(2)})`,
          ),
        ];
        this.elVisionMetrics.textContent = lines.join("\n");
      } else {
        this.elVisionMetrics.textContent = `Tick: ${data.tick} | Theme: ${data.theme}\nEnable Pixel-Vision Controller to see live decoder detections.`;
      }
    } catch (err) {
      this.elVisionMetrics.textContent = `Snapshot error: ${String(err)}`;
    }
  }

  private renderReviewFrame(idx: number): void {
    const f = this.reviewFrames[idx];
    if (!f) return;
    this.elReviewLabel.textContent = `Tick ${f.tick} (${idx + 1}/${this.reviewFrames.length})`;
    const minimap = document.getElementById("review-minimap") as HTMLCanvasElement | null;
    if (minimap) {
      renderReviewMinimap(minimap, this.reviewFrames, idx);
    }
    this.elReviewOut.textContent = [
      `Tick: ${f.tick} | Sim: ${f.sim_secs.toFixed(3)}s | Alive: ${f.alive}`,
      `Pos: (${f.player_pos.x.toFixed(2)}, ${f.player_pos.y.toFixed(2)}, ${f.player_pos.z.toFixed(2)})`,
      `Vel: (${f.player_vel.x.toFixed(2)}, ${f.player_vel.y.toFixed(2)}, ${f.player_vel.z.toFixed(2)})`,
      `Lane: ${f.current_lane} -> ${f.target_lane} | Posture: ${f.posture}`,
      `Applied Action: ${f.applied_action}`,
      `Min Obstacle Clearance: ${f.min_obstacle_clearance_m.toFixed(3)} m`,
      `Coins: ${f.coins_collected} | Near Misses: ${f.near_misses}`,
      `Hash: ${f.state_hash.slice(0, 16)}`,
    ].join("\n");
  }
}
