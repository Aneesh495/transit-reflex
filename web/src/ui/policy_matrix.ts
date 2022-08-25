/** Diagnostic matrix widget displaying detailed server health telemetry inside #tab-diagnostics. */
export class HealthDiagnosticsView {
  private outEl: HTMLElement | null;

  constructor(outputElementId: string) {
    this.outEl = document.getElementById(outputElementId);
  }

  public async loadDetailedHealth(): Promise<void> {
    if (!this.outEl) return;
    this.outEl.textContent = "Fetching subsystem cadence & buffer saturation metrics...";
    try {
      const r = await fetch("/api/health/detail");
      if (!r.ok) throw new Error(`HTTP ${r.status}`);
      const d = await r.json();
      this.outEl.textContent = [
        `Status: ${d.status} | Source: ${d.source_sha}`,
        `Tick: ${d.tick} | Alive: ${d.alive} | Paused: ${d.paused}`,
        `FPS Smoothed: ${Number(d.fps_smoothed).toFixed(1)} Hz | Speed Ratio: ${Number(d.speed_ratio).toFixed(3)}x`,
        `Sim: ${Number(d.sim_duration_secs).toFixed(1)}s | Wall: ${Number(d.real_elapsed_secs).toFixed(1)}s`,
        `Review Buffer: ${d.review_buffer_fill}/${d.review_buffer_capacity} | Trace Recorder: ${d.trace_recorder_fill}/${d.trace_recorder_capacity}`,
        `Latency: ${d.latency_ticks_configured} ticks | Restarts: ${d.resets_count} | Deaths: ${d.deaths_count} | Restores: ${d.restores_count}`,
      ].join("\n");
    } catch (err) {
      this.outEl.textContent = `Detailed health error: ${String(err)}`;
    }
  }
}
