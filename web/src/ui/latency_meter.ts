/** Exponentially smoothed client-side frame interval and WebSocket jitter tracker. */
export class ClientLatencyTracker {
  private lastStampMs = 0;
  private emaDtMs = 16.67;
  private maxJitterMs = 0;

  public sample(nowMs: number): void {
    if (this.lastStampMs > 0) {
      const dt = nowMs - this.lastStampMs;
      if (dt > 0 && dt < 500) {
        this.emaDtMs = this.emaDtMs * 0.9 + dt * 0.1;
        const j = Math.abs(dt - 16.67);
        if (j > this.maxJitterMs) {
          this.maxJitterMs = j;
        }
      }
    }
    this.lastStampMs = nowMs;
  }

  public summary(): string {
    return `Frame dt ${this.emaDtMs.toFixed(1)}ms | Peak jitter ${this.maxJitterMs.toFixed(1)}ms`;
  }
}
