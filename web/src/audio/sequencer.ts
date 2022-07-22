/** Speed-adaptive WebAudio pulse & harmonic arpeggio sequencer synced to forward rail speed. */
export class RailSequencer {
  private lastStepMs = 0;
  private stepIdx = 0;
  private scaleHz = [110, 130.81, 146.83, 164.81, 196.0, 220.0, 164.81, 146.83];

  public tick(
    ctx: AudioContext | null,
    muted: boolean,
    active: boolean,
    speedMps: number,
    nowMs: number,
  ): void {
    if (!ctx || muted || !active) return;
    const intervalMs = Math.max(130, 260 - Math.max(0, speedMps - 19) * 12);
    if (nowMs - this.lastStepMs < intervalMs) return;
    this.lastStepMs = nowMs;

    const noteHz = this.scaleHz[this.stepIdx % this.scaleHz.length];
    this.stepIdx += 1;
    const now = ctx.currentTime;
    const osc = ctx.createOscillator();
    const filter = ctx.createBiquadFilter();
    const gain = ctx.createGain();

    osc.type = "sawtooth";
    osc.frequency.setValueAtTime(noteHz, now);
    filter.type = "lowpass";
    filter.frequency.setValueAtTime(420 + Math.max(0, speedMps - 18) * 60, now);

    gain.gain.setValueAtTime(0.012, now);
    gain.gain.exponentialRampToValueAtTime(0.0001, now + 0.11);

    osc.connect(filter);
    filter.connect(gain);
    gain.connect(ctx.destination);
    osc.start(now);
    osc.stop(now + 0.12);
  }
}
