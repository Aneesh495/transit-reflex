import { BroadcastFrame } from "../types.js";

/** Extended WebAudio synthesizer adding stereo Doppler whoosh for oncoming trams and footstep cadence. */
export class FoleyDspProcessor {
  private lastStrideBin = -1;
  private lastWhooshTick = -100;

  public updateFromFrame(
    ctx: AudioContext | null,
    muted: boolean,
    frame: BroadcastFrame,
  ): void {
    if (!ctx || muted || !frame.alive || frame.paused) return;

    // 1. Cadence footstep tick synchronized with runner_pose.stride_phase_rad when grounded
    if (frame.posture === "Standing") {
      const bin = Math.floor(frame.runner_pose.stride_phase_rad / Math.PI);
      if (bin !== this.lastStrideBin) {
        this.lastStrideBin = bin;
        this.triggerClick(ctx, 115 + (bin % 2) * 18, 0.018);
      }
    }

    // 2. Stereo-panned approaching ExpressTram / SweepDrone Doppler warning pulse
    if (frame.tick - this.lastWhooshTick >= 45) {
      for (const ob of frame.obstacles) {
        if (ob.kind !== "ExpressTram" && ob.kind !== "SweepDrone") continue;
        const dz = ob.bounds.min.z - frame.player_pos.z;
        if (dz > 2.0 && dz < 14.0) {
          this.lastWhooshTick = frame.tick;
          const pan = Math.max(-0.85, Math.min(0.85, (ob.lane - 1) * 0.65));
          this.triggerDopplerSweep(ctx, pan);
          break;
        }
      }
    }
  }

  private triggerClick(ctx: AudioContext, freq: number, vol: number): void {
    const now = ctx.currentTime;
    const osc = ctx.createOscillator();
    const gain = ctx.createGain();
    osc.type = "triangle";
    osc.frequency.setValueAtTime(freq, now);
    osc.frequency.exponentialRampToValueAtTime(55, now + 0.035);
    gain.gain.setValueAtTime(vol, now);
    gain.gain.exponentialRampToValueAtTime(0.0001, now + 0.035);
    osc.connect(gain);
    gain.connect(ctx.destination);
    osc.start(now);
    osc.stop(now + 0.04);
  }

  private triggerDopplerSweep(ctx: AudioContext, panVal: number): void {
    const now = ctx.currentTime;
    const osc = ctx.createOscillator();
    const gain = ctx.createGain();
    const pan = ctx.createStereoPanner();
    osc.type = "sawtooth";
    osc.frequency.setValueAtTime(190, now);
    osc.frequency.exponentialRampToValueAtTime(88, now + 0.18);
    gain.gain.setValueAtTime(0.025, now);
    gain.gain.exponentialRampToValueAtTime(0.0001, now + 0.19);
    pan.pan.setValueAtTime(panVal, now);
    osc.connect(gain);
    gain.connect(pan);
    pan.connect(ctx.destination);
    osc.start(now);
    osc.stop(now + 0.20);
  }
}
