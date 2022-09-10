import { BroadcastFrame } from "../types.js";

/** Stereo spatial Doppler audio cue generator for fast oncoming trams and drones. */
export class SpatialDopplerMixer {
  private lastAlertTick = -100;
  private lastNearMissCount = 0;

  public updateFromFrame(
    ctx: AudioContext | null,
    muted: boolean,
    frame: BroadcastFrame,
  ): void {
    if (!ctx || muted || !frame.alive || frame.paused) {
      return;
    }

    if (frame.near_misses > this.lastNearMissCount) {
      this.lastNearMissCount = frame.near_misses;
      this.triggerNearMissStinger(ctx);
    } else if (frame.tick < this.lastAlertTick) {
      this.lastNearMissCount = frame.near_misses;
      this.lastAlertTick = frame.tick;
    }

    // Emit subtle stereo warning tick when a fast oncoming vehicle enters 14m window
    if (frame.tick - this.lastAlertTick >= 45) {
      for (const obs of frame.obstacles) {
        if (
          obs.active &&
          (obs.kind === "ExpressTram" || obs.kind === "SweepDrone") &&
          obs.bounds.min.z > frame.player_pos.z &&
          obs.bounds.min.z - frame.player_pos.z < 14.0
        ) {
          this.lastAlertTick = frame.tick;
          const pan = Math.max(-0.85, Math.min(0.85, (obs.lane - 1) * 0.75));
          this.triggerApproachPulse(ctx, pan);
          break;
        }
      }
    }
  }

  private triggerApproachPulse(ctx: AudioContext, panVal: number): void {
    const t = ctx.currentTime;
    const osc = ctx.createOscillator();
    const gain = ctx.createGain();
    const pan = ctx.createStereoPanner();
    osc.type = "sine";
    osc.frequency.setValueAtTime(340, t);
    osc.frequency.exponentialRampToValueAtTime(175, t + 0.14);
    gain.gain.setValueAtTime(0.025, t);
    gain.gain.exponentialRampToValueAtTime(0.0001, t + 0.15);
    pan.pan.setValueAtTime(panVal, t);
    osc.connect(gain);
    gain.connect(pan);
    pan.connect(ctx.destination);
    osc.start(t);
    osc.stop(t + 0.16);
  }

  private triggerNearMissStinger(ctx: AudioContext): void {
    const t = ctx.currentTime;
    const osc = ctx.createOscillator();
    const gain = ctx.createGain();
    osc.type = "triangle";
    osc.frequency.setValueAtTime(520, t);
    osc.frequency.exponentialRampToValueAtTime(780, t + 0.09);
    gain.gain.setValueAtTime(0.035, t);
    gain.gain.exponentialRampToValueAtTime(0.0001, t + 0.1);
    osc.connect(gain);
    gain.connect(ctx.destination);
    osc.start(t);
    osc.stop(t + 0.11);
  }
}
