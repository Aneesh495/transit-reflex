import { BroadcastFrame } from "../types.js";
import { FoleyDspProcessor } from "./foley_dsp.js";
import { RailSequencer } from "./sequencer.js";
import { SpatialDopplerMixer } from "./spatial_mix.js";

/** Procedural Web Audio API synthesizer for Transit Reflex sound feedback. */
export class SoundEngine {
  private ctx: AudioContext | null = null;
  private railOsc: OscillatorNode | null = null;
  private railGain: GainNode | null = null;
  private foley = new FoleyDspProcessor();
  private sequencer = new RailSequencer();
  private doppler = new SpatialDopplerMixer();
  private muted = false;

  public setMuted(m: boolean): void {
    this.muted = m;
    if (this.railGain && this.ctx) {
      this.railGain.gain.setTargetAtTime(m ? 0.0 : 0.025, this.ctx.currentTime, 0.05);
    }
  }

  public isMuted(): boolean {
    return this.muted;
  }

  public ensureStarted(): void {
    if (this.ctx) {
      if (this.ctx.state === "suspended") {
        void this.ctx.resume();
      }
      return;
    }
    const AudioCtor = window.AudioContext || (window as unknown as { webkitAudioContext: typeof AudioContext }).webkitAudioContext;
    if (!AudioCtor) return;

    this.ctx = new AudioCtor();
    this.railOsc = this.ctx.createOscillator();
    this.railGain = this.ctx.createGain();
    this.railOsc.type = "triangle";
    this.railOsc.frequency.value = 92;
    this.railGain.gain.value = this.muted ? 0.0 : 0.025;
    this.railOsc.connect(this.railGain);
    this.railGain.connect(this.ctx.destination);
    this.railOsc.start();
  }

  public updateRailHum(speedMps: number, active: boolean): void {
    if (!this.ctx || !this.railOsc || !this.railGain) return;
    const freq = 75 + Math.max(0, speedMps - 18) * 4.5;
    this.railOsc.frequency.setTargetAtTime(freq, this.ctx.currentTime, 0.05);
    const targetGain = !this.muted && active ? 0.025 : 0.0;
    this.railGain.gain.setTargetAtTime(targetGain, this.ctx.currentTime, 0.05);
  }

  public updateSpatialFoley(frame: BroadcastFrame): void {
    this.foley.updateFromFrame(this.ctx, this.muted, frame);
    this.doppler.updateFromFrame(this.ctx, this.muted, frame);
    this.sequencer.tick(
      this.ctx,
      this.muted,
      frame.alive && !frame.paused,
      frame.player_vel.z,
      performance.now(),
    );
  }

  public playLaneShift(): void {
    this.tone(240, 420, 0.08, "sine", 0.06);
  }

  public playJump(): void {
    this.tone(220, 620, 0.14, "triangle", 0.08);
  }

  public playRoll(): void {
    this.tone(310, 130, 0.12, "sawtooth", 0.05);
  }

  public playCoin(): void {
    this.tone(740, 1180, 0.09, "sine", 0.09);
  }

  public playNearMiss(): void {
    this.tone(520, 390, 0.11, "square", 0.035);
  }

  public playCrash(): void {
    this.tone(140, 38, 0.35, "sawtooth", 0.16);
  }

  private tone(
    fStart: number,
    fEnd: number,
    dur: number,
    type: OscillatorType,
    vol: number,
  ): void {
    if (this.muted || !this.ctx) return;
    const now = this.ctx.currentTime;
    const osc = this.ctx.createOscillator();
    const gain = this.ctx.createGain();
    osc.type = type;
    osc.frequency.setValueAtTime(fStart, now);
    osc.frequency.exponentialRampToValueAtTime(Math.max(20, fEnd), now + dur);
    gain.gain.setValueAtTime(vol, now);
    gain.gain.exponentialRampToValueAtTime(0.0001, now + dur);
    osc.connect(gain);
    gain.connect(this.ctx.destination);
    osc.start(now);
    osc.stop(now + dur + 0.01);
  }
}
