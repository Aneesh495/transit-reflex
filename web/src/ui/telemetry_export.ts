import { BroadcastFrame } from "../types.js";

export interface TelemetrySampleRow {
  tick: number;
  sim_secs: number;
  distance_m: number;
  speed_mps: number;
  lane: number;
  posture: string;
  coins: number;
  near_misses: number;
  slack_secs: number;
  clearance_m: number;
  alive: boolean;
  state_hash: string;
}

/** Rolling telemetry buffer enabling live CSV/JSON trace downloads directly from the inspector UI. */
export class RollingTraceExporter {
  private rows: TelemetrySampleRow[] = [];
  private readonly capacity: number;
  private lastTick = -1;

  constructor(capacity = 3600) {
    this.capacity = Math.max(60, capacity);
  }

  public pushFrame(f: BroadcastFrame): void {
    if (f.tick === this.lastTick) return;
    if (f.tick < this.lastTick) {
      this.rows = [];
    }
    this.lastTick = f.tick;
    if (this.rows.length >= this.capacity) {
      this.rows.shift();
    }
    this.rows.push({
      tick: f.tick,
      sim_secs: f.sim_duration_secs,
      distance_m: f.distance_m,
      speed_mps: f.player_vel.z,
      lane: f.target_lane,
      posture: f.posture,
      coins: f.coins_collected,
      near_misses: f.near_misses,
      slack_secs: f.decision?.safe_action_slack_secs ?? 0,
      clearance_m: f.decision?.min_clearance_m ?? 0,
      alive: f.alive,
      state_hash: f.state_hash,
    });
  }

  public size(): number {
    return this.rows.length;
  }

  public clear(): void {
    this.rows = [];
    this.lastTick = -1;
  }

  public summaryLine(): string {
    if (this.rows.length === 0) return "Trace buffer: 0 frames";
    const latest = this.rows[this.rows.length - 1];
    const minClr = this.rows.reduce(
      (acc, r) => (r.clearance_m > 0 && r.clearance_m < acc ? r.clearance_m : acc),
      Infinity,
    );
    return `Trace: ${this.rows.length} frames | Latest tick ${latest.tick} (${latest.distance_m.toFixed(1)}m) | Min clr ${Number.isFinite(minClr) ? minClr.toFixed(2) : "0.00"}m`;
  }

  public toCsv(): string {
    const header =
      "tick,sim_secs,distance_m,speed_mps,lane,posture,coins,near_misses,slack_secs,clearance_m,alive,state_hash";
    const body = this.rows.map(
      (r) =>
        `${r.tick},${r.sim_secs.toFixed(4)},${r.distance_m.toFixed(3)},${r.speed_mps.toFixed(3)},${r.lane},${r.posture},${r.coins},${r.near_misses},${r.slack_secs.toFixed(4)},${r.clearance_m.toFixed(4)},${r.alive},${r.state_hash}`,
    );
    return [header, ...body].join("\n");
  }

  public toJson(): string {
    return JSON.stringify(
      {
        exported_at_iso: new Date().toISOString(),
        frame_count: this.rows.length,
        frames: this.rows,
      },
      null,
      2,
    );
  }
}
