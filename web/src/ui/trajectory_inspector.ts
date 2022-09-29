import { BroadcastFrame } from "../types.js";

/** Summarizes safety margin, posture transitions, and coin harvest efficiency for live telemetry. */
export class TrajectoryStabilitySummary {
  private samples = 0;
  private minSlackSeen = Infinity;
  private laneSwitches = 0;
  private prevLane = 1;

  public ingest(frame: BroadcastFrame): void {
    this.samples += 1;
    if (frame.target_lane !== this.prevLane) {
      this.laneSwitches += 1;
      this.prevLane = frame.target_lane;
    }
    const slack = frame.decision?.safe_action_slack_secs;
    if (typeof slack === "number" && slack < this.minSlackSeen) {
      this.minSlackSeen = slack;
    }
  }

  public formatCompactStatus(): string {
    const minS = Number.isFinite(this.minSlackSeen) ? this.minSlackSeen.toFixed(3) : "-";
    return `Samples ${this.samples} | Lane shifts ${this.laneSwitches} | Min slack ${minS}s`;
  }
}
