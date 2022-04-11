import { BroadcastFrame } from "../types.js";

const LANE_NAMES = ["L", "C", "R"];

/** Updates all on-screen HUD telemetry elements from the latest `BroadcastFrame`. */
export class HudController {
  private elRealTime = document.getElementById("hud-real-time")!;
  private elSimTime = document.getElementById("hud-sim-time")!;
  private elSpeedRatio = document.getElementById("hud-speed-ratio")!;
  private elFps = document.getElementById("hud-fps")!;
  private elRestarts = document.getElementById("hud-restarts")!;
  private elLifecycle = document.getElementById("hud-lifecycle")!;
  private elDistance = document.getElementById("hud-distance")!;
  private elCoins = document.getElementById("hud-coins")!;
  private elTicks = document.getElementById("hud-ticks")!;
  private elNearMisses = document.getElementById("hud-near-misses")!;
  private elController = document.getElementById("hud-controller")!;
  private elInput = document.getElementById("hud-input")!;
  private elLatency = document.getElementById("hud-latency")!;
  private elSlack = document.getElementById("hud-slack")!;
  private elPosture = document.getElementById("hud-posture")!;
  private elReachable = document.getElementById("hud-reachable")!;
  private elHash = document.getElementById("hud-hash")!;
  private elStatus = document.getElementById("hud-status")!;
  private elCrashBanner = document.getElementById("crash-banner")!;
  private elCrashDetails = document.getElementById("crash-details")!;
  private btnAgent = document.getElementById("btn-agent-toggle")!;
  private btnPause = document.getElementById("btn-pause")!;

  public update(frame: BroadcastFrame, renderFps: number): void {
    this.elRealTime.textContent = `${frame.real_elapsed_secs.toFixed(2)}s`;
    this.elSimTime.textContent = `${frame.sim_duration_secs.toFixed(2)}s`;
    this.elSpeedRatio.textContent = `${frame.speed_ratio.toFixed(2)}x`;
    this.elFps.textContent = `${renderFps.toFixed(1)}`;
    this.elRestarts.textContent = `${frame.counters.restarts}`;
    this.elLifecycle.textContent = `${frame.counters.pauses} / ${frame.counters.restores}`;

    this.elDistance.textContent = `${frame.distance_m.toFixed(1)} m`;
    const pct = (frame.collection_opportunity_fraction * 100).toFixed(1);
    this.elCoins.textContent = `${frame.coins_collected} / ${frame.reachable_coin_opportunities} (${pct}%)`;
    this.elTicks.textContent = `${frame.survival_ticks}`;
    this.elNearMisses.textContent = `${frame.near_misses}`;

    this.elController.textContent = frame.agent_enabled
      ? `Agent (${frame.policy_mode})`
      : "Manual Player";
    this.elInput.textContent = frame.applied_action;
    this.elLatency.textContent = `[${frame.pending_actions.join(", ")}]`;
    this.elSlack.textContent = frame.decision
      ? `${frame.decision.safe_action_slack_secs.toFixed(3)}s (clr ${frame.decision.min_clearance_m.toFixed(2)}m)`
      : "-";

    const laneName = LANE_NAMES[frame.target_lane] ?? "?";
    this.elPosture.textContent = `${laneName} / ${frame.posture}`;
    if (frame.decision) {
      const mask = frame.decision.reachable_lanes_mask;
      const tags = [0, 1, 2].map((i) => ((mask & (1 << i)) !== 0 ? LANE_NAMES[i] : "-"));
      this.elReachable.textContent = tags.join(" ");
    } else {
      this.elReachable.textContent = "L C R";
    }
    this.elHash.textContent = frame.state_hash.slice(0, 12);

    if (!frame.alive) {
      this.elStatus.textContent = "CRASHED";
      this.elStatus.style.color = "#ef4444";
      this.elCrashBanner.classList.remove("hidden");
      if (frame.crash) {
        this.elCrashDetails.textContent =
          `${frame.crash.reason} at tick ${frame.crash.tick} (z=${frame.crash.player_pos.z.toFixed(2)}m, toi=${frame.crash.toi.toFixed(3)})`;
      }
    } else if (frame.paused) {
      this.elStatus.textContent = "PAUSED";
      this.elStatus.style.color = "#f59e0b";
      this.elCrashBanner.classList.add("hidden");
    } else {
      this.elStatus.textContent = "RUNNING";
      this.elStatus.style.color = "#22c55e";
      this.elCrashBanner.classList.add("hidden");
    }

    this.btnAgent.textContent = frame.agent_enabled ? "Agent: ON (Tab)" : "Agent: OFF (Tab)";
    this.btnAgent.className = frame.agent_enabled ? "primary" : "";
    this.btnPause.textContent = frame.paused ? "Resume (P)" : "Pause (P)";
    this.btnPause.className = frame.paused ? "active-warn" : "";
  }
}
