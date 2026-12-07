import { BroadcastFrame } from "../types.js";
import { CameraMode } from "../webgl/camera_rig.js";

/** Manages camera mode readout button and lightweight hotkey reference formatting. */
export class CameraControlsUi {
  private btn: HTMLButtonElement | null;
  private statusEl: HTMLElement | null;

  constructor(btnId: string, statusId: string) {
    this.btn = document.getElementById(btnId) as HTMLButtonElement | null;
    this.statusEl = document.getElementById(statusId);
  }

  public syncCameraLabel(mode: CameraMode): void {
    if (this.btn) {
      const cap = mode.charAt(0).toUpperCase() + mode.slice(1);
      this.btn.textContent = `Camera: ${cap} (C)`;
    }
  }

  public updateDecisionSummary(frame: BroadcastFrame): void {
    if (!this.statusEl || !frame.decision) return;
    const d = frame.decision;
    this.statusEl.textContent =
      `mode=${d.mode} act=${d.action} clr=${d.min_clearance_m.toFixed(2)}m ` +
      `slack=${(d.safe_action_slack_secs * 1000).toFixed(0)}ms ` +
      `exp_coins=${d.expected_coins}` +
      (d.coin_conflict_detected ? " [CONFLICT]" : "");
  }
}
