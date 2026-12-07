import { Mat4 } from "../math3d.js";
import { BroadcastFrame, Vec3 } from "../types.js";

export type CameraMode = "chase" | "close" | "orbital";

/** Cinematically damped 3rd-person pursuit & spectator camera rig with speed FOV & banking. */
export class CameraRig {
  private mode: CameraMode = "chase";
  private smoothX = 0;
  private smoothY = 3.6;
  private smoothFov = 62;
  private orbitYaw = 0.35;

  public cycleMode(): CameraMode {
    if (this.mode === "chase") this.mode = "close";
    else if (this.mode === "close") this.mode = "orbital";
    else this.mode = "chase";
    return this.mode;
  }

  public getMode(): CameraMode {
    return this.mode;
  }

  public setMode(m: CameraMode): void {
    this.mode = m;
  }

  public computeViewProj(
    frame: BroadcastFrame,
    aspect: number,
    timeSec: number,
  ): { vp: Mat4; eye: Vec3 } {
    const p = frame.player_pos;
    const speedFrac = Math.max(0, Math.min(1, (frame.player_vel.z - 19) / 9));

    if (this.mode === "orbital") {
      this.orbitYaw = timeSec * 0.35;
      const rad = 11.5;
      const eye = {
        x: p.x + Math.sin(this.orbitYaw) * rad,
        y: p.y + 5.8,
        z: p.z - Math.cos(this.orbitYaw) * rad,
      };
      const target = { x: p.x * 0.5, y: p.y + 1.2, z: p.z + 4.5 };
      const proj = Mat4.perspective((60 * Math.PI) / 180, aspect, 0.25, 165);
      const view = Mat4.lookAt(eye, target, { x: 0, y: 1, z: 0 });
      return { vp: proj.multiply(view), eye };
    }

    const closeScale = this.mode === "close" ? 0.72 : 1.0;
    const targetX = p.x * 0.55;
    const targetY = p.y + 3.6 * closeScale;
    const targetFov = (this.mode === "close" ? 68 : 62) + speedFrac * 8.5;

    this.smoothX += (targetX - this.smoothX) * 0.18;
    this.smoothY += (targetY - this.smoothY) * 0.16;
    this.smoothFov += (targetFov - this.smoothFov) * 0.12;

    const shake = !frame.alive ? Math.sin(timeSec * 42) * 0.08 : 0;
    const eye: Vec3 = {
      x: this.smoothX + shake,
      y: this.smoothY + shake * 0.5,
      z: p.z - 6.2 * closeScale,
    };
    const target: Vec3 = {
      x: p.x * 0.4,
      y: p.y + 1.35,
      z: p.z + 18.0,
    };
    const proj = Mat4.perspective((this.smoothFov * Math.PI) / 180, aspect, 0.25, 165);
    const view = Mat4.lookAt(eye, target, { x: 0, y: 1, z: 0 });
    return { vp: proj.multiply(view), eye };
  }
}
