import { Vec3 } from "./types.js";

/** Column-major 4x4 transformation matrix helper for WebGL2 rendering. */
export class Mat4 {
  public readonly m: Float32Array;

  constructor(values?: Float32Array) {
    this.m = values ? new Float32Array(values) : new Float32Array([
      1, 0, 0, 0,
      0, 1, 0, 0,
      0, 0, 1, 0,
      0, 0, 0, 1,
    ]);
  }

  static identity(): Mat4 {
    return new Mat4();
  }

  static perspective(fovYRad: number, aspect: number, near: number, far: number): Mat4 {
    const f = 1.0 / Math.tan(fovYRad * 0.5);
    const nf = 1.0 / (near - far);
    return new Mat4(new Float32Array([
      f / aspect, 0, 0, 0,
      0, f, 0, 0,
      0, 0, (far + near) * nf, -1,
      0, 0, (2 * far * near) * nf, 0,
    ]));
  }

  static lookAt(eye: Vec3, target: Vec3, up: Vec3): Mat4 {
    const fx = target.x - eye.x;
    const fy = target.y - eye.y;
    const fz = target.z - eye.z;
    const fl = Math.hypot(fx, fy, fz) || 1;
    const f0 = fx / fl;
    const f1 = fy / fl;
    const f2 = fz / fl;

    // s = f x up
    const sx0 = f1 * up.z - f2 * up.y;
    const sy0 = f2 * up.x - f0 * up.z;
    const sz0 = f0 * up.y - f1 * up.x;
    const sl = Math.hypot(sx0, sy0, sz0) || 1;
    const s0 = sx0 / sl;
    const s1 = sy0 / sl;
    const s2 = sz0 / sl;

    // u = s x f
    const u0 = s1 * f2 - s2 * f1;
    const u1 = s2 * f0 - s0 * f2;
    const u2 = s0 * f1 - s1 * f0;

    return new Mat4(new Float32Array([
      s0, u0, -f0, 0,
      s1, u1, -f1, 0,
      s2, u2, -f2, 0,
      -(s0 * eye.x + s1 * eye.y + s2 * eye.z),
      -(u0 * eye.x + u1 * eye.y + u2 * eye.z),
      f0 * eye.x + f1 * eye.y + f2 * eye.z,
      1,
    ]));
  }

  static trs(pos: Vec3, rotY: number, rotX: number, rotZ: number, scale: Vec3): Mat4 {
    const cy = Math.cos(rotY);
    const sy = Math.sin(rotY);
    const cx = Math.cos(rotX);
    const sx = Math.sin(rotX);
    const cz = Math.cos(rotZ);
    const sz = Math.sin(rotZ);

    // Compose R_y * R_x * R_z * Scale
    const m00 = (cy * cz + sy * sx * sz) * scale.x;
    const m01 = (cx * sz) * scale.x;
    const m02 = (-sy * cz + cy * sx * sz) * scale.x;

    const m10 = (-cy * sz + sy * sx * cz) * scale.y;
    const m11 = (cx * cz) * scale.y;
    const m12 = (sy * sz + cy * sx * cz) * scale.y;

    const m20 = (sy * cx) * scale.z;
    const m21 = (-sx) * scale.z;
    const m22 = (cy * cx) * scale.z;

    return new Mat4(new Float32Array([
      m00, m01, m02, 0,
      m10, m11, m12, 0,
      m20, m21, m22, 0,
      pos.x, pos.y, pos.z, 1,
    ]));
  }

  multiply(rhs: Mat4): Mat4 {
    const a = this.m;
    const b = rhs.m;
    const out = new Float32Array(16);
    for (let col = 0; col < 4; col++) {
      for (let row = 0; row < 4; row++) {
        out[col * 4 + row] =
          a[row] * b[col * 4] +
          a[4 + row] * b[col * 4 + 1] +
          a[8 + row] * b[col * 4 + 2] +
          a[12 + row] * b[col * 4 + 3];
      }
    }
    return new Mat4(out);
  }
}
