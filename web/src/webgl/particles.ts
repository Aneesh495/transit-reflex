import { Mat4 } from "../math3d.js";
import { BroadcastFrame } from "../types.js";
import { compileProgram } from "./shaders.js";

const PARTICLE_VERT = `#version 300 es
precision highp float;
layout(location = 0) in vec3 a_pos;
layout(location = 1) in vec4 a_color;
layout(location = 2) in float a_size;
uniform mat4 u_vp;
out vec4 v_color;
void main() {
  gl_Position = u_vp * vec4(a_pos, 1.0);
  gl_PointSize = clamp(a_size / max(0.5, gl_Position.w * 0.14), 2.0, 26.0);
  v_color = a_color;
}`;

const PARTICLE_FRAG = `#version 300 es
precision highp float;
in vec4 v_color;
out vec4 fragColor;
void main() {
  vec2 c = gl_PointCoord - vec2(0.5);
  float r = length(c) * 2.0;
  float alpha = smoothstep(1.0, 0.15, r) * v_color.a;
  fragColor = vec4(v_color.rgb, alpha);
}`;

interface Particle {
  x: number;
  y: number;
  z: number;
  vx: number;
  vy: number;
  vz: number;
  r: number;
  g: number;
  b: number;
  life: number;
  maxLife: number;
  size: number;
}

/** GPU point-sprite particle engine for Kestrel-04 boot thrusters, coin bursts, and near-miss sparks. */
export class ParticleSystem {
  private gl: WebGL2RenderingContext;
  private prog: WebGLProgram;
  private vao: WebGLVertexArrayObject;
  private vbo: WebGLBuffer;
  private uVp: WebGLUniformLocation;
  private particles: Particle[] = [];
  private prevCoins = 0;
  private prevNear = 0;
  private prevY = 0;

  constructor(gl: WebGL2RenderingContext) {
    this.gl = gl;
    this.prog = compileProgram(gl, PARTICLE_VERT, PARTICLE_FRAG);
    this.uVp = gl.getUniformLocation(this.prog, "u_vp")!;
    const vao = gl.createVertexArray();
    const vbo = gl.createBuffer();
    if (!vao || !vbo) throw new Error("Failed to allocate particle buffers");
    this.vao = vao;
    this.vbo = vbo;
  }

  public spawnBurst(
    x: number,
    y: number,
    z: number,
    count: number,
    rgb: [number, number, number],
    speedScale: number,
    size: number,
  ): void {
    for (let i = 0; i < count; i++) {
      if (this.particles.length >= 420) this.particles.shift();
      const ang = (i / Math.max(1, count)) * Math.PI * 2 + (i % 3) * 0.4;
      const spd = (0.35 + ((i * 7) % 11) * 0.08) * speedScale;
      this.particles.push({
        x,
        y,
        z,
        vx: Math.cos(ang) * spd,
        vy: Math.abs(Math.sin(ang)) * spd + 1.4,
        vz: ((i % 5) - 2) * 0.9,
        r: rgb[0],
        g: rgb[1],
        b: rgb[2],
        life: 0.45,
        maxLife: 0.45,
        size,
      });
    }
  }

  public updateAndDraw(frame: BroadcastFrame, dt: number, vp: Mat4): void {
    const p = frame.player_pos;
    if (frame.alive && !frame.paused) {
      // Thruster exhaust wake
      if (frame.runner_pose.thruster_intensity > 0.1 || p.y > 0.15) {
        this.spawnBurst(
          p.x,
          p.y + 0.12,
          p.z - 0.18,
          2,
          [0.24, 0.88, 1.0],
          0.9,
          10.0,
        );
      }
      if (frame.coins_collected > this.prevCoins) {
        this.spawnBurst(p.x, p.y + 0.9, p.z + 0.3, 18, [1.0, 0.86, 0.22], 2.8, 13.0);
      }
      if (frame.near_misses > this.prevNear) {
        this.spawnBurst(p.x, p.y + 0.8, p.z, 16, [0.22, 0.98, 0.68], 3.2, 12.0);
      }
      if (this.prevY > 0.15 && p.y <= 0.02) {
        this.spawnBurst(p.x, 0.05, p.z, 10, [0.75, 0.88, 1.0], 2.0, 9.0);
      }
    }
    this.prevCoins = frame.coins_collected;
    this.prevNear = frame.near_misses;
    this.prevY = p.y;

    const stepDt = Math.min(0.05, Math.max(0.001, dt));
    for (let i = this.particles.length - 1; i >= 0; i--) {
      const pt = this.particles[i];
      pt.life -= stepDt;
      if (pt.life <= 0) {
        this.particles.splice(i, 1);
        continue;
      }
      pt.vy -= 7.2 * stepDt;
      pt.x += pt.vx * stepDt;
      pt.y = Math.max(0.02, pt.y + pt.vy * stepDt);
      pt.z += pt.vz * stepDt;
    }

    if (this.particles.length === 0) return;

    const floats = new Float32Array(this.particles.length * 8);
    for (let i = 0; i < this.particles.length; i++) {
      const pt = this.particles[i];
      const off = i * 8;
      floats[off] = pt.x;
      floats[off + 1] = pt.y;
      floats[off + 2] = pt.z;
      floats[off + 3] = pt.r;
      floats[off + 4] = pt.g;
      floats[off + 5] = pt.b;
      floats[off + 6] = Math.max(0.05, pt.life / pt.maxLife);
      floats[off + 7] = pt.size;
    }

    const gl = this.gl;
    gl.useProgram(this.prog);
    gl.uniformMatrix4fv(this.uVp, false, vp.m);
    gl.bindVertexArray(this.vao);
    gl.bindBuffer(gl.ARRAY_BUFFER, this.vbo);
    gl.bufferData(gl.ARRAY_BUFFER, floats, gl.DYNAMIC_DRAW);

    const stride = 8 * 4;
    gl.enableVertexAttribArray(0);
    gl.vertexAttribPointer(0, 3, gl.FLOAT, false, stride, 0);
    gl.enableVertexAttribArray(1);
    gl.vertexAttribPointer(1, 4, gl.FLOAT, false, stride, 3 * 4);
    gl.enableVertexAttribArray(2);
    gl.vertexAttribPointer(2, 1, gl.FLOAT, false, stride, 7 * 4);

    gl.depthMask(false);
    gl.blendFunc(gl.SRC_ALPHA, gl.ONE);
    gl.drawArrays(gl.POINTS, 0, this.particles.length);
    gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
    gl.depthMask(true);
    gl.bindVertexArray(null);
  }
}
