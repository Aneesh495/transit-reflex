import { Mat4 } from "../math3d.js";
import { compileProgram } from "./shaders.js";

const SKY_VERT_SRC = `#version 300 es
precision highp float;
layout(location = 0) in vec3 a_pos;
uniform mat4 u_vp;
uniform vec3 u_camera_pos;
out vec3 v_dir;
void main() {
  v_dir = normalize(a_pos);
  vec4 wp = vec4(u_camera_pos + a_pos * 180.0, 1.0);
  gl_Position = u_vp * wp;
}
`;

const SKY_FRAG_SRC = `#version 300 es
precision highp float;
in vec3 v_dir;
uniform vec3 u_zenith;
uniform vec3 u_horizon;
uniform vec3 u_sun_dir;
uniform vec3 u_sun_tint;
out vec4 out_color;
void main() {
  float h = clamp(v_dir.y * 1.35 + 0.08, 0.0, 1.0);
  vec3 base = mix(u_horizon, u_zenith, pow(h, 0.65));
  float sun_amt = max(dot(normalize(v_dir), normalize(u_sun_dir)), 0.0);
  vec3 halo = u_sun_tint * (pow(sun_amt, 28.0) * 0.45 + pow(sun_amt, 6.0) * 0.14);
  out_color = vec4(base + halo, 1.0);
}
`;

/** Procedural atmospheric sky dome hemisphere rendered behind the rail corridor. */
export class SkyDomeLayer {
  private gl: WebGL2RenderingContext;
  private prog: WebGLProgram;
  private vao: WebGLVertexArrayObject;
  private vbo: WebGLBuffer;
  private vertexCount: number;

  private uVp: WebGLUniformLocation;
  private uCam: WebGLUniformLocation;
  private uZenith: WebGLUniformLocation;
  private uHorizon: WebGLUniformLocation;
  private uSunDir: WebGLUniformLocation;
  private uSunTint: WebGLUniformLocation;

  constructor(gl: WebGL2RenderingContext) {
    this.gl = gl;
    this.prog = compileProgram(gl, SKY_VERT_SRC, SKY_FRAG_SRC);
    const vao = gl.createVertexArray();
    const vbo = gl.createBuffer();
    if (!vao || !vbo) throw new Error("SkyDome VAO allocation failed");
    this.vao = vao;
    this.vbo = vbo;

    const verts: number[] = [];
    const stacks = 8;
    const slices = 18;
    for (let i = 0; i < stacks; i++) {
      const phi0 = -0.25 + ((Math.PI * 0.5 + 0.25) * i) / stacks;
      const phi1 = -0.25 + ((Math.PI * 0.5 + 0.25) * (i + 1)) / stacks;
      for (let j = 0; j < slices; j++) {
        const th0 = (Math.PI * 2 * j) / slices;
        const th1 = (Math.PI * 2 * (j + 1)) / slices;
        const p00 = [Math.cos(phi0) * Math.cos(th0), Math.sin(phi0), Math.cos(phi0) * Math.sin(th0)];
        const p10 = [Math.cos(phi1) * Math.cos(th0), Math.sin(phi1), Math.cos(phi1) * Math.sin(th0)];
        const p11 = [Math.cos(phi1) * Math.cos(th1), Math.sin(phi1), Math.cos(phi1) * Math.sin(th1)];
        const p01 = [Math.cos(phi0) * Math.cos(th1), Math.sin(phi0), Math.cos(phi0) * Math.sin(th1)];
        verts.push(...p00, ...p10, ...p11, ...p00, ...p11, ...p01);
      }
    }
    this.vertexCount = verts.length / 3;

    gl.bindVertexArray(this.vao);
    gl.bindBuffer(gl.ARRAY_BUFFER, this.vbo);
    gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(verts), gl.STATIC_DRAW);
    gl.enableVertexAttribArray(0);
    gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 12, 0);
    gl.bindVertexArray(null);

    this.uVp = gl.getUniformLocation(this.prog, "u_vp")!;
    this.uCam = gl.getUniformLocation(this.prog, "u_camera_pos")!;
    this.uZenith = gl.getUniformLocation(this.prog, "u_zenith")!;
    this.uHorizon = gl.getUniformLocation(this.prog, "u_horizon")!;
    this.uSunDir = gl.getUniformLocation(this.prog, "u_sun_dir")!;
    this.uSunTint = gl.getUniformLocation(this.prog, "u_sun_tint")!;
  }

  public draw(
    vp: Mat4,
    camPos: readonly number[],
    fogRgb: readonly number[],
    railGlowRgb: readonly number[],
  ): void {
    const gl = this.gl;
    gl.depthMask(false);
    gl.disable(gl.CULL_FACE);
    gl.useProgram(this.prog);
    gl.bindVertexArray(this.vao);

    gl.uniformMatrix4fv(this.uVp, false, vp.m);
    gl.uniform3f(this.uCam, camPos[0], camPos[1], camPos[2]);
    gl.uniform3f(this.uZenith, fogRgb[0] * 0.42, fogRgb[1] * 0.48, fogRgb[2] * 0.72 + 0.05);
    gl.uniform3f(this.uHorizon, fogRgb[0] * 1.1, fogRgb[1] * 1.1, fogRgb[2] * 1.15);
    gl.uniform3f(this.uSunDir, 0.35, 0.42, 0.84);
    gl.uniform3f(this.uSunTint, railGlowRgb[0] + 0.25, railGlowRgb[1] + 0.22, railGlowRgb[2] + 0.15);

    gl.drawArrays(gl.TRIANGLES, 0, this.vertexCount);
    gl.bindVertexArray(null);
    gl.depthMask(true);
  }
}
