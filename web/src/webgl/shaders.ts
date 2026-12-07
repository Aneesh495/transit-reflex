export const MESH_VERT_SRC = `#version 300 es
precision highp float;

layout(location = 0) in vec3 a_pos;
layout(location = 1) in vec3 a_normal;

uniform mat4 u_vp;
uniform mat4 u_model;

out vec3 v_world_pos;
out vec3 v_world_normal;

void main() {
  vec4 wp = u_model * vec4(a_pos, 1.0);
  v_world_pos = wp.xyz;
  v_world_normal = normalize(mat3(u_model) * a_normal);
  gl_Position = u_vp * wp;
}
`;

export const MESH_FRAG_SRC = `#version 300 es
precision highp float;

in vec3 v_world_pos;
in vec3 v_world_normal;

uniform vec3 u_color;
uniform vec3 u_emissive;
uniform vec3 u_sun_dir;
uniform vec3 u_fog_color;
uniform float u_fog_density;
uniform vec3 u_camera_pos;
uniform float u_alpha;

out vec4 out_color;

void main() {
  vec3 n = normalize(v_world_normal);
  float ndl = max(dot(n, normalize(u_sun_dir)), 0.0);
  vec3 view_dir = normalize(u_camera_pos - v_world_pos);
  float rim = pow(1.0 - max(dot(n, view_dir), 0.0), 3.0) * 0.28;

  vec3 lit = u_color * (0.36 + 0.64 * ndl) + u_emissive + vec3(rim) * u_color;
  float dist = length(u_camera_pos - v_world_pos);
  float fog_f = 1.0 - exp(-pow(dist * u_fog_density, 1.4));
  vec3 final_rgb = mix(lit, u_fog_color, clamp(fog_f, 0.0, 0.92));
  out_color = vec4(final_rgb, u_alpha);
}
`;

export const LINE_VERT_SRC = `#version 300 es
precision highp float;

layout(location = 0) in vec3 a_pos;

uniform mat4 u_vp;

void main() {
  gl_Position = u_vp * vec4(a_pos, 1.0);
}
`;

export const LINE_FRAG_SRC = `#version 300 es
precision highp float;

uniform vec4 u_line_color;
out vec4 out_color;

void main() {
  out_color = u_line_color;
}
`;

export function compileProgram(
  gl: WebGL2RenderingContext,
  vertSrc: string,
  fragSrc: string,
): WebGLProgram {
  const vs = compileShader(gl, gl.VERTEX_SHADER, vertSrc);
  const fs = compileShader(gl, gl.FRAGMENT_SHADER, fragSrc);
  const prog = gl.createProgram();
  if (!prog) throw new Error("Failed to allocate WebGLProgram");
  gl.attachShader(prog, vs);
  gl.attachShader(prog, fs);
  gl.linkProgram(prog);
  if (!gl.getProgramParameter(prog, gl.LINK_STATUS)) {
    const info = gl.getProgramInfoLog(prog) || "unknown link error";
    gl.deleteProgram(prog);
    throw new Error(`Shader link failed: ${info}`);
  }
  gl.deleteShader(vs);
  gl.deleteShader(fs);
  return prog;
}

function compileShader(
  gl: WebGL2RenderingContext,
  type: number,
  src: string,
): WebGLShader {
  const sh = gl.createShader(type);
  if (!sh) throw new Error("Failed to allocate WebGLShader");
  gl.shaderSource(sh, src);
  gl.compileShader(sh);
  if (!gl.getShaderParameter(sh, gl.COMPILE_STATUS)) {
    const info = gl.getShaderInfoLog(sh) || "unknown compile error";
    gl.deleteShader(sh);
    throw new Error(`Shader compile failed: ${info}`);
  }
  return sh;
}
