import { Mat4 } from "../math3d.js";
import { BroadcastFrame } from "../types.js";
import { CameraMode, CameraRig } from "./camera_rig.js";
import { createPrismMesh, createRampMesh, createUnitBoxMesh, MeshHandle } from "./meshes.js";
import { drawExtended3dOverlays } from "./overlays3d.js";
import { ParticleSystem } from "./particles.js";
import { MaterialBank } from "./pbr_materials.js";
import { drawProceduralCityscape } from "./procedural_city.js";
import { drawCorridorSafetyEnvelope } from "./corridor_hud_mesh.js";
import { drawDynamicCorridorLighting } from "./corridor_lights.js";
import { drawTunnelSpeedRings } from "./horizon_rings.js";
import { drawCorridorProps } from "./instanced_props.js";
import { drawDistanceMilestones } from "./track_markers.js";
import { drawDetailedObstacle } from "./scenery_meshes.js";
import { SkyDomeLayer } from "./sky_dome.js";
import { compileProgram, LINE_FRAG_SRC, LINE_VERT_SRC, MESH_FRAG_SRC, MESH_VERT_SRC } from "./shaders.js";

const LANE_X = [-2.5, 0.0, 2.5];

/** Full WebGL2 3D runner renderer with procedural corridor, articulated exo-runner, and planner overlays. */
export class TransitRenderer {
  private gl: WebGL2RenderingContext;
  private meshProg: WebGLProgram;
  private lineProg: WebGLProgram;
  private boxMesh: MeshHandle;
  private coinMesh: MeshHandle;
  private rampMesh: MeshHandle;
  private lineVao: WebGLVertexArrayObject;
  private lineBuf: WebGLBuffer;
  private particles: ParticleSystem;
  private materials: MaterialBank;
  private skyDome: SkyDomeLayer;
  private cameraRig = new CameraRig();
  private lastTimeSec = 0;
  private showOverlays = true;

  private uVp: WebGLUniformLocation;
  private uModel: WebGLUniformLocation;
  private uColor: WebGLUniformLocation;
  private uEmissive: WebGLUniformLocation;
  private uSunDir: WebGLUniformLocation;
  private uFogColor: WebGLUniformLocation;
  private uFogDensity: WebGLUniformLocation;
  private uCameraPos: WebGLUniformLocation;
  private uAlpha: WebGLUniformLocation;
  private uLineVp: WebGLUniformLocation;
  private uLineColor: WebGLUniformLocation;

  constructor(canvas: HTMLCanvasElement) {
    const gl = canvas.getContext("webgl2", { antialias: true });
    if (!gl) throw new Error("WebGL2 context unavailable");
    this.gl = gl;

    this.meshProg = compileProgram(gl, MESH_VERT_SRC, MESH_FRAG_SRC);
    this.lineProg = compileProgram(gl, LINE_VERT_SRC, LINE_FRAG_SRC);

    this.boxMesh = createUnitBoxMesh(gl);
    this.coinMesh = createPrismMesh(gl, 8);
    this.rampMesh = createRampMesh(gl);

    const lVao = gl.createVertexArray();
    const lBuf = gl.createBuffer();
    if (!lVao || !lBuf) throw new Error("Failed to create line buffers");
    this.lineVao = lVao;
    this.lineBuf = lBuf;
    this.particles = new ParticleSystem(gl);
    this.materials = new MaterialBank(gl);
    this.skyDome = new SkyDomeLayer(gl);

    this.uVp = gl.getUniformLocation(this.meshProg, "u_vp")!;
    this.uModel = gl.getUniformLocation(this.meshProg, "u_model")!;
    this.uColor = gl.getUniformLocation(this.meshProg, "u_color")!;
    this.uEmissive = gl.getUniformLocation(this.meshProg, "u_emissive")!;
    this.uSunDir = gl.getUniformLocation(this.meshProg, "u_sun_dir")!;
    this.uFogColor = gl.getUniformLocation(this.meshProg, "u_fog_color")!;
    this.uFogDensity = gl.getUniformLocation(this.meshProg, "u_fog_density")!;
    this.uCameraPos = gl.getUniformLocation(this.meshProg, "u_camera_pos")!;
    this.uAlpha = gl.getUniformLocation(this.meshProg, "u_alpha")!;
    this.uLineVp = gl.getUniformLocation(this.lineProg, "u_vp")!;
    this.uLineColor = gl.getUniformLocation(this.lineProg, "u_line_color")!;

    gl.enable(gl.DEPTH_TEST);
    gl.enable(gl.BLEND);
    gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
  }

  public setShowOverlays(show: boolean): void {
    this.showOverlays = show;
  }

  public cycleCameraMode(): CameraMode {
    return this.cameraRig.cycleMode();
  }

  public hasHazardMaterialTexture(): boolean {
    return this.materials.getHazardTexture() !== null;
  }

  public resize(width: number, height: number): void {
    this.gl.viewport(0, 0, Math.max(1, width), Math.max(1, height));
  }

  public render(frame: BroadcastFrame | null, timeSec: number): void {
    const gl = this.gl;
    const canvas = gl.canvas as HTMLCanvasElement;
    if (canvas.width !== canvas.clientWidth || canvas.height !== canvas.clientHeight) {
      if (canvas.clientWidth > 0 && canvas.clientHeight > 0) {
        canvas.width = canvas.clientWidth;
        canvas.height = canvas.clientHeight;
        gl.viewport(0, 0, canvas.width, canvas.height);
      }
    }

    const sky = frame ? frame.lighting.sky_horizon_rgb : [0.10, 0.16, 0.28];
    gl.clearColor(sky[0], sky[1], sky[2], 1.0);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    if (!frame) return;

    const p = frame.player_pos;
    const aspect = canvas.width / Math.max(1, canvas.height);
    const { vp, eye } = this.cameraRig.computeViewProj(frame, aspect, timeSec);

    this.skyDome.draw(vp, [eye.x, eye.y, eye.z], sky, frame.lighting.rail_glow_rgb);

    gl.useProgram(this.meshProg);
    gl.uniformMatrix4fv(this.uVp, false, vp.m);
    gl.uniform3f(this.uSunDir, frame.lighting.sun_dir.x, frame.lighting.sun_dir.y, frame.lighting.sun_dir.z);
    gl.uniform3f(this.uFogColor, sky[0], sky[1], sky[2]);
    gl.uniform1f(this.uFogDensity, frame.lighting.fog_density);
    gl.uniform3f(this.uCameraPos, eye.x, eye.y, eye.z);
    gl.uniform1f(this.uAlpha, 1.0);

    drawProceduralCityscape(frame, timeSec, (c, s, col, em) => this.drawBox(c, s, col, em));

    // 1. Render continuous 3-lane viaduct bed & glowing mag-rails
    const zStart = Math.floor(p.z / 8) * 8 - 8;
    const zSpan = 104;
    const bedColor = frame.lighting.viaduct_rgb;
    const railColor = frame.lighting.rail_glow_rgb;

    this.drawBox(
      { x: 0, y: -0.25, z: zStart + zSpan * 0.5 },
      { x: 8.2, y: 0.5, z: zSpan },
      bedColor,
      [0, 0, 0],
    );

    // Side viaduct parapets
    for (const sideX of [-4.05, 4.05]) {
      this.drawBox(
        { x: sideX, y: 0.3, z: zStart + zSpan * 0.5 },
        { x: 0.35, y: 0.7, z: zSpan },
        [bedColor[0] * 1.25, bedColor[1] * 1.25, bedColor[2] * 1.25],
        [0, 0, 0],
      );
    }

    // Three mag-rail guide strips + sleepers + catenary arches
    for (const lx of LANE_X) {
      this.drawBox(
        { x: lx - 0.55, y: 0.02, z: zStart + zSpan * 0.5 },
        { x: 0.1, y: 0.05, z: zSpan },
        railColor,
        [railColor[0] * 0.35, railColor[1] * 0.35, railColor[2] * 0.35],
      );
      this.drawBox(
        { x: lx + 0.55, y: 0.02, z: zStart + zSpan * 0.5 },
        { x: 0.1, y: 0.05, z: zSpan },
        railColor,
        [railColor[0] * 0.35, railColor[1] * 0.35, railColor[2] * 0.35],
      );
    }

    for (let bz = zStart; bz < zStart + zSpan; bz += 8) {
      this.drawBox({ x: 0, y: 0.005, z: bz }, { x: 7.4, y: 0.03, z: 0.28 }, [0.22, 0.26, 0.32], [0, 0, 0]);
      if (Math.abs(bz % 24) < 0.5) {
        // Overhead catenary portal arch
        this.drawBox({ x: -4.15, y: 2.3, z: bz }, { x: 0.28, y: 4.6, z: 0.35 }, [0.28, 0.33, 0.42], [0, 0, 0]);
        this.drawBox({ x: 4.15, y: 2.3, z: bz }, { x: 0.28, y: 4.6, z: 0.35 }, [0.28, 0.33, 0.42], [0, 0, 0]);
        this.drawBox({ x: 0, y: 4.5, z: bz }, { x: 8.6, y: 0.25, z: 0.35 }, [0.28, 0.33, 0.42], [railColor[0] * 0.15, railColor[1] * 0.15, railColor[2] * 0.15]);
      }
    }

    drawCorridorProps(p.z, timeSec, railColor, (c, s, col, em) => this.drawBox(c, s, col, em));
    drawDynamicCorridorLighting(frame, timeSec, (c, s, col, em) => this.drawBox(c, s, col, em));
    drawCorridorSafetyEnvelope(frame, (c, s, col, em) => this.drawBox(c, s, col, em));
    drawTunnelSpeedRings(frame, timeSec, (c, s, col, em) => this.drawBox(c, s, col, em));
    drawDistanceMilestones(frame, (c, s, col, em) => this.drawBox(c, s, col, em));

    // 2. Render elevated decks, ramps, and deck gaps
    for (const seg of frame.surfaces) {
      const len = Math.max(0.2, seg.z_end - seg.z_start);
      const zc = 0.5 * (seg.z_start + seg.z_end);
      const xc = LANE_X[seg.lane] ?? 0;
      if (seg.kind === "Ramp") {
        const h = Math.max(0.2, seg.y_end - seg.y_start);
        this.drawMesh(
          this.rampMesh,
          { x: xc, y: seg.y_start, z: zc },
          0, 0, 0,
          { x: 2.1, y: h, z: len },
          [0.24, 0.65, 0.78],
          [0.05, 0.15, 0.20],
        );
      } else if (seg.kind === "ElevatedDeck") {
        this.drawBox(
          { x: xc, y: seg.y_start - 0.15, z: zc },
          { x: 2.1, y: 0.3, z: len },
          [0.30, 0.68, 0.75],
          [0.04, 0.12, 0.16],
        );
      } else if (seg.kind === "DeckGap") {
        this.drawBox(
          { x: xc, y: 0.04, z: zc },
          { x: 2.1, y: 0.08, z: len },
          [0.03, 0.04, 0.06],
          [0.45, 0.05, 0.05],
        );
      }
    }

    // 3. Render one-way fork seam barriers
    for (const fk of frame.forks) {
      const seamX = fk.seam === 0 ? -1.25 : 1.25;
      const zc = 0.5 * (fk.z_start + fk.z_end);
      const len = Math.max(0.5, fk.z_end - fk.z_start);
      const tint: [number, number, number] = fk.allowed_dir > 0 ? [0.95, 0.58, 0.12] : [0.22, 0.85, 0.52];
      this.drawBox(
        { x: seamX, y: 0.38, z: zc },
        { x: 0.14, y: 0.76, z: len },
        tint,
        [tint[0] * 0.28, tint[1] * 0.28, tint[2] * 0.28],
      );
    }

    // 4. Render detailed articulated obstacles
    for (const ob of frame.obstacles) {
      drawDetailedObstacle(ob, timeSec, (c, s, col, em) => this.drawBox(c, s, col, em));
    }

    // 5. Render rotating octagonal FluxCoins
    for (const coin of frame.coins) {
      const spin = timeSec * 3.2 + coin.id * 0.7;
      const isConflict = coin.placement === "DualConflict";
      const cCol: [number, number, number] = isConflict ? [1.0, 0.42, 0.28] : [1.0, 0.84, 0.18];
      this.drawMesh(
        this.coinMesh,
        { x: coin.pos.x, y: coin.pos.y + Math.sin(timeSec * 4 + coin.id) * 0.07, z: coin.pos.z },
        spin, Math.PI * 0.5, 0,
        { x: 0.65, y: 0.14, z: 0.65 },
        cCol,
        [cCol[0] * 0.4, cCol[1] * 0.35, 0.04],
      );
    }

    // 6. Render articulated Kestrel-04 exo-runner
    this.drawRunner(frame);

    // 7. Render GPU thruster, coin, and near-miss particle bursts
    const dt = this.lastTimeSec > 0 ? Math.min(0.05, Math.max(0.001, timeSec - this.lastTimeSec)) : 0.016;
    this.lastTimeSec = timeSec;
    this.particles.updateAndDraw(frame, dt, vp);

    // 8. Render 3D prediction overlays (planned trajectory ribbon + capsule bounds + arrival gates)
    if (this.showOverlays) {
      this.renderOverlays(frame, vp);
    }
  }

  private drawRunner(frame: BroadcastFrame): void {
    const p = frame.player_pos;
    const pose = frame.runner_pose;
    const sy = pose.crouch_scale_y;
    const bodyCol: [number, number, number] = frame.alive ? [0.18, 0.88, 0.94] : [0.95, 0.25, 0.25];
    const visorEmissive: [number, number, number] = frame.alive ? [0.22, 0.82, 0.96] : [0.95, 0.12, 0.12];

    // Torso
    this.drawMesh(
      this.boxMesh,
      { x: p.x, y: p.y + 0.92 * sy, z: p.z },
      0, pose.torso_pitch_rad * 0.4, pose.bank_roll_rad,
      { x: 0.48, y: 0.62 * sy, z: 0.30 },
      bodyCol,
      [bodyCol[0] * 0.2, bodyCol[1] * 0.2, bodyCol[2] * 0.2],
    );
    // Visor head
    this.drawMesh(
      this.boxMesh,
      { x: p.x, y: p.y + 1.48 * sy, z: p.z + 0.04 },
      0, pose.torso_pitch_rad * 0.25, pose.bank_roll_rad,
      { x: 0.32, y: 0.32 * Math.max(0.75, sy), z: 0.32 },
      [0.92, 0.96, 1.0],
      visorEmissive,
    );
    // Articulated stride legs
    const swing = Math.sin(pose.stride_phase_rad) * 0.55;
    this.drawMesh(
      this.boxMesh,
      { x: p.x - 0.14, y: p.y + 0.34 * sy, z: p.z + swing * 0.2 },
      0, swing, pose.bank_roll_rad,
      { x: 0.16, y: 0.65 * sy, z: 0.18 },
      [0.24, 0.32, 0.44],
      [0, 0, 0],
    );
    this.drawMesh(
      this.boxMesh,
      { x: p.x + 0.14, y: p.y + 0.34 * sy, z: p.z - swing * 0.2 },
      0, -swing, pose.bank_roll_rad,
      { x: 0.16, y: 0.65 * sy, z: 0.18 },
      [0.24, 0.32, 0.44],
      [0, 0, 0],
    );
  }

  private renderOverlays(frame: BroadcastFrame, vp: Mat4): void {
    const gl = this.gl;
    gl.useProgram(this.lineProg);
    gl.uniformMatrix4fv(this.uLineVp, false, vp.m);

    // 1. Reachable safe lane floor guide strips
    if (frame.decision) {
      const mask = frame.decision.reachable_lanes_mask;
      for (let laneIdx = 0; laneIdx < 3; laneIdx++) {
        if ((mask & (1 << laneIdx)) !== 0) {
          const lx = LANE_X[laneIdx];
          const z0 = frame.player_pos.z + 1.0;
          const z1 = frame.player_pos.z + 14.0;
          this.drawLines(
            [lx - 0.8, 0.08, z0, lx - 0.8, 0.08, z1, lx + 0.8, 0.08, z0, lx + 0.8, 0.08, z1],
            [0.18, 0.92, 0.52, 0.72],
            gl.LINES,
          );
        }
      }

      // 2. Planned trajectory ribbon
      const traj = frame.decision.predicted_trajectory;
      if (traj.length >= 2) {
        const verts: number[] = [];
        for (const pt of traj) {
          verts.push(pt.x, pt.y + 0.35, pt.z);
        }
        const col: [number, number, number, number] =
          frame.policy_mode === "survive-avoid-coins"
            ? [0.98, 0.72, 0.18, 0.95]
            : [0.22, 0.94, 0.98, 0.95];
        this.drawLines(verts, col, gl.LINE_STRIP);
      }
    }

    drawExtended3dOverlays(
      frame,
      (coords, color, mode) => this.drawLines(coords, color, mode),
      gl.LINES,
    );
  }

  private drawLines(
    coords: number[],
    color: [number, number, number, number],
    mode: number,
  ): void {
    const gl = this.gl;
    gl.bindVertexArray(this.lineVao);
    gl.bindBuffer(gl.ARRAY_BUFFER, this.lineBuf);
    gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(coords), gl.DYNAMIC_DRAW);
    gl.enableVertexAttribArray(0);
    gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 0, 0);
    gl.uniform4f(this.uLineColor, color[0], color[1], color[2], color[3]);
    gl.drawArrays(mode, 0, coords.length / 3);
    gl.bindVertexArray(null);
  }

  private drawBox(
    center: { x: number; y: number; z: number },
    size: { x: number; y: number; z: number },
    color: [number, number, number],
    emissive: [number, number, number],
  ): void {
    this.drawMesh(this.boxMesh, center, 0, 0, 0, size, color, emissive);
  }

  private drawMesh(
    mesh: MeshHandle,
    pos: { x: number; y: number; z: number },
    rotY: number,
    rotX: number,
    rotZ: number,
    scale: { x: number; y: number; z: number },
    color: [number, number, number],
    emissive: [number, number, number],
  ): void {
    const gl = this.gl;
    const model = Mat4.trs(pos, rotY, rotX, rotZ, scale);
    gl.uniformMatrix4fv(this.uModel, false, model.m);
    gl.uniform3f(this.uColor, color[0], color[1], color[2]);
    gl.uniform3f(this.uEmissive, emissive[0], emissive[1], emissive[2]);
    gl.bindVertexArray(mesh.vao);
    gl.drawElements(gl.TRIANGLES, mesh.count, gl.UNSIGNED_SHORT, 0);
    gl.bindVertexArray(null);
  }
}
