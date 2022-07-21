import { Obstacle, ThemeLightingProfile } from "../types.js";

export interface StylizedMaterial {
  albedo: [number, number, number];
  emissive: [number, number, number];
  metalness: number;
  roughness: number;
}

/** Provides GPU-ready texture atlases and stylized rail/obstacle materials synchronized to theme palettes. */
export class MaterialBank {
  private stripeTex: WebGLTexture | null = null;

  constructor(gl: WebGL2RenderingContext) {
    this.stripeTex = this.createHazardStripeTexture(gl);
  }

  public getHazardTexture(): WebGLTexture | null {
    return this.stripeTex;
  }

  /** Generates a crisp 64x64 diagonal chevron hazard texture uploaded to WebGL2 with mipmaps. */
  private createHazardStripeTexture(gl: WebGL2RenderingContext): WebGLTexture | null {
    const tex = gl.createTexture();
    if (!tex) return null;
    const size = 64;
    const data = new Uint8Array(size * size * 4);
    for (let y = 0; y < size; y++) {
      for (let x = 0; x < size; x++) {
        const idx = (y * size + x) * 4;
        const stripe = ((x + y) >> 3) & 1;
        data[idx] = stripe ? 245 : 32;
        data[idx + 1] = stripe ? 185 : 38;
        data[idx + 2] = stripe ? 42 : 48;
        data[idx + 3] = 255;
      }
    }
    gl.bindTexture(gl.TEXTURE_2D, tex);
    gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, size, size, 0, gl.RGBA, gl.UNSIGNED_BYTE, data);
    gl.generateMipmap(gl.TEXTURE_2D);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR_MIPMAP_LINEAR);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.LINEAR);
    gl.bindTexture(gl.TEXTURE_2D, null);
    return tex;
  }

  /** Resolves stylized surface colors for corridor obstacles given active sector lighting. */
  public resolveObstacleMaterial(kind: Obstacle["kind"], lighting: ThemeLightingProfile): StylizedMaterial {
    const g = lighting.rail_glow_rgb;
    switch (kind) {
      case "ExpressTram":
        return {
          albedo: [0.16, 0.54, 0.86],
          emissive: [g[0] * 0.25, g[1] * 0.35, g[2] * 0.45],
          metalness: 0.72,
          roughness: 0.28,
        };
      case "FreightCar":
        return {
          albedo: [0.24, 0.62, 0.56],
          emissive: [0.04, 0.14, 0.12],
          metalness: 0.45,
          roughness: 0.55,
        };
      case "SweepDrone":
        return {
          albedo: [0.88, 0.24, 0.54],
          emissive: [0.42, 0.08, 0.24],
          metalness: 0.85,
          roughness: 0.22,
        };
      case "LowHurdle":
        return {
          albedo: [0.94, 0.38, 0.18],
          emissive: [0.32, 0.09, 0.03],
          metalness: 0.30,
          roughness: 0.60,
        };
      case "HighGantry":
        return {
          albedo: [0.95, 0.78, 0.20],
          emissive: [0.24, 0.18, 0.02],
          metalness: 0.50,
          roughness: 0.45,
        };
      default:
        return {
          albedo: [0.38, 0.45, 0.56],
          emissive: [0.04, 0.06, 0.09],
          metalness: 0.35,
          roughness: 0.68,
        };
    }
  }
}
