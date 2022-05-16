import { Obstacle } from "../types.js";

export type DrawBoxFn = (
  center: { x: number; y: number; z: number },
  size: { x: number; y: number; z: number },
  color: [number, number, number],
  emissive: [number, number, number],
) => void;

/** Renders articulated multi-part ExpressTram, FreightCar, SweepDrone, and gantry detail sub-meshes. */
export function drawDetailedObstacle(ob: Obstacle, timeSec: number, drawBox: DrawBoxFn): void {
  const min = ob.bounds.min;
  const max = ob.bounds.max;
  const cx = 0.5 * (min.x + max.x);
  const cy = 0.5 * (min.y + max.y);
  const cz = 0.5 * (min.z + max.z);
  const sx = Math.max(0.1, max.x - min.x);
  const sy = Math.max(0.1, max.y - min.y);
  const sz = Math.max(0.1, max.z - min.z);

  switch (ob.kind) {
    case "ExpressTram": {
      // Main sleek chassis body
      drawBox({ x: cx, y: cy + 0.08, z: cz }, { x: sx, y: sy * 0.86, z: sz }, [0.16, 0.52, 0.84], [0.04, 0.14, 0.24]);
      // Sloped windshield band + twin bright headlights
      drawBox(
        { x: cx, y: min.y + sy * 0.62, z: min.z + 0.06 },
        { x: sx * 0.82, y: sy * 0.24, z: 0.14 },
        [0.10, 0.20, 0.32],
        [0.18, 0.52, 0.82],
      );
      for (const side of [-1, 1]) {
        drawBox(
          { x: cx + side * sx * 0.30, y: min.y + 0.48, z: min.z - 0.02 },
          { x: 0.24, y: 0.16, z: 0.08 },
          [1.0, 0.96, 0.72],
          [0.95, 0.88, 0.45],
        );
      }
      // Roof pantograph bar & bogie wheel sets
      drawBox({ x: cx, y: max.y + 0.08, z: cz }, { x: sx * 0.52, y: 0.12, z: sz * 0.45 }, [0.32, 0.38, 0.46], [0.06, 0.12, 0.18]);
      drawBox({ x: cx, y: min.y + 0.16, z: cz }, { x: sx * 0.86, y: 0.32, z: sz * 0.92 }, [0.12, 0.15, 0.20], [0, 0, 0]);
      break;
    }

    case "FreightCar": {
      // Ribbed industrial freight container + structural end frames
      drawBox({ x: cx, y: cy + 0.06, z: cz }, { x: sx, y: sy * 0.88, z: sz }, [0.22, 0.64, 0.58], [0.03, 0.12, 0.11]);
      for (let i = -1; i <= 1; i++) {
        drawBox(
          { x: cx, y: cy + 0.06, z: cz + i * (sz * 0.32) },
          { x: sx * 1.04, y: sy * 0.92, z: 0.18 },
          [0.16, 0.44, 0.42],
          [0.02, 0.06, 0.06],
        );
      }
      drawBox({ x: cx, y: min.y + 0.16, z: cz }, { x: sx * 0.86, y: 0.28, z: sz * 0.92 }, [0.14, 0.18, 0.22], [0, 0, 0]);
      break;
    }

    case "SweepDrone": {
      const hover = Math.sin(timeSec * 8.0 + ob.id) * 0.05;
      // Central sensor pod + glowing crimson scanner strip + side thruster pods
      drawBox({ x: cx, y: cy + hover, z: cz }, { x: sx * 0.64, y: sy * 0.68, z: sz * 0.84 }, [0.88, 0.24, 0.54], [0.38, 0.08, 0.22]);
      drawBox({ x: cx, y: cy + hover, z: min.z + 0.08 }, { x: sx * 0.50, y: 0.14, z: 0.12 }, [1.0, 0.42, 0.30], [0.95, 0.25, 0.15]);
      for (const side of [-1, 1]) {
        drawBox(
          { x: cx + side * sx * 0.42, y: cy + hover + 0.06, z: cz },
          { x: 0.24, y: sy * 0.42, z: sz * 0.55 },
          [0.24, 0.28, 0.36],
          [0.12, 0.35, 0.65],
        );
      }
      break;
    }

    case "LowHurdle": {
      // Crossbeam + side stanchion legs
      drawBox({ x: cx, y: max.y - 0.16, z: cz }, { x: sx, y: 0.26, z: sz }, [0.95, 0.36, 0.16], [0.35, 0.09, 0.03]);
      for (const side of [-1, 1]) {
        drawBox({ x: cx + side * sx * 0.42, y: cy - 0.08, z: cz }, { x: 0.16, y: sy * 0.82, z: sz * 0.85 }, [0.35, 0.38, 0.45], [0.05, 0.05, 0.08]);
      }
      break;
    }

    case "HighGantry": {
      // Elevated overhead barrier + twin side support columns cleared of central under-pass
      drawBox({ x: cx, y: cy, z: cz }, { x: sx, y: sy, z: sz }, [0.95, 0.78, 0.18], [0.25, 0.18, 0.02]);
      for (const side of [-1, 1]) {
        drawBox({ x: cx + side * sx * 0.48, y: min.y * 0.5, z: cz }, { x: 0.14, y: min.y, z: sz * 0.65 }, [0.28, 0.32, 0.40], [0.03, 0.05, 0.08]);
      }
      break;
    }

    case "FullPillar":
      drawBox({ x: cx, y: cy, z: cz }, { x: sx, y: sy, z: sz }, [0.38, 0.45, 0.56], [0.04, 0.06, 0.09]);
      drawBox({ x: cx, y: cy, z: min.z + 0.04 }, { x: sx * 0.82, y: sy * 0.88, z: 0.06 }, [0.95, 0.32, 0.22], [0.42, 0.10, 0.06]);
      break;

    default:
      drawBox({ x: cx, y: cy, z: cz }, { x: sx, y: sy, z: sz }, [0.85, 0.48, 0.12], [0.25, 0.12, 0.02]);
      break;
  }
}
