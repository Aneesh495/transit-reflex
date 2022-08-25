export type Vec3Tuple = [number, number, number];

export type DrawBoxFn = (
  center: { x: number; y: number; z: number },
  size: { x: number; y: number; z: number },
  color: Vec3Tuple,
  emissive: Vec3Tuple,
) => void;

/** Renders periodic viaduct catenary masts, signal beacons, and caution chevron strips. */
export function drawCorridorProps(
  playerZ: number,
  timeSec: number,
  railGlow: Vec3Tuple,
  drawBox: DrawBoxFn,
): void {
  const stepZ = 24;
  const startZ = Math.floor(playerZ / stepZ) * stepZ - stepZ;
  const endZ = startZ + 120;
  const pulse = 0.45 + 0.55 * Math.sin(timeSec * 5.2);

  for (let z = startZ; z <= endZ; z += stepZ) {
    // Alternating wayside junction cabinets along outer viaduct parapets
    const idx = Math.round(z / stepZ);
    const side = idx % 2 === 0 ? -4.55 : 4.55;
    drawBox(
      { x: side, y: 0.75, z: z + 4.0 },
      { x: 0.45, y: 1.5, z: 0.7 },
      [0.24, 0.28, 0.34],
      [0.02, 0.03, 0.04],
    );

    // Signal beacon head with alternating amber/cyan cadence pulse
    const beaconGlow: Vec3Tuple =
      idx % 2 === 0
        ? [railGlow[0] * pulse, railGlow[1] * pulse, railGlow[2] * pulse]
        : [0.95 * pulse, 0.45 * pulse, 0.1 * pulse];
    drawBox(
      { x: side * 0.96, y: 3.1, z: z + 4.0 },
      { x: 0.26, y: 0.38, z: 0.22 },
      [0.18, 0.2, 0.24],
      beaconGlow,
    );

    // Subtle trackside tie studs between rails
    for (const lx of [-2.5, 0.0, 2.5]) {
      drawBox(
        { x: lx, y: 0.015, z: z + 12.0 },
        { x: 0.65, y: 0.02, z: 0.16 },
        [0.32, 0.36, 0.42],
        [railGlow[0] * 0.12, railGlow[1] * 0.12, railGlow[2] * 0.12],
      );
    }
  }
}
