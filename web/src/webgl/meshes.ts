export interface MeshHandle {
  vao: WebGLVertexArrayObject;
  count: number;
}

/** Builds a unit cube centered at origin `[-0.5, +0.5]^3` with per-face normals. */
export function createUnitBoxMesh(gl: WebGL2RenderingContext): MeshHandle {
  const positions: number[] = [];
  const normals: number[] = [];
  const indices: number[] = [];

  const faces: Array<{ n: [number, number, number]; v: Array<[number, number, number]> }> = [
    { n: [0, 0, 1], v: [[-0.5, -0.5, 0.5], [0.5, -0.5, 0.5], [0.5, 0.5, 0.5], [-0.5, 0.5, 0.5]] },
    { n: [0, 0, -1], v: [[0.5, -0.5, -0.5], [-0.5, -0.5, -0.5], [-0.5, 0.5, -0.5], [0.5, 0.5, -0.5]] },
    { n: [1, 0, 0], v: [[0.5, -0.5, 0.5], [0.5, -0.5, -0.5], [0.5, 0.5, -0.5], [0.5, 0.5, 0.5]] },
    { n: [-1, 0, 0], v: [[-0.5, -0.5, -0.5], [-0.5, -0.5, 0.5], [-0.5, 0.5, 0.5], [-0.5, 0.5, -0.5]] },
    { n: [0, 1, 0], v: [[-0.5, 0.5, 0.5], [0.5, 0.5, 0.5], [0.5, 0.5, -0.5], [-0.5, 0.5, -0.5]] },
    { n: [0, -1, 0], v: [[-0.5, -0.5, -0.5], [0.5, -0.5, -0.5], [0.5, -0.5, 0.5], [-0.5, -0.5, 0.5]] },
  ];

  faces.forEach((f, faceIdx) => {
    const base = faceIdx * 4;
    for (const pt of f.v) {
      positions.push(pt[0], pt[1], pt[2]);
      normals.push(f.n[0], f.n[1], f.n[2]);
    }
    indices.push(base, base + 1, base + 2, base, base + 2, base + 3);
  });

  return uploadIndexedMesh(gl, positions, normals, indices);
}

/** Builds a vertical octagonal prism used for FluxCoins and cylindrical runner limbs. */
export function createPrismMesh(gl: WebGL2RenderingContext, sides: number): MeshHandle {
  const positions: number[] = [];
  const normals: number[] = [];
  const indices: number[] = [];

  for (let i = 0; i < sides; i++) {
    const a0 = (i / sides) * Math.PI * 2;
    const a1 = ((i + 1) / sides) * Math.PI * 2;
    const x0 = Math.cos(a0) * 0.5;
    const z0 = Math.sin(a0) * 0.5;
    const x1 = Math.cos(a1) * 0.5;
    const z1 = Math.sin(a1) * 0.5;
    const nx = Math.cos(0.5 * (a0 + a1));
    const nz = Math.sin(0.5 * (a0 + a1));

    const base = positions.length / 3;
    positions.push(x0, -0.5, z0, x1, -0.5, z1, x1, 0.5, z1, x0, 0.5, z0);
    for (let k = 0; k < 4; k++) normals.push(nx, 0, nz);
    indices.push(base, base + 1, base + 2, base, base + 2, base + 3);

    // Top cap
    const tBase = positions.length / 3;
    positions.push(0, 0.5, 0, x0, 0.5, z0, x1, 0.5, z1);
    for (let k = 0; k < 3; k++) normals.push(0, 1, 0);
    indices.push(tBase, tBase + 1, tBase + 2);

    // Bottom cap
    const bBase = positions.length / 3;
    positions.push(0, -0.5, 0, x1, -0.5, z1, x0, -0.5, z0);
    for (let k = 0; k < 3; k++) normals.push(0, -1, 0);
    indices.push(bBase, bBase + 1, bBase + 2);
  }

  return uploadIndexedMesh(gl, positions, normals, indices);
}

/** Builds an inclined unit ramp wedge spanning `z in [-0.5, +0.5]`, `y in [0, 1]` rising toward `+Z`. */
export function createRampMesh(gl: WebGL2RenderingContext): MeshHandle {
  const positions: number[] = [];
  const normals: number[] = [];
  const indices: number[] = [];

  const pushTri = (a: [number, number, number], b: [number, number, number], c: [number, number, number]) => {
    const ux = b[0] - a[0], uy = b[1] - a[1], uz = b[2] - a[2];
    const vx = c[0] - a[0], vy = c[1] - a[1], vz = c[2] - a[2];
    let nx = uy * vz - uz * vy;
    let ny = uz * vx - ux * vz;
    let nz = ux * vy - uy * vx;
    const len = Math.hypot(nx, ny, nz) || 1;
    nx /= len; ny /= len; nz /= len;
    const base = positions.length / 3;
    positions.push(...a, ...b, ...c);
    normals.push(nx, ny, nz, nx, ny, nz, nx, ny, nz);
    indices.push(base, base + 1, base + 2);
  };

  // Slope top face
  pushTri([-0.5, 0, -0.5], [0.5, 0, -0.5], [0.5, 1, 0.5]);
  pushTri([-0.5, 0, -0.5], [0.5, 1, 0.5], [-0.5, 1, 0.5]);
  // Back vertical face (+Z)
  pushTri([-0.5, 0, 0.5], [0.5, 0, 0.5], [0.5, 1, 0.5]);
  pushTri([-0.5, 0, 0.5], [0.5, 1, 0.5], [-0.5, 1, 0.5]);
  // Left & Right triangles
  pushTri([-0.5, 0, -0.5], [-0.5, 1, 0.5], [-0.5, 0, 0.5]);
  pushTri([0.5, 0, -0.5], [0.5, 0, 0.5], [0.5, 1, 0.5]);

  return uploadIndexedMesh(gl, positions, normals, indices);
}

function uploadIndexedMesh(
  gl: WebGL2RenderingContext,
  positions: number[],
  normals: number[],
  indices: number[],
): MeshHandle {
  const vao = gl.createVertexArray();
  if (!vao) throw new Error("Failed to create VAO");
  gl.bindVertexArray(vao);

  const posBuf = gl.createBuffer();
  gl.bindBuffer(gl.ARRAY_BUFFER, posBuf);
  gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(positions), gl.STATIC_DRAW);
  gl.enableVertexAttribArray(0);
  gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 0, 0);

  const normBuf = gl.createBuffer();
  gl.bindBuffer(gl.ARRAY_BUFFER, normBuf);
  gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(normals), gl.STATIC_DRAW);
  gl.enableVertexAttribArray(1);
  gl.vertexAttribPointer(1, 3, gl.FLOAT, false, 0, 0);

  const idxBuf = gl.createBuffer();
  gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, idxBuf);
  gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, new Uint16Array(indices), gl.STATIC_DRAW);

  gl.bindVertexArray(null);
  return { vao, count: indices.length };
}
