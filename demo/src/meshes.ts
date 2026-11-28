// Triangle meshes for drawing shapes. Each mesh is interleaved
// position (3) + normal (3) floats with a 32-bit index buffer.

import { Vec3 } from '../../src/math/vec3.js';
import type { ConvexHullShape } from '../../src/shapes/convex-hull.js';
import type { TriangleMeshShape } from '../../src/shapes/triangle-mesh.js';
import type { HeightfieldShape } from '../../src/shapes/heightfield.js';

export interface MeshData {
  vertices: Float32Array;
  indices: Uint32Array;
}

class Builder {
  private v: number[] = [];
  private i: number[] = [];

  vertex(px: number, py: number, pz: number, nx: number, ny: number, nz: number): number {
    this.v.push(px, py, pz, nx, ny, nz);
    return this.v.length / 6 - 1;
  }

  tri(a: number, b: number, c: number): void {
    this.i.push(a, b, c);
  }

  build(): MeshData {
    return { vertices: new Float32Array(this.v), indices: new Uint32Array(this.i) };
  }
}

/** Cube from -0.5 to 0.5 with flat normals. */
export function boxMesh(): MeshData {
  const b = new Builder();
  const faces: Array<[number[], number[], number[]]> = [
    [[1, 0, 0], [0, 1, 0], [0, 0, 1]],
    [[-1, 0, 0], [0, 0, 1], [0, 1, 0]],
    [[0, 1, 0], [0, 0, 1], [1, 0, 0]],
    [[0, -1, 0], [1, 0, 0], [0, 0, 1]],
    [[0, 0, 1], [1, 0, 0], [0, 1, 0]],
    [[0, 0, -1], [0, 1, 0], [1, 0, 0]],
  ];
  for (const [n, u, w] of faces) {
    const base: number[] = [];
    for (const [su, sw] of [[-1, -1], [1, -1], [1, 1], [-1, 1]]) {
      base.push(
        b.vertex(
          0.5 * (n[0] + su * u[0] + sw * w[0]),
          0.5 * (n[1] + su * u[1] + sw * w[1]),
          0.5 * (n[2] + su * u[2] + sw * w[2]),
          n[0], n[1], n[2],
        ),
      );
    }
    b.tri(base[0], base[1], base[2]);
    b.tri(base[0], base[2], base[3]);
  }
  return b.build();
}

/** Unit sphere (radius 1). */
export function sphereMesh(rings = 16, segments = 24): MeshData {
  const b = new Builder();
  for (let r = 0; r <= rings; r++) {
    const phi = (r / rings) * Math.PI;
    for (let s = 0; s <= segments; s++) {
      const th = (s / segments) * Math.PI * 2;
      const x = Math.sin(phi) * Math.cos(th), y = Math.cos(phi), z = Math.sin(phi) * Math.sin(th);
      b.vertex(x, y, z, x, y, z);
    }
  }
  for (let r = 0; r < rings; r++) {
    for (let s = 0; s < segments; s++) {
      const a = r * (segments + 1) + s;
      const c = a + segments + 1;
      b.tri(a, a + 1, c);
      b.tri(a + 1, c + 1, c);
    }
  }
  return b.build();
}

/** Unit cylinder: radius 1, from y = -1 to y = 1, with caps. */
export function cylinderMesh(segments = 24, caps = true): MeshData {
  const b = new Builder();
  for (let s = 0; s <= segments; s++) {
    const th = (s / segments) * Math.PI * 2;
    const x = Math.cos(th), z = Math.sin(th);
    b.vertex(x, -1, z, x, 0, z);
    b.vertex(x, 1, z, x, 0, z);
  }
  for (let s = 0; s < segments; s++) {
    const a = s * 2;
    b.tri(a, a + 1, a + 2);
    b.tri(a + 1, a + 3, a + 2);
  }
  if (caps) {
    for (const y of [1, -1]) {
      const c = b.vertex(0, y, 0, 0, y, 0);
      const ring: number[] = [];
      for (let s = 0; s <= segments; s++) {
        const th = (s / segments) * Math.PI * 2;
        ring.push(b.vertex(Math.cos(th), y, Math.sin(th), 0, y, 0));
      }
      for (let s = 0; s < segments; s++) {
        if (y > 0) b.tri(c, ring[s + 1], ring[s]);
        else b.tri(c, ring[s], ring[s + 1]);
      }
    }
  }
  return b.build();
}

/** Flat-shaded hull mesh from its polygon faces. */
export function hullMesh(hull: ConvexHullShape): MeshData {
  const b = new Builder();
  for (const f of hull.faces) {
    const n = f.normal;
    const idx = f.indices.map((i) => {
      const p = hull.vertices[i];
      return b.vertex(p.x, p.y, p.z, n.x, n.y, n.z);
    });
    for (let k = 1; k + 1 < idx.length; k++) b.tri(idx[0], idx[k], idx[k + 1]);
  }
  return b.build();
}

/** Flat-shaded triangle mesh. */
export function triangleMeshMesh(mesh: TriangleMeshShape): MeshData {
  const b = new Builder();
  const a = new Vec3(), c = new Vec3(), d = new Vec3();
  for (let t = 0; t < mesh.triangleCount; t++) {
    mesh.vertex(mesh.indices[t * 3], a);
    mesh.vertex(mesh.indices[t * 3 + 1], c);
    mesh.vertex(mesh.indices[t * 3 + 2], d);
    const nx = mesh.normals[t * 3], ny = mesh.normals[t * 3 + 1], nz = mesh.normals[t * 3 + 2];
    const i0 = b.vertex(a.x, a.y, a.z, nx, ny, nz);
    const i1 = b.vertex(c.x, c.y, c.z, nx, ny, nz);
    const i2 = b.vertex(d.x, d.y, d.z, nx, ny, nz);
    b.tri(i0, i1, i2);
  }
  return b.build();
}

/** Smooth-shaded heightfield mesh. */
export function heightfieldMesh(hf: HeightfieldShape): MeshData {
  const b = new Builder();
  const p = new Vec3();
  for (let j = 0; j < hf.numZ; j++) {
    for (let i = 0; i < hf.numX; i++) {
      hf.sample(i, j, p);
      const hl = hf.height(Math.max(0, i - 1), j), hr = hf.height(Math.min(hf.numX - 1, i + 1), j);
      const hd = hf.height(i, Math.max(0, j - 1)), hu = hf.height(i, Math.min(hf.numZ - 1, j + 1));
      const n = new Vec3((hl - hr) / (2 * hf.scaleX), 1, (hd - hu) / (2 * hf.scaleZ)).normalize();
      b.vertex(p.x, p.y, p.z, n.x, n.y, n.z);
    }
  }
  for (let j = 0; j + 1 < hf.numZ; j++) {
    for (let i = 0; i + 1 < hf.numX; i++) {
      const v00 = j * hf.numX + i, v10 = v00 + 1, v01 = v00 + hf.numX, v11 = v01 + 1;
      b.tri(v00, v01, v10);
      b.tri(v10, v01, v11);
    }
  }
  return b.build();
}
