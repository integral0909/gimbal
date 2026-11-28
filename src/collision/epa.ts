import { Vec3 } from '../math/vec3.js';
import type { SupportFunction } from './support.js';
import { GjkResult, SimplexVertex } from './gjk.js';

export class EpaResult {
  /** True if EPA produced a result. */
  ok = false;
  /** Penetration depth (>= 0). */
  depth = 0;
  /** Unit normal from A to B: moving B by depth * normal separates the shapes. */
  readonly normal = new Vec3();
  /** Deepest point of A inside B (world). */
  readonly pointA = new Vec3();
  /** Deepest point of B inside A (world). */
  readonly pointB = new Vec3();
  iterations = 0;
}

class EpaFace {
  i0 = 0;
  i1 = 0;
  i2 = 0;
  readonly normal = new Vec3();
  dist = 0;
  alive = false;
}

const MAX_ITERATIONS = 64;
const MAX_VERTICES = 128;
const MAX_FACES = 512;

const AXES = [new Vec3(1, 0, 0), new Vec3(-1, 0, 0), new Vec3(0, 1, 0), new Vec3(0, -1, 0), new Vec3(0, 0, 1), new Vec3(0, 0, -1)];
const INIT_NEG = [0, 1, 2, 0, 3, 1, 0, 2, 3, 1, 3, 2];
const INIT_POS = [0, 2, 1, 0, 1, 3, 0, 3, 2, 1, 2, 3];

/**
 * Expanding Polytope Algorithm. Starts from the simplex GJK ended with
 * (grown into a tetrahedron if needed) and expands the polytope of the
 * Minkowski difference A - B toward the face nearest the origin.
 * Vertices, faces and edges come from pools, so a call does not allocate.
 */
export class EPA {
  private readonly verts: SimplexVertex[] = [];
  private vertCount = 0;
  private readonly faces: EpaFace[] = [];
  private faceCount = 0;
  /** Horizon edges as pairs of vertex indices. */
  private readonly edges = new Int32Array(MAX_FACES * 3 * 2);
  private edgeCount = 0;
  private readonly dir = new Vec3();
  private readonly tmp = new Vec3();
  private readonly e1 = new Vec3();
  private readonly e2 = new Vec3();
  private readonly t1 = new Vec3();
  private readonly t2 = new Vec3();

  constructor() {
    for (let i = 0; i < MAX_VERTICES; i++) this.verts.push(new SimplexVertex());
    for (let i = 0; i < MAX_FACES; i++) this.faces.push(new EpaFace());
  }

  penetration(A: SupportFunction, B: SupportFunction, gjkResult: GjkResult, out: EpaResult, tolerance = 1e-6): EpaResult {
    out.ok = false;
    out.iterations = 0;
    this.vertCount = 0;
    this.faceCount = 0;
    for (let i = 0; i < gjkResult.simplexCount; i++) this.verts[this.vertCount++].copy(gjkResult.simplex[i]);
    if (!this.buildTetrahedron(A, B)) return out;
    if (!this.initFaces()) return out;

    let best: EpaFace | null = null;
    for (let iter = 0; iter < MAX_ITERATIONS; iter++) {
      out.iterations = iter + 1;
      best = null;
      for (let f = 0; f < this.faceCount; f++) {
        const face = this.faces[f];
        if (face.alive && (best === null || face.dist < best.dist)) best = face;
      }
      if (!best) return out;
      if (this.vertCount >= MAX_VERTICES) break;
      const sv = this.verts[this.vertCount];
      this.supportVertex(A, B, best.normal, sv);
      const d = sv.w.dot(best.normal);
      if (d - best.dist <= tolerance + 1e-9 * Math.abs(d)) break;
      const newIndex = this.vertCount++;
      if (!this.expand(newIndex)) break;
    }
    // Faces come from a pool, so pick the nearest live face again.
    best = null;
    for (let f = 0; f < this.faceCount; f++) {
      const face = this.faces[f];
      if (face.alive && (best === null || face.dist < best.dist)) best = face;
    }
    if (!best) return out;
    // Project the origin onto the best face and interpolate the support points.
    const v0 = this.verts[best.i0], v1 = this.verts[best.i1], v2 = this.verts[best.i2];
    const p = this.tmp.copy(best.normal).scale(best.dist);
    barycentric(p, v0.w, v1.w, v2.w, _bary);
    const l0 = _bary[0], l1 = _bary[1], l2 = _bary[2];
    out.pointA.setZero().addScaled(v0.a, l0).addScaled(v1.a, l1).addScaled(v2.a, l2);
    out.pointB.setZero().addScaled(v0.b, l0).addScaled(v1.b, l1).addScaled(v2.b, l2);
    out.depth = Math.max(0, best.dist);
    out.normal.copy(best.normal);
    out.ok = true;
    return out;
  }

  private supportVertex(A: SupportFunction, B: SupportFunction, d: Vec3, out: SimplexVertex): void {
    A.support(d, out.a);
    this.dir.copy(d).negate();
    B.support(this.dir, out.b);
    out.w.subVectors(out.a, out.b);
  }

  /** Adds a support vertex in direction d if it is new; returns true if added. */
  private tryAdd(A: SupportFunction, B: SupportFunction, d: Vec3, accept: (w: Vec3) => boolean): boolean {
    const sv = this.verts[this.vertCount];
    this.supportVertex(A, B, d, sv);
    if (!accept(sv.w)) return false;
    this.vertCount++;
    return true;
  }

  /** Grows the GJK simplex into a tetrahedron that contains the origin. */
  private buildTetrahedron(A: SupportFunction, B: SupportFunction): boolean {
    const vs = this.verts;
    if (this.vertCount === 0) {
      this.supportVertex(A, B, AXES[0], vs[0]);
      this.vertCount = 1;
    }
    if (this.vertCount === 1) {
      const w0 = vs[0].w;
      for (const ax of AXES) {
        if (this.tryAdd(A, B, ax, (w) => w.distanceSqTo(w0) > 1e-18)) break;
      }
      if (this.vertCount < 2) return false;
    }
    if (this.vertCount === 2) {
      const d = this.e1.subVectors(vs[1].w, vs[0].w).normalize();
      Vec3.computeBasis(d, this.t1, this.t2);
      const w0 = vs[0].w;
      const off = (w: Vec3): boolean => this.tmp.subVectors(w, w0).cross(d).lengthSq() > 1e-18;
      if (!this.tryAdd(A, B, this.t1, off) && !this.tryAdd(A, B, this.t2, off)) {
        this.t1.negate();
        this.t2.negate();
        if (!this.tryAdd(A, B, this.t1, off)) this.tryAdd(A, B, this.t2, off);
      }
      if (this.vertCount < 3) return false;
    }
    if (this.vertCount === 3) {
      const n = this.e2.crossVectors(this.e1.subVectors(vs[1].w, vs[0].w), this.tmp.subVectors(vs[2].w, vs[0].w));
      if (n.lengthSq() < 1e-30) return false;
      n.normalize();
      const w0 = vs[0].w;
      const off = (w: Vec3): boolean => Math.abs(this.tmp.subVectors(w, w0).dot(n)) > 1e-9;
      if (!this.tryAdd(A, B, n, off)) {
        n.negate();
        this.tryAdd(A, B, n, off);
      }
      if (this.vertCount < 4) return false;
    }
    return true;
  }

  private makeFace(i0: number, i1: number, i2: number): boolean {
    if (this.faceCount >= MAX_FACES) return false;
    const a = this.verts[i0].w, b = this.verts[i1].w, c = this.verts[i2].w;
    const f = this.faces[this.faceCount];
    f.normal.crossVectors(this.e1.subVectors(b, a), this.e2.subVectors(c, a));
    const len = f.normal.length();
    if (len < 1e-30) return false;
    f.normal.scale(1 / len);
    f.i0 = i0;
    f.i1 = i1;
    f.i2 = i2;
    f.dist = f.normal.dot(a);
    f.alive = true;
    this.faceCount++;
    return true;
  }

  private initFaces(): boolean {
    const v = this.verts;
    // Orient the tetrahedron so faces point outward.
    this.e1.subVectors(v[1].w, v[0].w);
    this.e2.subVectors(v[2].w, v[0].w);
    this.tmp.crossVectors(this.e1, this.e2);
    const d = this.tmp.dot(this.e1.subVectors(v[3].w, v[0].w));
    if (Math.abs(d) < 1e-30) return false;
    const tris = d < 0 ? INIT_NEG : INIT_POS;
    for (let k = 0; k < 4; k++) {
      if (!this.makeFace(tris[k * 3], tris[k * 3 + 1], tris[k * 3 + 2])) return false;
    }
    // The origin must be inside (or on) the tetrahedron.
    for (let k = 0; k < 4; k++) if (this.faces[k].dist < -1e-9) return false;
    return true;
  }

  private addEdge(a: number, b: number): void {
    const e = this.edges;
    for (let i = 0; i < this.edgeCount; i++) {
      if (e[i * 2] === b && e[i * 2 + 1] === a) {
        // Shared by two removed faces: not on the horizon. Remove by swapping in the last.
        this.edgeCount--;
        e[i * 2] = e[this.edgeCount * 2];
        e[i * 2 + 1] = e[this.edgeCount * 2 + 1];
        return;
      }
    }
    e[this.edgeCount * 2] = a;
    e[this.edgeCount * 2 + 1] = b;
    this.edgeCount++;
  }

  private expand(newIndex: number): boolean {
    const w = this.verts[newIndex].w;
    this.edgeCount = 0;
    let removed = 0;
    for (let k = 0; k < this.faceCount; k++) {
      const f = this.faces[k];
      if (!f.alive) continue;
      const p = this.verts[f.i0].w;
      if (f.normal.x * (w.x - p.x) + f.normal.y * (w.y - p.y) + f.normal.z * (w.z - p.z) > 0) {
        f.alive = false;
        removed++;
        this.addEdge(f.i0, f.i1);
        this.addEdge(f.i1, f.i2);
        this.addEdge(f.i2, f.i0);
      }
    }
    if (removed === 0) return false;
    // Compact dead faces to make room.
    let live = 0;
    for (let k = 0; k < this.faceCount; k++) {
      const f = this.faces[k];
      if (!f.alive) continue;
      if (k !== live) {
        const g = this.faces[live];
        this.faces[live] = f;
        this.faces[k] = g;
      }
      live++;
    }
    this.faceCount = live;
    for (let i = 0; i < this.edgeCount; i++) {
      this.makeFace(this.edges[i * 2], this.edges[i * 2 + 1], newIndex);
    }
    return true;
  }
}

const _bary = [0, 0, 0];

/** Barycentric coordinates of p (assumed in the plane) with respect to triangle (a, b, c). */
function barycentric(p: Vec3, a: Vec3, b: Vec3, c: Vec3, out: number[]): void {
  const v0x = b.x - a.x, v0y = b.y - a.y, v0z = b.z - a.z;
  const v1x = c.x - a.x, v1y = c.y - a.y, v1z = c.z - a.z;
  const v2x = p.x - a.x, v2y = p.y - a.y, v2z = p.z - a.z;
  const d00 = v0x * v0x + v0y * v0y + v0z * v0z;
  const d01 = v0x * v1x + v0y * v1y + v0z * v1z;
  const d11 = v1x * v1x + v1y * v1y + v1z * v1z;
  const d20 = v2x * v0x + v2y * v0y + v2z * v0z;
  const d21 = v2x * v1x + v2y * v1y + v2z * v1z;
  const denom = d00 * d11 - d01 * d01;
  if (Math.abs(denom) < 1e-300) {
    out[0] = 1;
    out[1] = 0;
    out[2] = 0;
    return;
  }
  const v = (d11 * d20 - d01 * d21) / denom;
  const w = (d00 * d21 - d01 * d20) / denom;
  out[0] = 1 - v - w;
  out[1] = v;
  out[2] = w;
}

export const epa = new EPA();
