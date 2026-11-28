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

interface EpaFace {
  i0: number;
  i1: number;
  i2: number;
  normal: Vec3;
  dist: number;
  alive: boolean;
}

const MAX_ITERATIONS = 64;
const MAX_VERTICES = 128;

/**
 * Expanding Polytope Algorithm. Starts from the simplex GJK ended with
 * (grown into a tetrahedron if needed) and expands the polytope of the
 * Minkowski difference A - B toward the face nearest the origin.
 */
export class EPA {
  private verts: SimplexVertex[] = [];
  private faces: EpaFace[] = [];
  private readonly dir = new Vec3();
  private readonly tmp = new Vec3();

  penetration(A: SupportFunction, B: SupportFunction, gjkResult: GjkResult, out: EpaResult, tolerance = 1e-6): EpaResult {
    out.ok = false;
    out.iterations = 0;
    this.verts.length = 0;
    this.faces.length = 0;
    for (let i = 0; i < gjkResult.simplexCount; i++) this.verts.push(new SimplexVertex().copy(gjkResult.simplex[i]));
    if (!this.buildTetrahedron(A, B)) return out;
    if (!this.initFaces()) return out;

    let best: EpaFace | null = null;
    for (let iter = 0; iter < MAX_ITERATIONS; iter++) {
      out.iterations = iter + 1;
      best = null;
      for (const f of this.faces) {
        if (f.alive && (best === null || f.dist < best.dist)) best = f;
      }
      if (!best) return out;
      const sv = new SimplexVertex();
      this.supportVertex(A, B, best.normal, sv);
      const d = sv.w.dot(best.normal);
      if (d - best.dist <= tolerance + 1e-9 * Math.abs(d) || this.verts.length >= MAX_VERTICES) break;
      const newIndex = this.verts.length;
      this.verts.push(sv);
      if (!this.expand(newIndex)) break;
    }
    if (!best) return out;
    // Project the origin onto the best face and interpolate the support points.
    const v0 = this.verts[best.i0], v1 = this.verts[best.i1], v2 = this.verts[best.i2];
    const p = this.tmp.copy(best.normal).scale(best.dist);
    const [l0, l1, l2] = barycentric(p, v0.w, v1.w, v2.w);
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

  /** Grows the GJK simplex into a tetrahedron that contains the origin. */
  private buildTetrahedron(A: SupportFunction, B: SupportFunction): boolean {
    const vs = this.verts;
    const axes = [new Vec3(1, 0, 0), new Vec3(-1, 0, 0), new Vec3(0, 1, 0), new Vec3(0, -1, 0), new Vec3(0, 0, 1), new Vec3(0, 0, -1)];
    if (vs.length === 0) {
      const sv = new SimplexVertex();
      this.supportVertex(A, B, axes[0], sv);
      vs.push(sv);
    }
    if (vs.length === 1) {
      for (const ax of axes) {
        const sv = new SimplexVertex();
        this.supportVertex(A, B, ax, sv);
        if (sv.w.distanceSqTo(vs[0].w) > 1e-18) {
          vs.push(sv);
          break;
        }
      }
      if (vs.length < 2) return false;
    }
    if (vs.length === 2) {
      const d = Vec3.sub(vs[1].w, vs[0].w).normalize();
      // Search along directions perpendicular to the segment.
      const t1 = new Vec3(), t2 = new Vec3();
      Vec3.computeBasis(d, t1, t2);
      const dirs = [t1, t2, t1.clone().negate(), t2.clone().negate()];
      for (const dir of dirs) {
        const sv = new SimplexVertex();
        this.supportVertex(A, B, dir, sv);
        const off = Vec3.sub(sv.w, vs[0].w).cross(d).lengthSq();
        if (off > 1e-18) {
          vs.push(sv);
          break;
        }
      }
      if (vs.length < 3) return false;
    }
    if (vs.length === 3) {
      const n = Vec3.cross(Vec3.sub(vs[1].w, vs[0].w), Vec3.sub(vs[2].w, vs[0].w));
      if (n.lengthSq() < 1e-30) return false;
      n.normalize();
      for (const dir of [n, n.clone().negate()]) {
        const sv = new SimplexVertex();
        this.supportVertex(A, B, dir, sv);
        if (Math.abs(Vec3.sub(sv.w, vs[0].w).dot(n)) > 1e-9) {
          vs.push(sv);
          break;
        }
      }
      if (vs.length < 4) return false;
    }
    return true;
  }

  private makeFace(i0: number, i1: number, i2: number): EpaFace | null {
    const a = this.verts[i0].w, b = this.verts[i1].w, c = this.verts[i2].w;
    const n = Vec3.cross(Vec3.sub(b, a), Vec3.sub(c, a));
    const len = n.length();
    if (len < 1e-30) return null;
    n.scale(1 / len);
    return { i0, i1, i2, normal: n, dist: n.dot(a), alive: true };
  }

  private initFaces(): boolean {
    const v = this.verts;
    // Orient the tetrahedron so faces point outward.
    const d = Vec3.cross(Vec3.sub(v[1].w, v[0].w), Vec3.sub(v[2].w, v[0].w)).dot(Vec3.sub(v[3].w, v[0].w));
    if (Math.abs(d) < 1e-30) return false;
    const tris = d < 0 ? [[0, 1, 2], [0, 3, 1], [0, 2, 3], [1, 3, 2]] : [[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]];
    for (const [a, b, c] of tris) {
      const f = this.makeFace(a, b, c);
      if (!f) return false;
      this.faces.push(f);
    }
    // The origin must be inside (or on) the tetrahedron.
    for (const f of this.faces) if (f.dist < -1e-9) return false;
    return true;
  }

  private expand(newIndex: number): boolean {
    const w = this.verts[newIndex].w;
    // Collect horizon edges of faces visible from w.
    const edges: Array<[number, number]> = [];
    const addEdge = (a: number, b: number): void => {
      for (let i = 0; i < edges.length; i++) {
        if (edges[i][0] === b && edges[i][1] === a) {
          edges.splice(i, 1);
          return;
        }
      }
      edges.push([a, b]);
    };
    let removed = 0;
    for (const f of this.faces) {
      if (!f.alive) continue;
      const p = this.verts[f.i0].w;
      if (f.normal.x * (w.x - p.x) + f.normal.y * (w.y - p.y) + f.normal.z * (w.z - p.z) > 0) {
        f.alive = false;
        removed++;
        addEdge(f.i0, f.i1);
        addEdge(f.i1, f.i2);
        addEdge(f.i2, f.i0);
      }
    }
    if (removed === 0) return false;
    for (const [a, b] of edges) {
      const f = this.makeFace(a, b, newIndex);
      if (f) this.faces.push(f);
    }
    // Drop dead faces now and then to keep the list short.
    if (this.faces.length > 256) this.faces = this.faces.filter((f) => f.alive);
    return true;
  }
}

/** Barycentric coordinates of p (assumed in the plane) with respect to triangle (a, b, c). */
function barycentric(p: Vec3, a: Vec3, b: Vec3, c: Vec3): [number, number, number] {
  const v0x = b.x - a.x, v0y = b.y - a.y, v0z = b.z - a.z;
  const v1x = c.x - a.x, v1y = c.y - a.y, v1z = c.z - a.z;
  const v2x = p.x - a.x, v2y = p.y - a.y, v2z = p.z - a.z;
  const d00 = v0x * v0x + v0y * v0y + v0z * v0z;
  const d01 = v0x * v1x + v0y * v1y + v0z * v1z;
  const d11 = v1x * v1x + v1y * v1y + v1z * v1z;
  const d20 = v2x * v0x + v2y * v0y + v2z * v0z;
  const d21 = v2x * v1x + v2y * v1y + v2z * v1z;
  const denom = d00 * d11 - d01 * d01;
  if (Math.abs(denom) < 1e-300) return [1, 0, 0];
  const v = (d11 * d20 - d01 * d21) / denom;
  const w = (d00 * d21 - d01 * d20) / denom;
  return [1 - v - w, v, w];
}

export const epa = new EPA();
