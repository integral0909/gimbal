import { Vec3 } from '../math/vec3.js';
import type { SupportFunction } from './support.js';

/** One vertex of the GJK simplex: w = a - b with the support points that made it. */
export class SimplexVertex {
  readonly w = new Vec3();
  readonly a = new Vec3();
  readonly b = new Vec3();
  /** Barycentric weight in the current closest point. */
  bary = 0;

  copy(v: SimplexVertex): this {
    this.w.copy(v.w);
    this.a.copy(v.a);
    this.b.copy(v.b);
    this.bary = v.bary;
    return this;
  }
}

export class GjkResult {
  /** True if the shapes overlap (the distance is zero). */
  overlap = false;
  /** Distance between the shapes, 0 when they overlap. */
  distance = 0;
  /** Closest point on A (world). */
  readonly pointA = new Vec3();
  /** Closest point on B (world). */
  readonly pointB = new Vec3();
  /** Unit vector from A to B when separated. */
  readonly normal = new Vec3();
  iterations = 0;
  /** Final simplex, used to seed EPA. */
  readonly simplex: SimplexVertex[] = [new SimplexVertex(), new SimplexVertex(), new SimplexVertex(), new SimplexVertex()];
  simplexCount = 0;
}

const MAX_ITERATIONS = 64;
const REL_TOLERANCE = 1e-7;
const ABS_TOLERANCE_SQ = 1e-24;

/**
 * Gilbert-Johnson-Keerthi distance between two convex sets given by support
 * functions. The simplex is reduced with the closest-feature method from
 * Ericson, "Real-Time Collision Detection", chapter 9.
 */
export class GJK {
  /**
   * Absolute distance tolerance in meters. GJK stops once the distance is
   * known to within about this much; curved shapes otherwise need many
   * iterations for digits nobody uses.
   */
  tolerance = 1e-5;
  private readonly s: SimplexVertex[] = [new SimplexVertex(), new SimplexVertex(), new SimplexVertex(), new SimplexVertex()];
  private count = 0;
  private readonly v = new Vec3();
  private readonly dir = new Vec3();
  private readonly tmp = new Vec3();
  private readonly best: SimplexVertex[] = [new SimplexVertex(), new SimplexVertex(), new SimplexVertex()];
  private readonly bestV = new Vec3();
  private readonly saved: SimplexVertex[] = [new SimplexVertex(), new SimplexVertex(), new SimplexVertex(), new SimplexVertex()];
  private readonly tmpVerts: SimplexVertex[] = [new SimplexVertex(), new SimplexVertex(), new SimplexVertex(), new SimplexVertex()];

  /**
   * Computes the distance. `initialDir` (optional) is a guess for the
   * direction from B to A, such as the separating axis from last frame.
   */
  distance(A: SupportFunction, B: SupportFunction, out: GjkResult, initialDir?: Vec3): GjkResult {
    const v = this.v;
    if (initialDir && initialDir.lengthSq() > 0) v.copy(initialDir);
    else {
      A.center(v);
      B.center(this.tmp);
      v.sub(this.tmp);
      if (v.lengthSq() < 1e-20) v.set(1, 0, 0);
    }
    this.count = 0;
    let vLenSq = Infinity;
    let iter = 0;
    out.overlap = false;
    for (; iter < MAX_ITERATIONS; iter++) {
      const sv = this.s[this.count];
      this.dir.copy(v).negate();
      A.support(this.dir, sv.a);
      B.support(v, sv.b);
      sv.w.subVectors(sv.a, sv.b);
      if (iter > 0) {
        // No more progress: v is (close to) the closest point.
        const vw = v.dot(sv.w);
        const gap = vLenSq - vw;
        if (gap <= REL_TOLERANCE * vLenSq || gap <= this.tolerance * Math.sqrt(vLenSq)) break;
        // Duplicate support point.
        let dup = false;
        for (let i = 0; i < this.count; i++) {
          if (this.s[i].w.distanceSqTo(sv.w) < 1e-24) dup = true;
        }
        if (dup) break;
      }
      this.count++;
      if (!this.closest(v)) {
        out.overlap = true;
        break;
      }
      const newLenSq = v.lengthSq();
      if (newLenSq < ABS_TOLERANCE_SQ) {
        out.overlap = true;
        break;
      }
      if (newLenSq >= vLenSq) {
        // Numerical stall; keep the previous answer.
        break;
      }
      vLenSq = newLenSq;
    }
    out.iterations = iter;
    // Closest points from barycentric weights.
    out.pointA.setZero();
    out.pointB.setZero();
    for (let i = 0; i < this.count; i++) {
      const sv = this.s[i];
      out.pointA.addScaled(sv.a, sv.bary);
      out.pointB.addScaled(sv.b, sv.bary);
    }
    out.simplexCount = this.count;
    for (let i = 0; i < this.count; i++) out.simplex[i].copy(this.s[i]);
    if (out.overlap) {
      out.distance = 0;
      out.normal.setZero();
    } else {
      out.normal.subVectors(out.pointB, out.pointA);
      out.distance = out.normal.length();
      if (out.distance > 0) out.normal.scale(1 / out.distance);
      else out.overlap = true;
    }
    return out;
  }

  /**
   * Replaces the simplex by the smallest sub-simplex that contains the point
   * closest to the origin, writes that point into v and sets barycentric
   * weights. Returns false if the origin is inside a tetrahedron.
   */
  private closest(v: Vec3): boolean {
    const s = this.s;
    switch (this.count) {
      case 1:
        s[0].bary = 1;
        v.copy(s[0].w);
        return true;
      case 2:
        this.closestSegment(0, 1, v);
        return true;
      case 3:
        this.closestTriangle(0, 1, 2, v);
        return true;
      default:
        return this.closestTetrahedron(v);
    }
  }

  /** Keeps up to three vertices (by index) with the given weights. Pass -1 for unused slots. */
  private setSimplex(i0: number, i1: number, i2: number, w0: number, w1: number, w2: number): void {
    const t = this.tmpVerts;
    const n = i1 < 0 ? 1 : i2 < 0 ? 2 : 3;
    t[0].copy(this.s[i0]);
    t[0].bary = w0;
    if (n > 1) {
      t[1].copy(this.s[i1]);
      t[1].bary = w1;
    }
    if (n > 2) {
      t[2].copy(this.s[i2]);
      t[2].bary = w2;
    }
    for (let i = 0; i < n; i++) this.s[i].copy(t[i]);
    this.count = n;
  }

  private closestSegment(i0: number, i1: number, v: Vec3): void {
    const a = this.s[i0].w, b = this.s[i1].w;
    const abx = b.x - a.x, aby = b.y - a.y, abz = b.z - a.z;
    const t = -(a.x * abx + a.y * aby + a.z * abz);
    const len = abx * abx + aby * aby + abz * abz;
    if (t <= 0 || len === 0) {
      this.setSimplex(i0, -1, -1, 1, 0, 0);
      v.copy(this.s[0].w);
      return;
    }
    if (t >= len) {
      this.setSimplex(i1, -1, -1, 1, 0, 0);
      v.copy(this.s[0].w);
      return;
    }
    const u = t / len;
    this.setSimplex(i0, i1, -1, 1 - u, u, 0);
    v.copy(this.s[0].w).scale(1 - u).addScaled(this.s[1].w, u);
  }

  /** Closest point on triangle (i0, i1, i2) to the origin (Ericson 5.1.5). */
  private closestTriangle(i0: number, i1: number, i2: number, v: Vec3): number {
    const a = this.s[i0].w, b = this.s[i1].w, c = this.s[i2].w;
    const abx = b.x - a.x, aby = b.y - a.y, abz = b.z - a.z;
    const acx = c.x - a.x, acy = c.y - a.y, acz = c.z - a.z;
    // ap = -a
    const d1 = -(abx * a.x + aby * a.y + abz * a.z);
    const d2 = -(acx * a.x + acy * a.y + acz * a.z);
    if (d1 <= 0 && d2 <= 0) {
      this.setSimplex(i0, -1, -1, 1, 0, 0);
      v.copy(this.s[0].w);
      return v.lengthSq();
    }
    const d3 = -(abx * b.x + aby * b.y + abz * b.z);
    const d4 = -(acx * b.x + acy * b.y + acz * b.z);
    if (d3 >= 0 && d4 <= d3) {
      this.setSimplex(i1, -1, -1, 1, 0, 0);
      v.copy(this.s[0].w);
      return v.lengthSq();
    }
    const vc = d1 * d4 - d3 * d2;
    if (vc <= 0 && d1 >= 0 && d3 <= 0) {
      const t = d1 / (d1 - d3);
      this.setSimplex(i0, i1, -1, 1 - t, t, 0);
      v.copy(this.s[0].w).scale(1 - t).addScaled(this.s[1].w, t);
      return v.lengthSq();
    }
    const d5 = -(abx * c.x + aby * c.y + abz * c.z);
    const d6 = -(acx * c.x + acy * c.y + acz * c.z);
    if (d6 >= 0 && d5 <= d6) {
      this.setSimplex(i2, -1, -1, 1, 0, 0);
      v.copy(this.s[0].w);
      return v.lengthSq();
    }
    const vb = d5 * d2 - d1 * d6;
    if (vb <= 0 && d2 >= 0 && d6 <= 0) {
      const t = d2 / (d2 - d6);
      this.setSimplex(i0, i2, -1, 1 - t, t, 0);
      v.copy(this.s[0].w).scale(1 - t).addScaled(this.s[1].w, t);
      return v.lengthSq();
    }
    const va = d3 * d6 - d5 * d4;
    if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0) {
      const t = (d4 - d3) / (d4 - d3 + (d5 - d6));
      this.setSimplex(i1, i2, -1, 1 - t, t, 0);
      v.copy(this.s[0].w).scale(1 - t).addScaled(this.s[1].w, t);
      return v.lengthSq();
    }
    const sum = va + vb + vc;
    if (sum === 0) {
      // Degenerate triangle: fall back to the best edge.
      this.setSimplex(i0, i1, -1, 0.5, 0.5, 0);
      this.count = 2;
      this.closestSegment(0, 1, v);
      return v.lengthSq();
    }
    const denom = 1 / sum;
    const vv = vb * denom, ww = vc * denom;
    this.setSimplex(i0, i1, i2, 1 - vv - ww, vv, ww);
    const s = this.s;
    v.copy(s[0].w).scale(s[0].bary).addScaled(s[1].w, s[1].bary).addScaled(s[2].w, s[2].bary);
    return v.lengthSq();
  }

  private closestTetrahedron(v: Vec3): boolean {
    const s = this.s;
    // closestTriangle rewrites the simplex, so work from a saved copy.
    const saved = this.saved;
    for (let q = 0; q < 4; q++) saved[q].copy(s[q]);
    const best = this.best;
    let bestDist = Infinity;
    let bestCount = 0;
    let outsideAny = false;
    for (let f = 0; f < 4; f++) {
      const i = TET_FACES[f * 4], j = TET_FACES[f * 4 + 1], k = TET_FACES[f * 4 + 2], opp = TET_FACES[f * 4 + 3];
      if (!originOutsidePlane(saved[i].w, saved[j].w, saved[k].w, saved[opp].w)) continue;
      outsideAny = true;
      for (let q = 0; q < 4; q++) s[q].copy(saved[q]);
      this.count = 4;
      const d = this.closestTriangle(i, j, k, v);
      if (d < bestDist) {
        bestDist = d;
        this.bestV.copy(v);
        bestCount = this.count;
        for (let q = 0; q < this.count; q++) best[q].copy(s[q]);
      }
    }
    if (!outsideAny || bestCount === 0) {
      for (let q = 0; q < 4; q++) s[q].copy(saved[q]);
      this.count = 4;
      return false;
    }
    for (let q = 0; q < bestCount; q++) s[q].copy(best[q]);
    this.count = bestCount;
    v.copy(this.bestV);
    return true;
  }
}

const TET_FACES = [0, 1, 2, 3, 0, 2, 3, 1, 0, 3, 1, 2, 1, 3, 2, 0];

/** True if the origin and d are on opposite sides of plane (a, b, c). */
function originOutsidePlane(a: Vec3, b: Vec3, c: Vec3, d: Vec3): boolean {
  const abx = b.x - a.x, aby = b.y - a.y, abz = b.z - a.z;
  const acx = c.x - a.x, acy = c.y - a.y, acz = c.z - a.z;
  const nx = aby * acz - abz * acy, ny = abz * acx - abx * acz, nz = abx * acy - aby * acx;
  const signP = -(a.x * nx + a.y * ny + a.z * nz);
  const signD = (d.x - a.x) * nx + (d.y - a.y) * ny + (d.z - a.z) * nz;
  if (signD * signD < 1e-30) return true; // degenerate tetrahedron: treat as outside
  return signP * signD < 0;
}

/** Shared instance for single-threaded use. */
export const gjk = new GJK();
