import { Vec3 } from '../math/vec3.js';

/** A contact point produced by the narrowphase, in world space. */
export class RawContact {
  /** Point on the surface of A. */
  readonly pointA = new Vec3();
  /** Point on the surface of B. */
  readonly pointB = new Vec3();
  /** Signed distance along the normal: negative when penetrating. */
  separation = 0;
  /** Feature id used to match points across frames. */
  id = 0;
}

/** Up to a few contact points that share one normal. */
export class RawManifold {
  /** Unit normal pointing from A to B. */
  readonly normal = new Vec3();
  readonly points: RawContact[] = [];
  count = 0;
  /** Identifies the sub-shape pair (compound child, triangle) this manifold belongs to. */
  subKey = 0;

  reset(subKey: number): void {
    this.count = 0;
    this.subKey = subKey;
    this.normal.setZero();
  }

  addPoint(): RawContact {
    if (this.count === this.points.length) this.points.push(new RawContact());
    return this.points[this.count++];
  }
}

/**
 * Collects manifolds for one body pair. Collision routines are written for
 * an (A, B) order; when the dispatcher swaps the shapes it sets `flipped`,
 * and the collector swaps points and negates normals so the stored result is
 * always in the pair's own order.
 */
export class ManifoldCollector {
  readonly manifolds: RawManifold[] = [];
  count = 0;
  flipped = false;
  /** Prefix for sub keys, extended by compound and mesh dispatch. */
  subKeyPrefix = 0;

  clear(): void {
    this.count = 0;
    this.flipped = false;
    this.subKeyPrefix = 0;
  }

  begin(localKey: number): RawManifold {
    if (this.count === this.manifolds.length) this.manifolds.push(new RawManifold());
    const m = this.manifolds[this.count++];
    m.reset(this.subKeyPrefix * 134217728 + localKey); // 2^27 triangle ids per prefix
    return m;
  }

  /** Discards the last manifold (used when it ended up with no points). */
  cancel(m: RawManifold): void {
    if (this.count > 0 && this.manifolds[this.count - 1] === m) this.count--;
  }

  setNormal(m: RawManifold, n: Vec3): void {
    if (this.flipped) m.normal.copy(n).negate();
    else m.normal.copy(n);
  }

  /** Adds a point given in the routine's (A, B) order. */
  add(m: RawManifold, pA: Vec3, pB: Vec3, separation: number, id: number): void {
    const c = m.addPoint();
    if (this.flipped) {
      c.pointA.copy(pB);
      c.pointB.copy(pA);
    } else {
      c.pointA.copy(pA);
      c.pointB.copy(pB);
    }
    c.separation = separation;
    c.id = id;
  }

  /** Finishes a manifold: drops it if empty, reduces it to 4 points if larger. */
  end(m: RawManifold): void {
    if (m.count === 0) {
      this.cancel(m);
      return;
    }
    if (m.count > 4) reduceManifold(m);
  }
}

const _t1 = new Vec3();
const _t2 = new Vec3();

/**
 * Keeps 4 points that cover the contact area well: an extreme point, the
 * point farthest from it, and the two points that make the largest triangles
 * on each side of that pair.
 */
export function reduceManifold(m: RawManifold): void {
  const pts = m.points;
  const n = m.normal;
  // Start from the extreme point along a tangent direction rather than the
  // deepest point: depths of nearly flat contacts flicker from step to step,
  // while the extreme points of the contact area move smoothly. That keeps
  // the chosen set (and warm starting) stable.
  Vec3.computeBasis(n, _t1, _t2);
  let i0 = 0;
  let bestT = -Infinity;
  for (let i = 0; i < m.count; i++) {
    const d = pts[i].pointB.dot(_t1) + pts[i].pointB.dot(_t2) * 1e-3;
    if (d > bestT) {
      bestT = d;
      i0 = i;
    }
  }
  let i1 = -1;
  let best = -1;
  for (let i = 0; i < m.count; i++) {
    if (i === i0) continue;
    const d = pts[i].pointB.distanceSqTo(pts[i0].pointB);
    if (d > best) {
      best = d;
      i1 = i;
    }
  }
  const a = pts[i0].pointB, b = pts[i1].pointB;
  let i2 = -1, i3 = -1;
  let maxA = 0, minA = 0;
  for (let i = 0; i < m.count; i++) {
    if (i === i0 || i === i1) continue;
    _t1.subVectors(b, a);
    _t2.subVectors(pts[i].pointB, a);
    const area = _t1.cross(_t2).dot(n);
    if (area > maxA) {
      maxA = area;
      i2 = i;
    }
    if (area < minA) {
      minA = area;
      i3 = i;
    }
  }
  _keep[0] = i0;
  _keep[1] = i1;
  let nk = 2;
  if (i2 >= 0) _keep[nk++] = i2;
  if (i3 >= 0) _keep[nk++] = i3;
  // Copy the kept points into scratch, then back to the front.
  for (let k = 0; k < nk; k++) {
    const src = pts[_keep[k]], dst = _scratch[k];
    dst.pointA.copy(src.pointA);
    dst.pointB.copy(src.pointB);
    dst.separation = src.separation;
    dst.id = src.id;
  }
  for (let k = 0; k < nk; k++) {
    const src = _scratch[k], dst = pts[k];
    dst.pointA.copy(src.pointA);
    dst.pointB.copy(src.pointB);
    dst.separation = src.separation;
    dst.id = src.id;
  }
  m.count = nk;
}

const _keep = [0, 0, 0, 0];
const _scratch = [new RawContact(), new RawContact(), new RawContact(), new RawContact()];

/** Combines integers into a 31-bit feature id. */
export function featureId(a: number, b: number, c: number, d: number): number {
  let h = 0x811c9dc5;
  h = Math.imul(h ^ a, 0x01000193);
  h = Math.imul(h ^ b, 0x01000193);
  h = Math.imul(h ^ c, 0x01000193);
  h = Math.imul(h ^ d, 0x01000193);
  return h >>> 1;
}
