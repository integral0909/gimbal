import { Vec3 } from '../math/vec3.js';
import type { Transform } from '../math/transform.js';
import { SupportFeature } from '../shapes/shape.js';
import type { ConvexShape } from '../shapes/shape.js';
import { ManifoldCollector, featureId } from './manifold.js';

/** A polygon vertex being clipped, with an id that names where it came from. */
class ClipVertex {
  readonly p = new Vec3();
  id = 0;
}

class ClipBuffer {
  readonly v: ClipVertex[] = [];
  count = 0;

  clear(): void {
    this.count = 0;
  }

  push(p: Vec3, id: number): void {
    if (this.count === this.v.length) this.v.push(new ClipVertex());
    const c = this.v[this.count++];
    c.p.copy(p);
    c.id = id;
  }
}

const featA = new SupportFeature();
const featB = new SupportFeature();
const worldA: Vec3[] = [];
const worldB: Vec3[] = [];
const bufIn = new ClipBuffer();
const bufOut = new ClipBuffer();
const _ld = new Vec3();
const _n = new Vec3();
const _nRef = new Vec3();
const _axis = new Vec3();
const _e = new Vec3();
const _s = new Vec3();
const _tmp = new Vec3();
const _q = new Vec3();
const _pRef = new Vec3();
const _pA = new Vec3();
const _pB = new Vec3();

function toWorld(f: SupportFeature, t: Transform, out: Vec3[]): void {
  while (out.length < f.count) out.push(new Vec3());
  for (let i = 0; i < f.count; i++) t.applyPoint(f.points[i], out[i]);
}

/** Polygon normal by Newell's method (unnormalized result normalized at the end). */
function polygonNormal(pts: Vec3[], count: number, out: Vec3): Vec3 {
  out.setZero();
  for (let i = 0; i < count; i++) {
    const a = pts[i], b = pts[(i + 1) % count];
    out.x += (a.y - b.y) * (a.z + b.z);
    out.y += (a.z - b.z) * (a.x + b.x);
    out.z += (a.x - b.x) * (a.y + b.y);
  }
  return out.normalize();
}

/**
 * Keeps the part of `input` on the inner side of the plane through `p` with
 * outward normal `s`. New vertices made by cutting edge k get id
 * 1000 + plane * 64 + k so they stay stable while the configuration does.
 */
function clipAgainstPlane(input: ClipBuffer, output: ClipBuffer, p: Vec3, s: Vec3, planeIndex: number): void {
  output.clear();
  const n = input.count;
  if (n === 0) return;
  if (n === 1) {
    const v = input.v[0];
    if (_tmp.subVectors(v.p, p).dot(s) <= 0) output.push(v.p, v.id);
    return;
  }
  // A segment is clipped once, not as a closed loop.
  const loops = n === 2 ? 1 : n;
  if (n === 2) {
    const a = input.v[0], b = input.v[1];
    const da = _tmp.subVectors(a.p, p).dot(s);
    const db = _tmp.subVectors(b.p, p).dot(s);
    if (da <= 0) output.push(a.p, a.id);
    if (da * db < 0) {
      const t = da / (da - db);
      _q.lerpVectors(a.p, b.p, t);
      output.push(_q, 1000 + planeIndex * 64 + (da <= 0 ? 1 : 0));
    }
    if (db <= 0) output.push(b.p, b.id);
    return;
  }
  for (let i = 0; i < loops; i++) {
    const a = input.v[i];
    const b = input.v[(i + 1) % n];
    const da = _tmp.subVectors(a.p, p).dot(s);
    const db = _tmp.subVectors(b.p, p).dot(s);
    if (da <= 0) output.push(a.p, a.id);
    if (da * db < 0) {
      const t = da / (da - db);
      _q.lerpVectors(a.p, b.p, t);
      output.push(_q, 1000 + planeIndex * 64 + (i % 64));
    }
  }
}

/**
 * Builds a contact manifold for two convex shapes given a contact normal
 * (from A to B) and one known contact point from GJK/EPA.
 *
 * It takes the feature of each core that faces the other (face, edge or
 * vertex), picks the face best aligned with the normal as the reference,
 * clips the other feature against the reference side planes (projected along
 * the normal), and measures each remaining point's distance to the reference
 * plane along the normal. If that yields nothing, the single known point is used.
 */
export function buildConvexManifold(
  A: ConvexShape, tA: Transform,
  B: ConvexShape, tB: Transform,
  normal: Vec3, separation: number,
  pointA: Vec3, pointB: Vec3,
  margin: number,
  out: ManifoldCollector,
  subKey: number,
): void {
  const n = _n.copy(normal);
  tA.applyInverseDirection(n, _ld);
  A.supportFeature(_ld, featA);
  _tmp.copy(n).negate();
  tB.applyInverseDirection(_tmp, _ld);
  B.supportFeature(_ld, featB);
  const m = out.begin(subKey);
  out.setNormal(m, n);
  const rA = A.radius, rB = B.radius;

  if (featA.count >= 2 && featB.count >= 2) {
    toWorld(featA, tA, worldA);
    toWorld(featB, tB, worldB);
    // Choose the reference feature: a polygon, the one most aligned with the normal.
    let refIsA: boolean;
    let alignA = -1, alignB = -1;
    if (featA.count >= 3) alignA = polygonNormal(worldA, featA.count, _nRef).dot(n);
    if (featB.count >= 3) alignB = -polygonNormal(worldB, featB.count, _nRef).dot(n);
    if (alignA < 0 && alignB < 0) {
      // Two segments.
      segmentSegment(worldA, worldB, n, separation, rA, rB, pointA, pointB, margin, out, m);
      out.end(m);
      return;
    }
    refIsA = alignA >= alignB;
    const refPts = refIsA ? worldA : worldB;
    const refCount = refIsA ? featA.count : featB.count;
    const incPts = refIsA ? worldB : worldA;
    const incCount = refIsA ? featB.count : featA.count;
    polygonNormal(refPts, refCount, _nRef);
    // Projection axis points from the reference shape toward the incident one.
    const axis = _axis.copy(n);
    if (!refIsA) axis.negate();
    const denom = _nRef.dot(axis);
    if (denom > 0.2) {
      bufIn.clear();
      for (let i = 0; i < incCount; i++) bufIn.push(incPts[i], i);
      let src = bufIn, dst = bufOut;
      for (let i = 0; i < refCount && src.count > 0; i++) {
        const p0 = refPts[i];
        const p1 = refPts[(i + 1) % refCount];
        _e.subVectors(p1, p0);
        _s.crossVectors(_e, axis);
        clipAgainstPlane(src, dst, p0, _s, i);
        const t = src; src = dst; dst = t;
      }
      const rRef = refIsA ? rA : rB;
      const rInc = refIsA ? rB : rA;
      const p0 = refPts[0];
      const refFid = refIsA ? featA.id : featB.id;
      const incFid = refIsA ? featB.id : featA.id;
      for (let i = 0; i < src.count; i++) {
        const q = src.v[i].p;
        const t = _tmp.subVectors(q, p0).dot(_nRef) / denom;
        const sep = t - rRef - rInc;
        if (sep > margin) continue;
        // Core points, then surface points.
        _pRef.copy(q).addScaled(axis, -t + rRef);
        _q.copy(q).addScaled(axis, -rInc);
        const id = featureId(refIsA ? 1 : 2, refFid, incFid, src.v[i].id);
        if (refIsA) out.add(m, _pRef, _q, sep, id);
        else out.add(m, _q, _pRef, sep, id);
      }
      if (m.count > 0) {
        out.end(m);
        return;
      }
    }
  }
  // Fallback: the single point from GJK / EPA.
  if (separation <= margin) out.add(m, pointA, pointB, separation, featureId(3, featA.id, featB.id, 0));
  out.end(m);
}

const _dA = new Vec3();
const _dB = new Vec3();
const _c = new Vec3();

/** Two segments: two points if they are nearly parallel and overlap, else the given point. */
function segmentSegment(
  a: Vec3[], b: Vec3[], n: Vec3, separation: number, rA: number, rB: number,
  pointA: Vec3, pointB: Vec3, margin: number, out: ManifoldCollector,
  m: ReturnType<ManifoldCollector['begin']>,
): void {
  const dA = _dA.subVectors(a[1], a[0]);
  const dB = _dB.subVectors(b[1], b[0]);
  const lenA = dA.length(), lenB = dB.length();
  if (lenA > 1e-9 && lenB > 1e-9) {
    const cross = _c.crossVectors(dA, dB).length() / (lenA * lenB);
    if (cross < 0.05) {
      // Parallel: project B's ends onto A and keep the overlap.
      dA.scale(1 / lenA);
      let t0 = _tmp.subVectors(b[0], a[0]).dot(dA);
      let t1 = _tmp.subVectors(b[1], a[0]).dot(dA);
      if (t0 > t1) { const t = t0; t0 = t1; t1 = t; }
      const lo = Math.max(0, t0), hi = Math.min(lenA, t1);
      if (hi - lo > 1e-6) {
        for (let k = 0; k < 2; k++) {
          const s = k === 0 ? lo : hi;
          _pA.copy(a[0]).addScaled(dA, s);
          // Closest point on B's segment.
          const u = Math.max(0, Math.min(1, _tmp.subVectors(_pA, b[0]).dot(dB) / (lenB * lenB)));
          _pB.copy(b[0]).addScaled(dB, u);
          const sep = _tmp.subVectors(_pB, _pA).dot(n) - rA - rB;
          if (sep > margin) continue;
          _pA.addScaled(n, rA);
          _pB.addScaled(n, -rB);
          out.add(m, _pA, _pB, sep, featureId(4, k, 0, 0));
        }
        if (m.count > 0) return;
      }
    }
  }
  if (separation <= margin) out.add(m, pointA, pointB, separation, featureId(5, 0, 0, 0));
}
