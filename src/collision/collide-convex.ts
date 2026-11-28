import { Vec3 } from '../math/vec3.js';
import { Mat3 } from '../math/mat3.js';
import type { Transform } from '../math/transform.js';
import { ConvexShape, ShapeType } from '../shapes/shape.js';
import type { SphereShape } from '../shapes/sphere.js';
import type { BoxShape } from '../shapes/box.js';
import type { CapsuleShape } from '../shapes/capsule.js';
import { GJK, GjkResult } from './gjk.js';
import { EPA, EpaResult } from './epa.js';
import { TransformedConvex } from './support.js';
import { ManifoldCollector, featureId } from './manifold.js';
import { buildConvexManifold } from './clip.js';

const gjk = new GJK();
const epa = new EPA();
const gjkRes = new GjkResult();
const epaRes = new EpaResult();
const proxyA = new TransformedConvex();
const proxyB = new TransformedConvex();
const _n = new Vec3();
const _pA = new Vec3();
const _pB = new Vec3();
const _tmp = new Vec3();
const _tmp2 = new Vec3();

/**
 * Collides two convex shapes and adds at most one manifold to `out`.
 * `margin` is the speculative distance: points closer than this are kept
 * even if the shapes do not touch yet.
 */
export function collideConvex(
  A: ConvexShape, tA: Transform, B: ConvexShape, tB: Transform,
  margin: number, out: ManifoldCollector, subKey: number,
): void {
  const ta = A.type, tb = B.type;
  if (ta === ShapeType.Sphere) {
    if (tb === ShapeType.Sphere) return sphereSphere(A as SphereShape, tA, B as SphereShape, tB, margin, out, subKey);
    if (tb === ShapeType.Box) return sphereBox(A as SphereShape, tA, B as BoxShape, tB, margin, out, subKey, false);
    if (tb === ShapeType.Capsule) return sphereCapsule(A as SphereShape, tA, B as CapsuleShape, tB, margin, out, subKey, false);
  } else if (ta === ShapeType.Box) {
    if (tb === ShapeType.Sphere) return sphereBox(B as SphereShape, tB, A as BoxShape, tA, margin, out, subKey, true);
    if (tb === ShapeType.Box) return boxBox(A as BoxShape, tA, B as BoxShape, tB, margin, out, subKey);
  } else if (ta === ShapeType.Capsule) {
    if (tb === ShapeType.Capsule) return capsuleCapsule(A as CapsuleShape, tA, B as CapsuleShape, tB, margin, out, subKey);
    if (tb === ShapeType.Sphere) return sphereCapsule(B as SphereShape, tB, A as CapsuleShape, tA, margin, out, subKey, true);
  }
  collideGeneric(A, tA, B, tB, margin, out, subKey);
}

/** GJK on the cores, EPA when the cores overlap, then feature clipping. */
export function collideGeneric(
  A: ConvexShape, tA: Transform, B: ConvexShape, tB: Transform,
  margin: number, out: ManifoldCollector, subKey: number,
): void {
  proxyA.set(A, tA, true);
  proxyB.set(B, tB, true);
  const rA = A.radius, rB = B.radius;
  gjk.distance(proxyA, proxyB, gjkRes);
  let sep: number;
  if (!gjkRes.overlap && gjkRes.distance > 1e-6) {
    if (gjkRes.distance > rA + rB + margin) return;
    _n.copy(gjkRes.normal);
    sep = gjkRes.distance - rA - rB;
    _pA.copy(gjkRes.pointA).addScaled(_n, rA);
    _pB.copy(gjkRes.pointB).addScaled(_n, -rB);
  } else {
    epa.penetration(proxyA, proxyB, gjkRes, epaRes);
    if (!epaRes.ok) {
      // Touching or degenerate: use the center direction and zero depth.
      _n.subVectors(tB.position, tA.position);
      if (_n.lengthSq() < 1e-20) _n.set(0, 1, 0);
      _n.normalize();
      sep = -rA - rB;
      _pA.copy(gjkRes.pointA).addScaled(_n, rA);
      _pB.copy(gjkRes.pointB).addScaled(_n, -rB);
    } else {
      _n.copy(epaRes.normal);
      sep = -epaRes.depth - rA - rB;
      _pA.copy(epaRes.pointA).addScaled(_n, rA);
      _pB.copy(epaRes.pointB).addScaled(_n, -rB);
    }
  }
  buildConvexManifold(A, tA, B, tB, _n, sep, _pA, _pB, margin, out, subKey);
}

function sphereSphere(A: SphereShape, tA: Transform, B: SphereShape, tB: Transform, margin: number, out: ManifoldCollector, subKey: number): void {
  const d = _n.subVectors(tB.position, tA.position);
  const dist = d.length();
  const sep = dist - A.radius - B.radius;
  if (sep > margin) return;
  if (dist > 1e-12) d.scale(1 / dist);
  else d.set(0, 1, 0);
  const m = out.begin(subKey);
  out.setNormal(m, d);
  _pA.copy(tA.position).addScaled(d, A.radius);
  _pB.copy(tB.position).addScaled(d, -B.radius);
  out.add(m, _pA, _pB, sep, 0);
  out.end(m);
}

/** Sphere against box. With `flip`, the box is the pair's A and the sphere is B. */
function sphereBox(
  S: SphereShape, tS: Transform, Bx: BoxShape, tB: Transform,
  margin: number, out: ManifoldCollector, subKey: number, flip: boolean,
): void {
  const c = tB.applyInversePoint(tS.position, _tmp);
  const h = Bx.halfExtents;
  const cx = Math.max(-h.x, Math.min(h.x, c.x));
  const cy = Math.max(-h.y, Math.min(h.y, c.y));
  const cz = Math.max(-h.z, Math.min(h.z, c.z));
  const closest = _tmp2.set(cx, cy, cz);
  const local = _n;
  let sep: number;
  let fid: number;
  if (closest.equals(c)) {
    // Center inside the box: push out through the nearest face.
    const dx = h.x - Math.abs(c.x), dy = h.y - Math.abs(c.y), dz = h.z - Math.abs(c.z);
    if (dx <= dy && dx <= dz) {
      local.set(c.x >= 0 ? 1 : -1, 0, 0);
      closest.x = c.x >= 0 ? h.x : -h.x;
      sep = -dx - S.radius;
      fid = 1;
    } else if (dy <= dz) {
      local.set(0, c.y >= 0 ? 1 : -1, 0);
      closest.y = c.y >= 0 ? h.y : -h.y;
      sep = -dy - S.radius;
      fid = 2;
    } else {
      local.set(0, 0, c.z >= 0 ? 1 : -1);
      closest.z = c.z >= 0 ? h.z : -h.z;
      sep = -dz - S.radius;
      fid = 3;
    }
  } else {
    local.subVectors(c, closest);
    const dist = local.length();
    sep = dist - S.radius;
    if (sep > margin) return;
    local.scale(1 / dist);
    fid = 0;
  }
  if (sep > margin) return;
  // local is the box-to-sphere normal in box space.
  const nWorld = tB.applyDirection(local, _n);
  const onBox = tB.applyPoint(closest, _pB);
  const onSphere = _pA.copy(tS.position).addScaled(nWorld, -S.radius);
  const m = out.begin(subKey);
  if (flip) {
    // A = box, B = sphere: normal from box to sphere.
    out.setNormal(m, nWorld);
    out.add(m, onBox, onSphere, sep, fid);
  } else {
    _tmp.copy(nWorld).negate();
    out.setNormal(m, _tmp);
    out.add(m, onSphere, onBox, sep, fid);
  }
  out.end(m);
}

const _segA0 = new Vec3();
const _segA1 = new Vec3();
const _segB0 = new Vec3();
const _segB1 = new Vec3();
const _cA = new Vec3();
const _cB = new Vec3();

function capsuleSegment(C: CapsuleShape, t: Transform, p0: Vec3, p1: Vec3): void {
  p0.set(0, -C.halfHeight, 0);
  p1.set(0, C.halfHeight, 0);
  t.applyPoint(p0, p0);
  t.applyPoint(p1, p1);
}

function sphereCapsule(
  S: SphereShape, tS: Transform, C: CapsuleShape, tC: Transform,
  margin: number, out: ManifoldCollector, subKey: number, flip: boolean,
): void {
  capsuleSegment(C, tC, _segA0, _segA1);
  closestPointOnSegment(tS.position, _segA0, _segA1, _cB);
  const d = _n.subVectors(_cB, tS.position); // sphere -> capsule
  const dist = d.length();
  const sep = dist - S.radius - C.radius;
  if (sep > margin) return;
  if (dist > 1e-12) d.scale(1 / dist);
  else d.set(0, 1, 0);
  _pA.copy(tS.position).addScaled(d, S.radius);
  _pB.copy(_cB).addScaled(d, -C.radius);
  const m = out.begin(subKey);
  if (flip) {
    _tmp.copy(d).negate();
    out.setNormal(m, _tmp);
    out.add(m, _pB, _pA, sep, 0);
  } else {
    out.setNormal(m, d);
    out.add(m, _pA, _pB, sep, 0);
  }
  out.end(m);
}

function capsuleCapsule(A: CapsuleShape, tA: Transform, B: CapsuleShape, tB: Transform, margin: number, out: ManifoldCollector, subKey: number): void {
  capsuleSegment(A, tA, _segA0, _segA1);
  capsuleSegment(B, tB, _segB0, _segB1);
  closestPointsSegments(_segA0, _segA1, _segB0, _segB1, _cA, _cB);
  const d = _n.subVectors(_cB, _cA);
  const dist = d.length();
  const sep = dist - A.radius - B.radius;
  if (sep > margin) return;
  if (dist > 1e-9) d.scale(1 / dist);
  else {
    // Segments intersect: use a direction perpendicular to both.
    _tmp.subVectors(_segA1, _segA0);
    _tmp2.subVectors(_segB1, _segB0);
    d.crossVectors(_tmp, _tmp2);
    if (d.lengthSq() < 1e-20) d.set(0, 1, 0);
    d.normalize();
  }
  _pA.copy(_cA).addScaled(d, A.radius);
  _pB.copy(_cB).addScaled(d, -B.radius);
  // Let the clipper handle the parallel two-point case.
  buildConvexManifold(A, tA, B, tB, d, sep, _pA, _pB, margin, out, subKey);
}

// ---------------------------------------------------------------------------
// Box against box with the separating axis test.

const _rA = new Mat3();
const _rB = new Mat3();
const _axesA = [new Vec3(), new Vec3(), new Vec3()];
const _axesB = [new Vec3(), new Vec3(), new Vec3()];
const _d = new Vec3();
const _axis = new Vec3();
const _bestAxis = new Vec3();

/** Projected half size of a box (axes, half extents) onto unit axis ax. */
function project(axes: Vec3[], h: Vec3, ax: Vec3): number {
  return h.x * Math.abs(axes[0].dot(ax)) + h.y * Math.abs(axes[1].dot(ax)) + h.z * Math.abs(axes[2].dot(ax));
}

function boxBox(A: BoxShape, tA: Transform, B: BoxShape, tB: Transform, margin: number, out: ManifoldCollector, subKey: number): void {
  _rA.fromQuat(tA.rotation);
  _rB.fromQuat(tB.rotation);
  for (let i = 0; i < 3; i++) {
    _rA.getColumn(i, _axesA[i]);
    _rB.getColumn(i, _axesB[i]);
  }
  const hA = A.halfExtents, hB = B.halfExtents;
  const d = _d.subVectors(tB.position, tA.position);

  // Face axes of A and B.
  let faceSep = -Infinity;
  let faceIdx = -1;
  for (let i = 0; i < 6; i++) {
    const ax = i < 3 ? _axesA[i] : _axesB[i - 3];
    const s = Math.abs(d.dot(ax)) - project(_axesA, hA, ax) - project(_axesB, hB, ax);
    if (s > margin) return;
    // Small bias toward A's faces keeps the reference face stable.
    if (s > faceSep + (i >= 3 ? 1e-4 : 0)) {
      faceSep = s;
      faceIdx = i;
    }
  }
  // Edge axes.
  let edgeSep = -Infinity;
  let edgeI = -1, edgeJ = -1;
  for (let i = 0; i < 3; i++) {
    for (let j = 0; j < 3; j++) {
      _axis.crossVectors(_axesA[i], _axesB[j]);
      const len = _axis.length();
      if (len < 1e-6) continue;
      _axis.scale(1 / len);
      const s = Math.abs(d.dot(_axis)) - project(_axesA, hA, _axis) - project(_axesB, hB, _axis);
      if (s > margin) return;
      if (s > edgeSep) {
        edgeSep = s;
        edgeI = i;
        edgeJ = j;
      }
    }
  }
  const useEdge = edgeI >= 0 && edgeSep > faceSep + 0.05 * Math.abs(faceSep) + 1e-3;
  if (!useEdge) {
    _bestAxis.copy(faceIdx < 3 ? _axesA[faceIdx] : _axesB[faceIdx - 3]);
    if (_bestAxis.dot(d) < 0) _bestAxis.negate();
    // Fallback point: deepest support point of B along -n and its projection.
    B.supportCore(tB.applyInverseDirection(_tmp.copy(_bestAxis).negate(), _tmp), _pB);
    tB.applyPoint(_pB, _pB);
    _pA.copy(_pB).addScaled(_bestAxis, -faceSep);
    buildConvexManifold(A, tA, B, tB, _bestAxis, faceSep, _pA, _pB, margin, out, subKey);
    return;
  }
  // Edge-edge contact.
  _bestAxis.crossVectors(_axesA[edgeI], _axesB[edgeJ]).normalize();
  if (_bestAxis.dot(d) < 0) _bestAxis.negate();
  // Edge of A: the edge along axis edgeI on the side facing B.
  const cA = _cA.copy(tA.position);
  for (let k = 0; k < 3; k++) {
    if (k === edgeI) continue;
    const s = _axesA[k].dot(_bestAxis) >= 0 ? 1 : -1;
    cA.addScaled(_axesA[k], s * hA.get(k));
  }
  const cB = _cB.copy(tB.position);
  for (let k = 0; k < 3; k++) {
    if (k === edgeJ) continue;
    const s = _axesB[k].dot(_bestAxis) >= 0 ? -1 : 1;
    cB.addScaled(_axesB[k], s * hB.get(k));
  }
  _segA0.copy(cA).addScaled(_axesA[edgeI], -hA.get(edgeI));
  _segA1.copy(cA).addScaled(_axesA[edgeI], hA.get(edgeI));
  _segB0.copy(cB).addScaled(_axesB[edgeJ], -hB.get(edgeJ));
  _segB1.copy(cB).addScaled(_axesB[edgeJ], hB.get(edgeJ));
  closestPointsSegments(_segA0, _segA1, _segB0, _segB1, _pA, _pB);
  const m = out.begin(subKey);
  out.setNormal(m, _bestAxis);
  out.add(m, _pA, _pB, edgeSep, featureId(6, edgeI, edgeJ, 0));
  out.end(m);
}

// ---------------------------------------------------------------------------
// Segment helpers.

export function closestPointOnSegment(p: Vec3, a: Vec3, b: Vec3, out: Vec3): Vec3 {
  const abx = b.x - a.x, aby = b.y - a.y, abz = b.z - a.z;
  const len = abx * abx + aby * aby + abz * abz;
  let t = len > 0 ? ((p.x - a.x) * abx + (p.y - a.y) * aby + (p.z - a.z) * abz) / len : 0;
  t = Math.max(0, Math.min(1, t));
  return out.set(a.x + abx * t, a.y + aby * t, a.z + abz * t);
}

/** Closest points between segments p1-q1 and p2-q2 (Ericson 5.1.9). */
export function closestPointsSegments(p1: Vec3, q1: Vec3, p2: Vec3, q2: Vec3, c1: Vec3, c2: Vec3): void {
  const d1x = q1.x - p1.x, d1y = q1.y - p1.y, d1z = q1.z - p1.z;
  const d2x = q2.x - p2.x, d2y = q2.y - p2.y, d2z = q2.z - p2.z;
  const rx = p1.x - p2.x, ry = p1.y - p2.y, rz = p1.z - p2.z;
  const a = d1x * d1x + d1y * d1y + d1z * d1z;
  const e = d2x * d2x + d2y * d2y + d2z * d2z;
  const f = d2x * rx + d2y * ry + d2z * rz;
  let s: number, t: number;
  const EPS = 1e-14;
  if (a <= EPS && e <= EPS) {
    s = 0;
    t = 0;
  } else if (a <= EPS) {
    s = 0;
    t = Math.max(0, Math.min(1, f / e));
  } else {
    const c = d1x * rx + d1y * ry + d1z * rz;
    if (e <= EPS) {
      t = 0;
      s = Math.max(0, Math.min(1, -c / a));
    } else {
      const b = d1x * d2x + d1y * d2y + d1z * d2z;
      const denom = a * e - b * b;
      s = denom > EPS * a * e ? Math.max(0, Math.min(1, (b * f - c * e) / denom)) : 0.5;
      t = (b * s + f) / e;
      if (t < 0) {
        t = 0;
        s = Math.max(0, Math.min(1, -c / a));
      } else if (t > 1) {
        t = 1;
        s = Math.max(0, Math.min(1, (b - c) / a));
      }
    }
  }
  c1.set(p1.x + d1x * s, p1.y + d1y * s, p1.z + d1z * s);
  c2.set(p2.x + d2x * t, p2.y + d2y * t, p2.z + d2z * t);
}
