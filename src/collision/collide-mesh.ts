import { Vec3 } from '../math/vec3.js';
import { AABB } from '../math/aabb.js';
import { Transform } from '../math/transform.js';
import type { ConvexShape } from '../shapes/shape.js';
import { EdgeType, TriangleShape } from '../shapes/triangle.js';
import type { TriangleSource } from '../shapes/triangle.js';
import { GJK, GjkResult } from './gjk.js';
import { EPA, EpaResult } from './epa.js';
import { TransformedConvex } from './support.js';
import { ManifoldCollector } from './manifold.js';
import { buildConvexManifold } from './clip.js';

const gjk = new GJK();
const epa = new EPA();
const gjkRes = new GjkResult();
const epaRes = new EpaResult();
const proxyA = new TransformedConvex();
const proxyT = new TransformedConvex();
const identity = new Transform();
const tri = new TriangleShape();
const relT = new Transform();
const localBounds = new AABB();
const _n = new Vec3();
const _pA = new Vec3();
const _pB = new Vec3();
const _face = new Vec3();
const _tmp = new Vec3();
const _center = new Vec3();
const candidates: number[] = [];
const pushCandidate = (i: number): void => {
  candidates.push(i);
};

/** Cosine above which a contact normal already counts as the face normal. */
const FACE_COS = 1 - 1e-9;

/**
 * Collides a convex shape (A) with a triangle mesh or heightfield (B).
 * Each triangle near A gets its own manifold (sub key = triangle index).
 *
 * Internal edges: when the contact on a triangle lies on an edge or vertex
 * that is shared with a coplanar or concave neighbor, the normal GJK/EPA
 * found is replaced by the triangle's face normal. Without this, objects
 * sliding across a flat mesh catch on the triangle seams.
 */
export function collideConvexTriangles(
  A: ConvexShape, tA: Transform,
  mesh: TriangleSource, tB: Transform,
  margin: number, out: ManifoldCollector,
): void {
  // Bounds of A in mesh space.
  relT.relative(tB, tA);
  A.computeBounds(relT, localBounds);
  localBounds.expandByScalar(margin);
  candidates.length = 0;
  mesh.queryTriangles(localBounds, pushCandidate);
  if (candidates.length === 0) return;
  candidates.sort((a, b) => a - b);
  proxyA.set(A, tA, true);
  const rA = A.radius;
  for (const index of candidates) {
    mesh.getTriangle(index, tri);
    // Move the triangle to world space.
    tB.applyPoint(tri.a, tri.a);
    tB.applyPoint(tri.b, tri.b);
    tB.applyPoint(tri.c, tri.c);
    tB.applyDirection(tri.normal, tri.normal);
    collideTriangle(A, tA, rA, margin, out, index);
  }
}

function collideTriangle(A: ConvexShape, tA: Transform, rA: number, margin: number, out: ManifoldCollector, subKey: number): void {
  proxyT.set(tri, identity, true);
  gjk.distance(proxyA, proxyT, gjkRes);
  let sep: number;
  if (!gjkRes.overlap && gjkRes.distance > 1e-6) {
    if (gjkRes.distance > rA + margin) return;
    _n.copy(gjkRes.normal);
    sep = gjkRes.distance - rA;
    _pA.copy(gjkRes.pointA).addScaled(_n, rA);
    _pB.copy(gjkRes.pointB);
  } else {
    epa.penetration(proxyA, proxyT, gjkRes, epaRes);
    if (!epaRes.ok) {
      _n.copy(tri.normal).negate();
      sep = -rA;
      _pA.copy(gjkRes.pointA);
      _pB.copy(gjkRes.pointB);
    } else {
      _n.copy(epaRes.normal);
      sep = -epaRes.depth - rA;
      _pA.copy(epaRes.pointA).addScaled(_n, rA);
      _pB.copy(epaRes.pointB);
    }
  }

  // Face normal oriented toward A.
  const face = _face.copy(tri.normal);
  tA.applyPoint(A.computeLocalBounds(localBounds).getCenter(_center), _center);
  const front = _tmp.subVectors(_center, tri.a).dot(face) >= 0;
  if (!front) face.negate();

  // _n points from A to the triangle, so -_n points from the triangle to A.
  const cos = -_n.dot(face);
  if (cos < FACE_COS) {
    if (shouldUseFaceNormal(_pB, front)) {
      _n.copy(face).negate();
      // Separation of A's deepest point below the triangle plane.
      A.support(tA.applyInverseDirection(_n, _tmp), _pA);
      tA.applyPoint(_pA, _pA);
      sep = _tmp.subVectors(_pA, tri.a).dot(face);
      if (sep > margin) return;
      _pB.copy(_pA).addScaled(face, -sep);
    }
  }
  buildConvexManifold(A, tA, tri, identity, _n, sep, _pA, _pB, margin, out, subKey);
}

/**
 * Looks at which feature of the triangle the closest point p lies on and
 * decides whether the face normal should replace the computed one.
 */
function shouldUseFaceNormal(p: Vec3, front: boolean): boolean {
  barycentricOf(p, _bc);
  const u = _bc[0], v = _bc[1], w = _bc[2];
  const eps = 1e-4;
  // Edge k runs from vertex k to k+1: edge 0 = ab (w ~ 0), 1 = bc (u ~ 0), 2 = ca (v ~ 0).
  const onAB = w < eps, onBC = u < eps, onCA = v < eps;
  const count = (onAB ? 1 : 0) + (onBC ? 1 : 0) + (onCA ? 1 : 0);
  if (count === 0) return true; // interior
  if (count === 1) return edgeType(onAB ? 0 : onBC ? 1 : 2, front) === EdgeType.Internal;
  // Vertex: use the face normal only if both adjacent edges are internal.
  let e0: number, e1: number;
  if (onAB && onCA) { e0 = 0; e1 = 2; } // vertex a
  else if (onAB && onBC) { e0 = 0; e1 = 1; } // vertex b
  else { e0 = 1; e1 = 2; } // vertex c
  return edgeType(e0, front) === EdgeType.Internal && edgeType(e1, front) === EdgeType.Internal;
}

/** Edge type as seen from the side the convex shape is on: from the back, convex edges are concave. */
function edgeType(k: number, front: boolean): EdgeType {
  const t = tri.edgeTypes[k];
  if (!front && t === EdgeType.Convex) return EdgeType.Internal;
  return t;
}

const _bc = [0, 0, 0];
const _v0 = new Vec3();
const _v1 = new Vec3();
const _v2 = new Vec3();

function barycentricOf(p: Vec3, out: number[]): void {
  _v0.subVectors(tri.b, tri.a);
  _v1.subVectors(tri.c, tri.a);
  _v2.subVectors(p, tri.a);
  const d00 = _v0.dot(_v0), d01 = _v0.dot(_v1), d11 = _v1.dot(_v1);
  const d20 = _v2.dot(_v0), d21 = _v2.dot(_v1);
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
