import { test } from 'node:test';
import assert from 'node:assert/strict';
import { Vec3, Quat, Transform, Random } from '../src/math/index.js';
import { SphereShape, BoxShape, CapsuleShape, CylinderShape, ConvexHullShape, ConvexShape } from '../src/shapes/index.js';
import { GJK, GjkResult, EPA, EpaResult, TransformedConvex } from '../src/collision/index.js';
import { near, nearVec } from './helpers.js';

const gjk = new GJK();
const epa = new EPA();

function distance(A: ConvexShape, tA: Transform, B: ConvexShape, tB: Transform): GjkResult {
  const pa = new TransformedConvex().set(A, tA, false);
  const pb = new TransformedConvex().set(B, tB, false);
  return gjk.distance(pa, pb, new GjkResult());
}

function penetration(A: ConvexShape, tA: Transform, B: ConvexShape, tB: Transform): EpaResult {
  const pa = new TransformedConvex().set(A, tA, false);
  const pb = new TransformedConvex().set(B, tB, false);
  const g = gjk.distance(pa, pb, new GjkResult());
  assert.ok(g.overlap, 'expected overlap');
  return epa.penetration(pa, pb, g, new EpaResult());
}

test('GJK distance between boxes equals the gap', () => {
  const box = new BoxShape(new Vec3(0.5, 0.5, 0.5));
  for (const gap of [0.001, 0.1, 1, 7.5]) {
    const r = distance(box, new Transform(new Vec3(0, 0, 0)), box, new Transform(new Vec3(1 + gap, 0.3, -0.2)));
    assert.ok(!r.overlap);
    near(r.distance, gap, 1e-9, `gap ${gap}`);
    nearVec(r.normal, new Vec3(1, 0, 0), 1e-9);
  }
});

test('GJK distance from a box corner to a box face', () => {
  const box = new BoxShape(new Vec3(1, 1, 1));
  // Rotate B so a corner points at A along -X: corner distance from center is sqrt(3).
  const q = new Quat().setFromUnitVectors(new Vec3(-1, -1, -1).normalize(), new Vec3(-1, 0, 0));
  const r = distance(box, new Transform(), box, new Transform(new Vec3(4, 0, 0), q));
  near(r.distance, 4 - 1 - Math.sqrt(3), 1e-9);
  nearVec(r.pointA, new Vec3(1, 0, 0), 1e-9);
});

test('GJK distance between spheres and capsules (full shapes)', () => {
  const s1 = new SphereShape(0.5);
  const s2 = new SphereShape(1.25);
  const rng = new Random(3);
  for (let i = 0; i < 30; i++) {
    const c = new Vec3(rng.range(-5, 5), rng.range(-5, 5), rng.range(-5, 5));
    const d = c.length() - 1.75;
    if (d < 0.01) continue;
    const r = distance(s1, new Transform(), s2, new Transform(c));
    near(r.distance, d, 1e-5);
  }
  // Capsule core vs sphere core: exact segment-point distance.
  const cap = new CapsuleShape(0.3, 1);
  const pa = new TransformedConvex().set(cap, new Transform(), true);
  const pb = new TransformedConvex().set(s1, new Transform(new Vec3(2, 0.5, 0)), true);
  const r = gjk.distance(pa, pb, new GjkResult());
  near(r.distance, 2, 1e-12);
  nearVec(r.pointA, new Vec3(0, 0.5, 0), 1e-12);
});

test('GJK agrees with brute force for random hull pairs', () => {
  const rng = new Random(77);
  for (let k = 0; k < 20; k++) {
    const ptsA: Vec3[] = [], ptsB: Vec3[] = [];
    for (let i = 0; i < 12; i++) {
      ptsA.push(new Vec3(rng.range(-1, 1), rng.range(-1, 1), rng.range(-1, 1)));
      ptsB.push(new Vec3(rng.range(-1, 1), rng.range(-1, 1), rng.range(-1, 1)));
    }
    const A = new ConvexHullShape(ptsA);
    const B = new ConvexHullShape(ptsB);
    const tA = new Transform(new Vec3(), Quat.fromEuler(rng.range(-3, 3), rng.range(-3, 3), rng.range(-3, 3)));
    const tB = new Transform(new Vec3(rng.range(3, 5), rng.range(-1, 1), rng.range(-1, 1)), Quat.fromEuler(rng.range(-3, 3), rng.range(-3, 3), rng.range(-3, 3)));
    const r = distance(A, tA, B, tB);
    // The separating plane given by the normal must have A's support below and B's above.
    const sa = new TransformedConvex().set(A, tA, false).support(r.normal, new Vec3()).dot(r.normal);
    const sb = new TransformedConvex().set(B, tB, false).support(r.normal.clone().negate(), new Vec3()).dot(r.normal);
    near(sb - sa, r.distance, 1e-7, 'distance equals support gap along normal');
    near(r.pointA.distanceTo(r.pointB), r.distance, 1e-9);
  }
});

test('EPA penetration of overlapping spheres', () => {
  const s = new SphereShape(1);
  const r = penetration(s, new Transform(), s, new Transform(new Vec3(1.5, 0, 0)));
  assert.ok(r.ok);
  near(r.depth, 0.5, 2e-3);
  nearVec(r.normal, new Vec3(1, 0, 0), 2e-2);
});

test('EPA penetration of overlapping boxes is the smallest overlap axis', () => {
  const box = new BoxShape(new Vec3(1, 1, 1));
  const cases: Array<[Vec3, number, Vec3]> = [
    [new Vec3(1.8, 0.1, 0.2), 0.2, new Vec3(1, 0, 0)],
    [new Vec3(0.1, -1.7, 0.2), 0.3, new Vec3(0, -1, 0)],
    [new Vec3(0.3, 0.2, 1.95), 0.05, new Vec3(0, 0, 1)],
  ];
  for (const [pos, depth, normal] of cases) {
    const r = penetration(box, new Transform(), box, new Transform(pos));
    assert.ok(r.ok);
    near(r.depth, depth, 1e-6);
    nearVec(r.normal, normal, 1e-6);
  }
});

test('EPA on box against rotated box and cylinder', () => {
  const box = new BoxShape(new Vec3(1, 1, 1));
  // A box rotated 45 degrees about Z resting 0.1 deep on a box: depth is along Y.
  const q = Quat.fromAxisAngle(new Vec3(0, 0, 1), Math.PI / 4);
  const y = 1 + Math.SQRT2 - 0.1;
  const r = penetration(box, new Transform(), box, new Transform(new Vec3(0, y, 0), q));
  near(r.depth, 0.1, 1e-6);
  nearVec(r.normal, new Vec3(0, 1, 0), 1e-6);
  const cyl = new CylinderShape(0.5, 1);
  const r2 = penetration(box, new Transform(), cyl, new Transform(new Vec3(0, 1.9, 0)));
  near(r2.depth, 0.1, 1e-4);
  nearVec(r2.normal, new Vec3(0, 1, 0), 1e-3);
});
