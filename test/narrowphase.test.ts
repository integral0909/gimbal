import { test } from 'node:test';
import assert from 'node:assert/strict';
import { Vec3, Quat, Transform } from '../src/math/index.js';
import {
  SphereShape, BoxShape, CapsuleShape, CylinderShape, ConvexHullShape, CompoundShape,
  TriangleMeshShape, HeightfieldShape, Shape,
} from '../src/shapes/index.js';
import { ManifoldCollector, collideShapes, RawManifold } from '../src/collision/index.js';
import { near, nearVec } from './helpers.js';

function collide(A: Shape, tA: Transform, B: Shape, tB: Transform, margin = 0.02): RawManifold[] {
  const c = new ManifoldCollector();
  c.clear();
  collideShapes(A, tA, B, tB, margin, c);
  return c.manifolds.slice(0, c.count);
}

const ground = new BoxShape(new Vec3(5, 0.5, 5));
const groundT = new Transform(new Vec3(0, -0.5, 0));
const up = new Vec3(0, 1, 0);

test('box resting on a box gives four points on the face', () => {
  const box = new BoxShape(new Vec3(0.5, 0.5, 0.5));
  const ms = collide(ground, groundT, box, new Transform(new Vec3(0.1, 0.49, -0.2)));
  assert.equal(ms.length, 1);
  const m = ms[0];
  assert.equal(m.count, 4);
  nearVec(m.normal, up, 1e-9);
  for (let i = 0; i < m.count; i++) {
    near(m.points[i].separation, -0.01, 1e-9);
    near(m.points[i].pointB.y, -0.01, 1e-9);
    near(m.points[i].pointA.y, 0, 1e-9);
  }
  const ids = new Set(m.points.slice(0, m.count).map((p) => p.id));
  assert.equal(ids.size, 4, 'distinct feature ids');
});

test('feature ids stay the same when the box shifts a little', () => {
  const box = new BoxShape(new Vec3(0.5, 0.5, 0.5));
  const a = collide(ground, groundT, box, new Transform(new Vec3(0, 0.49, 0)))[0];
  const b = collide(ground, groundT, box, new Transform(new Vec3(0.05, 0.495, 0.02), Quat.fromEuler(0.001, 0.02, 0)))[0];
  const idsA = a.points.slice(0, a.count).map((p) => p.id).sort();
  const idsB = b.points.slice(0, b.count).map((p) => p.id).sort();
  assert.deepEqual(idsA, idsB);
});

test('tilted box touching with an edge gives two points', () => {
  const box = new BoxShape(new Vec3(0.5, 0.5, 0.5));
  const q = Quat.fromAxisAngle(new Vec3(0, 0, 1), Math.PI / 4);
  const ms = collide(ground, groundT, box, new Transform(new Vec3(0, Math.SQRT1_2 - 0.01, 0), q));
  assert.equal(ms.length, 1);
  assert.equal(ms[0].count, 2);
  nearVec(ms[0].normal, up, 1e-9);
  for (let i = 0; i < 2; i++) near(ms[0].points[i].separation, -0.01, 1e-9);
});

test('separated shapes within the speculative margin still produce contacts', () => {
  const box = new BoxShape(new Vec3(0.5, 0.5, 0.5));
  const ms = collide(ground, groundT, box, new Transform(new Vec3(0, 0.55, 0)), 0.1);
  assert.equal(ms.length, 1);
  near(ms[0].points[0].separation, 0.05, 1e-9);
  assert.equal(collide(ground, groundT, box, new Transform(new Vec3(0, 0.75, 0)), 0.1).length, 0);
});

test('sphere on box and box on sphere are mirror images', () => {
  const s = new SphereShape(0.5);
  const a = collide(ground, groundT, s, new Transform(new Vec3(1, 0.45, 1)));
  assert.equal(a.length, 1);
  nearVec(a[0].normal, up, 1e-12);
  near(a[0].points[0].separation, -0.05, 1e-12);
  const b = collide(s, new Transform(new Vec3(1, 0.45, 1)), ground, groundT);
  nearVec(b[0].normal, new Vec3(0, -1, 0), 1e-12);
  nearVec(b[0].points[0].pointA, a[0].points[0].pointB, 1e-12);
});

test('capsule lying on a box gives two points, standing gives one', () => {
  const cap = new CapsuleShape(0.25, 0.5);
  const lying = new Transform(new Vec3(0, 0.24, 0), Quat.fromAxisAngle(new Vec3(0, 0, 1), Math.PI / 2));
  const ms = collide(ground, groundT, cap, lying);
  assert.equal(ms[0].count, 2);
  for (let i = 0; i < 2; i++) near(ms[0].points[i].separation, -0.01, 1e-9);
  const standing = collide(ground, groundT, cap, new Transform(new Vec3(0, 0.74, 0)));
  assert.equal(standing[0].count, 1);
  near(standing[0].points[0].separation, -0.01, 1e-9);
});

test('capsule against capsule: crossing and parallel', () => {
  const cap = new CapsuleShape(0.25, 1);
  const flat = Quat.fromAxisAngle(new Vec3(0, 0, 1), Math.PI / 2);
  const crossQ = Quat.fromAxisAngle(new Vec3(1, 0, 0), Math.PI / 2);
  const crossing = collide(cap, new Transform(new Vec3(), flat), cap, new Transform(new Vec3(0, 0.45, 0), crossQ));
  assert.equal(crossing[0].count, 1);
  near(crossing[0].points[0].separation, -0.05, 1e-9);
  const parallel = collide(cap, new Transform(new Vec3(), flat), cap, new Transform(new Vec3(0.5, 0.45, 0), flat));
  assert.equal(parallel[0].count, 2);
  for (let i = 0; i < 2; i++) near(parallel[0].points[i].separation, -0.05, 1e-9);
});

test('upright cylinder on a box gives a ring of points', () => {
  const cyl = new CylinderShape(0.5, 0.5);
  const ms = collide(ground, groundT, cyl, new Transform(new Vec3(0, 0.49, 0)));
  assert.equal(ms.length, 1);
  assert.equal(ms[0].count, 4);
  nearVec(ms[0].normal, up, 1e-4);
  for (let i = 0; i < 4; i++) near(ms[0].points[i].separation, -0.01, 1e-4);
});

test('convex hull resting on a box gives a full face manifold', () => {
  const pts: Vec3[] = [];
  for (let i = 0; i < 6; i++) {
    const a = (i / 6) * Math.PI * 2;
    pts.push(new Vec3(Math.cos(a) * 0.5, -0.3, Math.sin(a) * 0.5), new Vec3(Math.cos(a) * 0.3, 0.3, Math.sin(a) * 0.3));
  }
  const hull = new ConvexHullShape(pts);
  const ms = collide(ground, groundT, hull, new Transform(new Vec3(0, 0.29, 0)));
  assert.equal(ms.length, 1);
  assert.equal(ms[0].count, 4, 'reduced from 6 to 4');
  nearVec(ms[0].normal, up, 1e-6);
  for (let i = 0; i < 4; i++) near(ms[0].points[i].separation, -0.01, 1e-6);
});

test('compound shapes produce one manifold per touching child', () => {
  const box = new BoxShape(new Vec3(0.25, 0.25, 0.25));
  const comp = new CompoundShape([
    { shape: box, transform: new Transform(new Vec3(-1, 0, 0)) },
    { shape: box, transform: new Transform(new Vec3(1, 0, 0)) },
    { shape: box, transform: new Transform(new Vec3(0, 2, 0)) },
  ]);
  const ms = collide(ground, groundT, comp, new Transform(new Vec3(0, 0.24, 0)));
  assert.equal(ms.length, 2);
  assert.notEqual(ms[0].subKey, ms[1].subKey);
});

function gridMesh(n: number, size: number): TriangleMeshShape {
  const verts: number[] = [];
  const idx: number[] = [];
  for (let j = 0; j <= n; j++) for (let i = 0; i <= n; i++) verts.push((i / n - 0.5) * size, 0, (j / n - 0.5) * size);
  for (let j = 0; j < n; j++) {
    for (let i = 0; i < n; i++) {
      const a = j * (n + 1) + i, b = a + 1, c = a + n + 1, d = c + 1;
      idx.push(a, c, b, b, c, d);
    }
  }
  return new TriangleMeshShape(verts, idx);
}

test('box on a flat triangle mesh: face normals on internal edges', () => {
  const mesh = gridMesh(8, 8);
  const box = new BoxShape(new Vec3(0.4, 0.4, 0.4));
  // Place the box over a vertex shared by several triangles, rotated a bit.
  const t = new Transform(new Vec3(0.0, 0.39, 0.0), Quat.fromAxisAngle(up, 0.3));
  const ms = collide(mesh, new Transform(), box, t);
  assert.ok(ms.length >= 2, 'touches several triangles');
  let points = 0;
  for (const m of ms) {
    nearVec(m.normal, up, 1e-6);
    for (let i = 0; i < m.count; i++) {
      near(m.points[i].separation, -0.01, 1e-6);
      points++;
    }
  }
  assert.ok(points >= 4);
});

test('sphere rolling across a mesh seam keeps an upward normal', () => {
  const mesh = gridMesh(4, 4);
  const s = new SphereShape(0.3);
  for (let x = -0.9; x <= 0.9; x += 0.05) {
    const ms = collide(mesh, new Transform(), s, new Transform(new Vec3(x, 0.29, 0.001)));
    assert.ok(ms.length >= 1);
    for (const m of ms) nearVec(m.normal, up, 1e-6);
  }
});

test('convex against a heightfield follows the surface', () => {
  const nx = 5, nz = 5;
  const heights = new Array(nx * nz).fill(0).map((_, k) => (k % nx) * 0.1);
  const hf = new HeightfieldShape(heights, nx, nz, 1, 1);
  const s = new SphereShape(0.25);
  const x = 0.5, z = 0.25;
  const h = hf.heightAt(x, z);
  const slopeN = new Vec3(-0.1, 1, 0).normalize();
  const center = new Vec3(x, h, z).addScaled(slopeN, 0.24);
  const ms = collide(s, new Transform(center), hf, new Transform());
  assert.ok(ms.length >= 1);
  nearVec(ms[0].normal, slopeN.clone().negate(), 1e-6);
  near(ms[0].points[0].separation, -0.01, 1e-6);
});
