import { test } from 'node:test';
import assert from 'node:assert/strict';
import { Vec3, Quat, Transform, AABB, Random } from '../src/math/index.js';
import { BoxShape, SphereShape, CapsuleShape, CompoundShape, TriangleMeshShape, HeightfieldShape } from '../src/shapes/index.js';
import { World, BodyType } from '../src/dynamics/index.js';
import { near, nearVec } from './helpers.js';

function staticWorld(): World {
  return new World({ gravity: new Vec3(0, 0, 0) });
}

test('raycast closest and all against spheres and boxes', () => {
  const w = staticWorld();
  const s1 = w.addBody({ shape: new SphereShape(1), type: BodyType.Static, position: new Vec3(5, 0, 0) });
  const b1 = w.addBody({ shape: new BoxShape(new Vec3(0.5, 2, 2)), type: BodyType.Static, position: new Vec3(10, 0, 0) });
  const s2 = w.addBody({ shape: new SphereShape(1), type: BodyType.Static, position: new Vec3(15, 0.5, 0) });
  const from = new Vec3(0, 0, 0), to = new Vec3(20, 0, 0);
  const hit = w.raycast(from, to);
  assert.ok(hit);
  assert.equal(hit.body, s1);
  near(hit.distance, 4, 1e-12);
  near(hit.fraction, 0.2, 1e-12);
  nearVec(hit.normal, new Vec3(-1, 0, 0), 1e-12);
  const all = w.raycastAll(from, to);
  assert.deepEqual(all.map((h) => h.body), [s1, b1, s2]);
  near(all[1].distance, 9.5, 1e-12);
  near(all[2].distance, 15 - Math.sqrt(1 - 0.25), 1e-12);
  // Filtering.
  const skip = w.raycast(from, to, { exclude: s1 });
  assert.equal(skip?.body, b1);
  const masked = w.raycast(from, to, { filter: (b) => b !== s1 && b !== b1 });
  assert.equal(masked?.body, s2);
  // Miss.
  assert.equal(w.raycast(new Vec3(0, 5, 0), new Vec3(20, 5, 0)), null);
  // Too short.
  assert.equal(w.raycast(from, new Vec3(3.9, 0, 0)), null);
});

test('raycast against rotated bodies, compounds, meshes and heightfields', () => {
  const w = staticWorld();
  const q = Quat.fromAxisAngle(new Vec3(0, 0, 1), Math.PI / 4);
  const box = w.addBody({ shape: new BoxShape(new Vec3(1, 1, 1)), type: BodyType.Static, position: new Vec3(0, 0, 0), rotation: q });
  const h1 = w.raycast(new Vec3(-5, 0, 0), new Vec3(5, 0, 0));
  assert.equal(h1?.body, box);
  near(h1!.point.x, -Math.SQRT2, 1e-12);
  const comp = new CompoundShape([
    { shape: new SphereShape(0.5), transform: new Transform(new Vec3(0, 0, -1)) },
    { shape: new CapsuleShape(0.25, 0.5), transform: new Transform(new Vec3(0, 0, 1)) },
  ]);
  const cb = w.addBody({ shape: comp, type: BodyType.Static, position: new Vec3(0, 10, 0) });
  const h2 = w.raycast(new Vec3(0, 20, 1), new Vec3(0, 0, 1));
  assert.equal(h2?.body, cb);
  assert.equal(h2!.subShape, 1);
  near(h2!.point.y, 10.75, 1e-12);
  // Mesh: a single big quad at y = -10.
  const mesh = new TriangleMeshShape([-10, 0, -10, 10, 0, -10, 10, 0, 10, -10, 0, 10], [0, 2, 1, 0, 3, 2]);
  w.addBody({ shape: mesh, type: BodyType.Static, position: new Vec3(0, -10, 0) });
  const h3 = w.raycast(new Vec3(3, -5, 3), new Vec3(3, -15, 3));
  near(h3!.point.y, -10, 1e-12);
  nearVec(h3!.normal, new Vec3(0, 1, 0), 1e-12);
  // Heightfield at y = -20.
  const hf = new HeightfieldShape(new Array(25).fill(0).map((_, k) => (k % 5) * 0.25), 5, 5, 1, 1);
  w.addBody({ shape: hf, type: BodyType.Static, position: new Vec3(30, -20, 0) });
  const h4 = w.raycast(new Vec3(30.5, -10, 0.25), new Vec3(30.5, -30, 0.25));
  near(h4!.point.y, -20 + hf.heightAt(0.5, 0.25), 1e-9);
});

test('raycast closest matches brute force over many random bodies', () => {
  const w = staticWorld();
  const rng = new Random(21);
  for (let i = 0; i < 200; i++) {
    const shape = i % 2 ? new SphereShape(rng.range(0.2, 1)) : new BoxShape(new Vec3(rng.range(0.2, 1), rng.range(0.2, 1), rng.range(0.2, 1)));
    w.addBody({ shape, type: BodyType.Static, position: new Vec3(rng.range(-20, 20), rng.range(-20, 20), rng.range(-20, 20)), rotation: Quat.fromEuler(rng.range(-3, 3), rng.range(-3, 3), rng.range(-3, 3)) });
  }
  for (let q = 0; q < 100; q++) {
    const from = new Vec3(rng.range(-25, 25), rng.range(-25, 25), rng.range(-25, 25));
    const to = new Vec3(rng.range(-25, 25), rng.range(-25, 25), rng.range(-25, 25));
    const hit = w.raycast(from, to);
    const all = w.raycastAll(from, to);
    if (!hit) {
      assert.equal(all.length, 0);
      continue;
    }
    assert.ok(all.length >= 1);
    near(all[0].fraction, hit.fraction, 1e-12);
  }
});

test('sphere cast against a box matches the analytic time of impact', () => {
  const w = staticWorld();
  const wall = w.addBody({ shape: new BoxShape(new Vec3(0.5, 3, 3)), type: BodyType.Static, position: new Vec3(10, 0, 0) });
  const ball = new SphereShape(0.5);
  const hit = w.shapeCast(ball, new Quat(), new Vec3(0, 1, 0), new Vec3(20, 1, 0));
  assert.ok(hit);
  assert.equal(hit.body, wall);
  // Contact when the sphere center reaches x = 9.
  near(hit.fraction, 9 / 20, 2e-4);
  nearVec(hit.normal, new Vec3(-1, 0, 0), 1e-6);
  near(hit.point.x, 9.5, 1e-3);
  // A box cast that passes above misses.
  assert.equal(w.shapeCast(new BoxShape(new Vec3(0.2, 0.2, 0.2)), new Quat(), new Vec3(0, 4, 0), new Vec3(20, 4, 0)), null);
  // Rotated box cast: corner first.
  const q = Quat.fromAxisAngle(new Vec3(0, 0, 1), Math.PI / 4);
  const hb = w.shapeCast(new BoxShape(new Vec3(0.5, 0.5, 0.5)), q, new Vec3(0, 0, 0), new Vec3(20, 0, 0));
  near(hb!.fraction, (9.5 - Math.SQRT1_2) / 20, 2e-4);
});

test('shape cast down onto a heightfield and a mesh', () => {
  const w = staticWorld();
  const hf = new HeightfieldShape(new Array(9 * 9).fill(0).map((_, k) => Math.sin(k) * 0.2), 9, 9, 1, 1);
  w.addBody({ shape: hf, type: BodyType.Static });
  const s = new SphereShape(0.3);
  const hit = w.shapeCast(s, new Quat(), new Vec3(0.3, 5, 0.2), new Vec3(0.3, -5, 0.2));
  assert.ok(hit);
  // Place the sphere at the hit and check it just touches.
  const center = new Vec3(0.3, 5 - 10 * hit.fraction, 0.2);
  const touching = w.overlap(new SphereShape(0.31), new Transform(center));
  const separated = w.overlap(new SphereShape(0.28), new Transform(center));
  assert.equal(touching.length, 1);
  assert.equal(separated.length, 0);
});

test('overlap queries by box and by shape', () => {
  const w = staticWorld();
  const a = w.addBody({ shape: new SphereShape(1), type: BodyType.Static, position: new Vec3(0, 0, 0) });
  const b = w.addBody({ shape: new BoxShape(new Vec3(1, 1, 1)), type: BodyType.Static, position: new Vec3(3, 0, 0) });
  w.addBody({ shape: new BoxShape(new Vec3(1, 1, 1)), type: BodyType.Static, position: new Vec3(10, 0, 0) });
  assert.deepEqual(w.queryAABB(new AABB(new Vec3(-0.5, -0.5, -0.5), new Vec3(2.5, 0.5, 0.5))), [a, b]);
  // A sphere in the gap between a and b: the AABB overlaps both, the shape neither.
  const probe = new SphereShape(0.45);
  assert.deepEqual(w.overlap(probe, new Transform(new Vec3(1.5, 0, 0))), []);
  assert.deepEqual(w.overlap(new SphereShape(0.6), new Transform(new Vec3(1.5, 0, 0))), [a, b]);
  // Corner region of the box: AABB overlap but no contact.
  assert.deepEqual(w.overlap(new SphereShape(0.3), new Transform(new Vec3(4.25, 1.25, 1.25))), []);
  assert.deepEqual(w.overlap(new SphereShape(0.3), new Transform(new Vec3(4.1, 1.1, 1.1))), [b]);
});
