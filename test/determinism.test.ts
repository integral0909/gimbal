import { test } from 'node:test';
import assert from 'node:assert/strict';
import { Vec3, Quat, Random } from '../src/math/index.js';
import { BoxShape, SphereShape, CapsuleShape, CylinderShape, ConvexHullShape, HeightfieldShape } from '../src/shapes/index.js';
import { World, BodyType } from '../src/dynamics/index.js';
import { HingeJoint, BallSocketJoint } from '../src/joints/index.js';

const DT = 1 / 60;

/** A busy scene: a pile of mixed shapes on a heightfield, a hinged chain and a stack. */
function buildScene(seed = 99): World {
  const w = new World();
  const n = 17;
  const heights: number[] = [];
  for (let j = 0; j < n; j++) for (let i = 0; i < n; i++) heights.push(0.3 * Math.sin(i * 0.6) * Math.cos(j * 0.5));
  w.addBody({ shape: new HeightfieldShape(heights, n, n, 1, 1), type: BodyType.Static });
  const rng = new Random(seed);
  const hull = new ConvexHullShape([0, 1, 2, 3, 4, 5, 6, 7, 8].map(() => new Vec3(rng.range(-0.4, 0.4), rng.range(-0.4, 0.4), rng.range(-0.4, 0.4))));
  const shapes = [new BoxShape(new Vec3(0.3, 0.2, 0.25)), new SphereShape(0.25), new CapsuleShape(0.15, 0.25), new CylinderShape(0.25, 0.2), hull];
  for (let i = 0; i < 60; i++) {
    w.addBody({
      shape: shapes[i % shapes.length],
      position: new Vec3(rng.range(-3, 3), 1 + i * 0.35, rng.range(-3, 3)),
      rotation: Quat.fromEuler(rng.range(-3, 3), rng.range(-3, 3), rng.range(-3, 3)),
      linearVelocity: new Vec3(rng.range(-1, 1), 0, rng.range(-1, 1)),
    });
  }
  // Hinged chain from a static post.
  const post = w.addBody({ shape: new BoxShape(new Vec3(0.1, 0.1, 0.1)), type: BodyType.Static, position: new Vec3(5, 4, 0) });
  let prev = post;
  for (let i = 0; i < 6; i++) {
    const link = w.addBody({ shape: new BoxShape(new Vec3(0.25, 0.05, 0.1)), position: new Vec3(5.25 + i * 0.5, 4, 0) });
    if (i % 2 === 0) w.addJoint(new HingeJoint(prev, link, { anchor: new Vec3(5 + i * 0.5, 4, 0), axis: new Vec3(0, 0, 1) }));
    else w.addJoint(new BallSocketJoint(prev, link, new Vec3(5 + i * 0.5, 4, 0)));
    prev = link;
  }
  const box = new BoxShape(new Vec3(0.4, 0.4, 0.4));
  for (let i = 0; i < 5; i++) w.addBody({ shape: box, position: new Vec3(-5, 0.8 + i * 0.8, -5) });
  return w;
}

function run(w: World, steps: number): void {
  for (let i = 0; i < steps; i++) w.step(DT);
}

test('two identical worlds produce bit-identical states', () => {
  const a = buildScene();
  const b = buildScene();
  assert.equal(a.stateHash(), b.stateHash());
  for (let k = 0; k < 6; k++) {
    run(a, 50);
    run(b, 50);
    assert.equal(a.stateHash(), b.stateHash(), `diverged before step ${(k + 1) * 50}`);
  }
  assert.ok(a.stats.contactPoints > 0, 'the scene has contacts');
});

test('a tiny change in input changes the hash', () => {
  const a = buildScene();
  const b = buildScene();
  b.bodies[5].linearVelocity.x += 1e-12;
  run(a, 60);
  run(b, 60);
  assert.notEqual(a.stateHash(), b.stateHash());
});

test('snapshot and restore continue bit-identically, also through JSON', () => {
  const original = buildScene();
  run(original, 150);
  const snap = original.saveSnapshot();
  const json = JSON.stringify(snap);
  run(original, 150);
  const expected = original.stateHash();

  // Restore into a freshly built world (same construction).
  const copy = buildScene();
  copy.restoreSnapshot(JSON.parse(json));
  run(copy, 150);
  assert.equal(copy.stateHash(), expected, 'restored world diverged');

  // Restore into a world that had already run differently.
  const other = buildScene(99);
  run(other, 37);
  other.restoreSnapshot(snap);
  run(other, 150);
  assert.equal(other.stateHash(), expected, 'restore over a used world diverged');
});

test('restoring the same snapshot twice replays the same future', () => {
  const w = buildScene();
  run(w, 80);
  const snap = w.saveSnapshot();
  run(w, 40);
  const h1 = w.stateHash();
  w.restoreSnapshot(snap);
  run(w, 40);
  assert.equal(w.stateHash(), h1);
});
