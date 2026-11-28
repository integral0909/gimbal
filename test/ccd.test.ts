import { test } from 'node:test';
import assert from 'node:assert/strict';
import { Vec3, Quat } from '../src/math/index.js';
import { BoxShape, SphereShape, CapsuleShape } from '../src/shapes/index.js';
import { World, BodyType } from '../src/dynamics/index.js';

const DT = 1 / 60;

function wallWorld(maxSpeculative?: number): World {
  const w = new World({ gravity: new Vec3(0, 0, 0), settings: maxSpeculative === undefined ? {} : { maxSpeculativeDistance: maxSpeculative } });
  // A wall 2 cm thick at x = 0.
  w.addBody({ shape: new BoxShape(new Vec3(0.01, 2, 2)), type: BodyType.Static, position: new Vec3(0, 0, 0) });
  return w;
}

test('a fast small sphere does not pass through a thin wall', () => {
  for (const speed of [50, 150, 300, 400]) {
    const w = wallWorld();
    const bullet = w.addBody({ shape: new SphereShape(0.05), position: new Vec3(-4, 0.3, -0.2), linearVelocity: new Vec3(speed, 0, 0), density: 8000 });
    let minX = Infinity, maxX = -Infinity;
    for (let i = 0; i < 60; i++) {
      w.step(DT);
      minX = Math.min(minX, bullet.position.x);
      maxX = Math.max(maxX, bullet.position.x);
    }
    assert.ok(maxX < 0, `bullet at ${speed} m/s reached x = ${maxX}`);
    assert.ok(bullet.position.x > -4.1 && bullet.position.isFinite());
  }
});

test('fast boxes and capsules at an angle are stopped by the wall too', () => {
  const w = wallWorld();
  const shapes = [new BoxShape(new Vec3(0.05, 0.05, 0.1)), new CapsuleShape(0.03, 0.1)];
  const bodies = shapes.map((shape, i) =>
    w.addBody({
      shape,
      position: new Vec3(-5, -0.5 + i, 0.3),
      rotation: Quat.fromEuler(0.4 * i, 0.7, 0.2),
      linearVelocity: new Vec3(200, 20 * (i - 0.5), -15),
      angularVelocity: new Vec3(5, 3, 0),
      density: 7000,
    }),
  );
  for (let i = 0; i < 90; i++) {
    w.step(DT);
    for (const b of bodies) assert.ok(b.position.x < 0, `body tunnelled to ${b.position}`);
  }
});

test('without speculative margin the same bullet tunnels (sanity check of the test)', () => {
  const w = wallWorld(0.02);
  const bullet = w.addBody({ shape: new SphereShape(0.05), position: new Vec3(-4, 0.3, 0), linearVelocity: new Vec3(300, 0, 0) });
  for (let i = 0; i < 30; i++) w.step(DT);
  assert.ok(bullet.position.x > 0, 'expected tunnelling with CCD disabled');
});
