import { test } from 'node:test';
import assert from 'node:assert/strict';
import { SCENES } from '../demo/src/scenes.js';
import { BodyType } from '../src/dynamics/index.js';

const DT = 1 / 60;

// Runs every demo scene headless for a few hundred steps and checks that
// nothing blows up: all states finite, nothing far away or absurdly fast.
for (const def of SCENES) {
  test(`demo scene "${def.name}" stays finite and stable`, () => {
    const scene = def.build();
    const w = scene.world;
    const input = { throttle: 0, steer: 0 };
    let maxSpeed = 0;
    for (let i = 0; i < 300; i++) {
      // Drive the car around for part of the run.
      input.throttle = i > 60 && i < 240 ? 1 : 0;
      input.steer = i > 150 ? 0.5 : 0;
      scene.update?.(DT, input);
      w.step(DT);
      for (const b of w.bodies) {
        if (b.type !== BodyType.Dynamic) continue;
        assert.ok(b.position.isFinite() && b.rotation.isFinite(), `${def.id}: non-finite body ${b.id} at step ${i}`);
        assert.ok(b.linearVelocity.isFinite() && b.angularVelocity.isFinite(), `${def.id}: non-finite velocity`);
        if (def.id !== 'projectiles') maxSpeed = Math.max(maxSpeed, b.linearVelocity.length());
      }
    }
    for (const b of w.bodies) {
      if (b.type !== BodyType.Dynamic) continue;
      assert.ok(b.position.length() < 200, `${def.id}: body ${b.id} flew to ${b.position}`);
      assert.ok(b.position.y > -5, `${def.id}: body ${b.id} fell through to ${b.position}`);
    }
    assert.ok(maxSpeed < 60, `${def.id}: max speed ${maxSpeed}`);
    if (scene.info) assert.equal(typeof scene.info(), 'string');
    if (def.id === 'projectiles') {
      assert.match(scene.info!(), /passed through the wall 0$/);
    }
  });
}
