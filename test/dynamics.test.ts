import { test } from 'node:test';
import assert from 'node:assert/strict';
import { Vec3, Quat } from '../src/math/index.js';
import { BoxShape, SphereShape, CapsuleShape, CylinderShape, ConvexHullShape } from '../src/shapes/index.js';
import { World, BodyType, Body } from '../src/dynamics/index.js';
import { near } from './helpers.js';

const DT = 1 / 60;

function groundWorld(opts: ConstructorParameters<typeof World>[0] = {}): World {
  const w = new World(opts);
  w.addBody({ shape: new BoxShape(new Vec3(50, 0.5, 50)), type: BodyType.Static, position: new Vec3(0, -0.5, 0) });
  return w;
}

test('a falling box comes to rest on the ground with low jitter', () => {
  const w = groundWorld({ settings: { allowSleep: false } });
  const box = w.addBody({ shape: new BoxShape(new Vec3(0.5, 0.5, 0.5)), position: new Vec3(0, 3, 0), rotation: Quat.fromEuler(0.3, 0.2, 0.1) });
  for (let i = 0; i < 240; i++) w.step(DT);
  // Measure motion over the next 2 seconds.
  let minY = Infinity, maxY = -Infinity, maxSpeed = 0;
  for (let i = 0; i < 120; i++) {
    w.step(DT);
    minY = Math.min(minY, box.position.y);
    maxY = Math.max(maxY, box.position.y);
    maxSpeed = Math.max(maxSpeed, box.linearVelocity.length(), box.angularVelocity.length());
  }
  near(box.position.y, 0.5, 0.01, 'rest height');
  assert.ok(maxY - minY < 1e-3, `vertical jitter ${maxY - minY}`);
  assert.ok(maxSpeed < 0.01, `residual speed ${maxSpeed}`);
  const up = box.rotation.rotate(new Vec3(0, 1, 0), new Vec3());
  assert.ok(Math.max(Math.abs(up.x), Math.abs(up.y), Math.abs(up.z)) > 0.999, 'box lies flat on a face');
});

test('a resting box falls asleep and wakes when hit', () => {
  const w = groundWorld();
  const box = w.addBody({ shape: new BoxShape(new Vec3(0.5, 0.5, 0.5)), position: new Vec3(0, 0.5, 0) });
  for (let i = 0; i < 120; i++) w.step(DT);
  assert.ok(box.sleeping, 'box should sleep');
  const ball = w.addBody({ shape: new SphereShape(0.25), position: new Vec3(-3, 0.3, 0), linearVelocity: new Vec3(10, 0, 0), density: 8000 });
  for (let i = 0; i < 30; i++) w.step(DT);
  assert.ok(!box.sleeping, 'box should wake on impact');
  assert.ok(box.position.x > 0.01, 'box was pushed');
  assert.ok(ball.position.x < box.position.x);
});

test('a stack of 10 boxes stays standing for 10 seconds', () => {
  const w = groundWorld();
  const boxes: Body[] = [];
  const shape = new BoxShape(new Vec3(0.5, 0.5, 0.5));
  for (let i = 0; i < 10; i++) boxes.push(w.addBody({ shape, position: new Vec3(0, 0.5 + i, 0) }));
  for (let i = 0; i < 600; i++) w.step(DT);
  const top = boxes[9];
  assert.ok(top.position.y > 9.4, `top box fell to ${top.position.y}`);
  for (const b of boxes) {
    assert.ok(Math.hypot(b.position.x, b.position.z) < 0.25, `box drifted to ${b.position}`);
  }
});

test('momentum is conserved in free collisions', () => {
  const w = new World({ gravity: new Vec3(0, 0, 0), settings: { allowSleep: false } });
  const shapes = [new SphereShape(0.5), new BoxShape(new Vec3(0.4, 0.3, 0.5)), new CapsuleShape(0.3, 0.4), new CylinderShape(0.4, 0.4)];
  const bodies: Body[] = [];
  for (let i = 0; i < shapes.length; i++) {
    const x = (i - 1.5) * 2;
    bodies.push(w.addBody({
      shape: shapes[i],
      position: new Vec3(x, (i % 2) * 0.3, 0),
      rotation: Quat.fromEuler(i * 0.3, i * 0.2, 0),
      linearVelocity: new Vec3(-x * 2, 0.3 * (i - 1), 0.1 * i),
      angularVelocity: new Vec3(i, -i, 0.5),
      density: 500 + 300 * i,
    }));
  }
  const momentum = (): Vec3 => {
    const p = new Vec3();
    for (const b of bodies) p.addScaled(b.linearVelocity, b.mass);
    return p;
  };
  const p0 = momentum();
  let contacts = 0;
  for (let i = 0; i < 180; i++) {
    w.step(DT);
    contacts += w.stats.contactPoints;
  }
  assert.ok(contacts > 0, 'bodies collided');
  const p1 = momentum();
  const scale = bodies.reduce((s, b) => s + b.mass * 4, 0);
  assert.ok(p1.distanceTo(p0) < 1e-9 * scale, `momentum changed by ${p1.distanceTo(p0)}`);
});

test('restitution makes a ball bounce and the threshold stops tiny bounces', () => {
  const w = groundWorld({ settings: { allowSleep: false } });
  const ball = w.addBody({ shape: new SphereShape(0.5), position: new Vec3(0, 5.5, 0), restitution: 0.8, friction: 0 });
  let maxAfter = 0;
  let hit = false;
  for (let i = 0; i < 240; i++) {
    w.step(DT);
    if (ball.linearVelocity.y > 0) hit = true;
    if (hit) maxAfter = Math.max(maxAfter, ball.position.y - 0.5);
  }
  assert.ok(hit, 'ball bounced');
  // Ideal second apex is 0.8^2 * 5 = 3.2 m.
  assert.ok(maxAfter > 2.7 && maxAfter < 3.4, `bounce height ${maxAfter}`);
  // Eventually the ball rests.
  for (let i = 0; i < 1200; i++) w.step(DT);
  assert.ok(Math.abs(ball.linearVelocity.y) < 0.05, 'ball settles');
});

test('friction holds a box on a gentle slope and lets it slide on a steep one', () => {
  const run = (angle: number, mu: number): number => {
    const w = new World({ settings: { allowSleep: false } });
    const q = Quat.fromAxisAngle(new Vec3(0, 0, 1), angle);
    w.addBody({ shape: new BoxShape(new Vec3(20, 0.5, 5)), type: BodyType.Static, rotation: q, position: new Vec3(0, -0.5, 0), friction: mu });
    const n = q.rotate(new Vec3(0, 1, 0), new Vec3());
    const box = w.addBody({ shape: new BoxShape(new Vec3(0.5, 0.5, 0.5)), rotation: q, position: n.clone().scale(0.5), friction: mu });
    const start = box.position.clone();
    for (let i = 0; i < 120; i++) w.step(DT);
    return box.position.distanceTo(start);
  };
  // tan(15 deg) = 0.27 < 0.5: holds. tan(40 deg) = 0.84 > 0.5: slides.
  assert.ok(run((15 * Math.PI) / 180, 0.5) < 0.05, 'box held on 15 degree slope');
  const slide = run((40 * Math.PI) / 180, 0.5);
  // Expected distance over 2 s: 0.5 * g (sin - mu cos) t^2.
  const a = 9.81 * (Math.sin((40 * Math.PI) / 180) - 0.5 * Math.cos((40 * Math.PI) / 180));
  near(slide, 0.5 * a * 4, 0.25 * 0.5 * a * 4, 'slide distance');
});

test('substeps give the same rest state', () => {
  const w = groundWorld({ settings: { substeps: 4, velocityIterations: 4 } });
  const box = w.addBody({ shape: new BoxShape(new Vec3(0.5, 0.5, 0.5)), position: new Vec3(0, 2, 0) });
  for (let i = 0; i < 180; i++) w.step(DT);
  near(box.position.y, 0.5, 0.01);
  near(w.time, 3, 1e-9);
});

test('mixed shapes dropped in a pile settle without exploding', () => {
  const w = groundWorld();
  const hull = new ConvexHullShape([
    new Vec3(0.4, 0, 0), new Vec3(-0.4, 0, 0), new Vec3(0, 0.5, 0), new Vec3(0, -0.3, 0.4), new Vec3(0, -0.3, -0.4), new Vec3(0.2, 0.2, 0.3),
  ]);
  const shapes = [new BoxShape(new Vec3(0.3, 0.3, 0.3)), new SphereShape(0.3), new CapsuleShape(0.2, 0.3), new CylinderShape(0.3, 0.3), hull];
  const bodies: Body[] = [];
  for (let i = 0; i < 40; i++) {
    bodies.push(w.addBody({
      shape: shapes[i % shapes.length],
      position: new Vec3(((i * 37) % 7) * 0.4 - 1.2, 1 + i * 0.6, ((i * 53) % 5) * 0.4 - 0.8),
      rotation: Quat.fromEuler(i * 0.7, i * 0.3, i * 1.1),
    }));
  }
  for (let i = 0; i < 600; i++) w.step(DT);
  for (const b of bodies) {
    assert.ok(b.position.isFinite());
    assert.ok(b.position.y > 0 && b.position.y < 10, `body at ${b.position}`);
    // Round shapes may keep rolling (there is no rolling resistance), but nothing may gain speed.
    assert.ok(b.linearVelocity.length() < 8, `too fast ${b.linearVelocity}`);
  }
});

test('collision filtering lets bodies pass through each other', () => {
  const w = groundWorld();
  const a = w.addBody({ shape: new BoxShape(new Vec3(0.5, 0.5, 0.5)), position: new Vec3(0, 0.5, 0), group: 2, mask: 0xffff & ~4 });
  const b = w.addBody({ shape: new BoxShape(new Vec3(0.5, 0.5, 0.5)), position: new Vec3(0, 3, 0), group: 4, mask: 0xffff & ~2 });
  for (let i = 0; i < 120; i++) w.step(DT);
  near(a.position.y, 0.5, 0.01);
  near(b.position.y, 0.5, 0.01, 'b fell through a onto the ground');
});

test('kinematic bodies move by velocity and push dynamic bodies', () => {
  const w = groundWorld();
  const pusher = w.addBody({ shape: new BoxShape(new Vec3(0.5, 0.5, 2)), type: BodyType.Kinematic, position: new Vec3(-3, 0.5, 0), linearVelocity: new Vec3(2, 0, 0) });
  const box = w.addBody({ shape: new BoxShape(new Vec3(0.5, 0.5, 0.5)), position: new Vec3(0, 0.5, 0) });
  for (let i = 0; i < 60; i++) w.step(DT);
  near(pusher.position.x, -1, 1e-9);
  for (let i = 0; i < 60; i++) w.step(DT);
  assert.ok(box.position.x > 0.5, `box pushed to ${box.position.x}`);
});
