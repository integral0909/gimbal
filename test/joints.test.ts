import { test } from 'node:test';
import assert from 'node:assert/strict';
import { Vec3, Quat } from '../src/math/index.js';
import { BoxShape, SphereShape, CapsuleShape } from '../src/shapes/index.js';
import { World, BodyType, Body } from '../src/dynamics/index.js';
import {
  BallSocketJoint, HingeJoint, SliderJoint, FixedJoint, DistanceJoint, ConeTwistJoint, DragJoint,
} from '../src/joints/index.js';
import { near } from './helpers.js';

const DT = 1 / 60;

function anchorBody(w: World, p = new Vec3(0, 5, 0)): Body {
  return w.addBody({ shape: new BoxShape(new Vec3(0.1, 0.1, 0.1)), type: BodyType.Static, position: p });
}

function pendulumDrift(substeps: number): { energy: number; length: number } {
  const w = new World({ settings: { allowSleep: false, substeps } });
  const pivot = anchorBody(w);
  const bob = w.addBody({ shape: new SphereShape(0.1), position: new Vec3(2, 5, 0), angularDamping: 0, linearDamping: 0 });
  w.addJoint(new BallSocketJoint(pivot, bob, new Vec3(0, 5, 0)));
  const energy = (): number => bob.kineticEnergy() + bob.mass * 9.81 * bob.worldCenter.y;
  const e0 = energy();
  let maxDev = 0;
  let maxLenErr = 0;
  for (let i = 0; i < 600; i++) {
    w.step(DT);
    maxDev = Math.max(maxDev, Math.abs(energy() - e0));
    maxLenErr = Math.max(maxLenErr, Math.abs(bob.worldCenter.distanceTo(pivot.position) - 2));
  }
  // Relative to the swing energy m g L.
  return { energy: maxDev / (bob.mass * 9.81 * 2), length: maxLenErr };
}

test('pendulum energy stays within tolerance over 10 seconds', () => {
  // A pendulum released horizontally, 2 m rod, 60 Hz. The linearized joint
  // loses a little energy each step; substeps reduce that roughly linearly.
  const one = pendulumDrift(1);
  assert.ok(one.energy < 0.08, `energy drift ${(one.energy * 100).toFixed(2)}% with 1 substep`);
  assert.ok(one.length < 0.02, `rod length error ${one.length}`);
  const two = pendulumDrift(2);
  assert.ok(two.energy < 0.02, `energy drift ${(two.energy * 100).toFixed(2)}% with 2 substeps`);
  assert.ok(two.length < 0.01);
});

test('pendulum period matches the small angle formula', () => {
  const w = new World({ settings: { allowSleep: false } });
  const pivot = anchorBody(w);
  const L = 1.5;
  const angle = 0.1;
  const bob = w.addBody({ shape: new SphereShape(0.05), position: new Vec3(L * Math.sin(angle), 5 - L * Math.cos(angle), 0), angularDamping: 0 });
  w.addJoint(new BallSocketJoint(pivot, bob, new Vec3(0, 5, 0)));
  // Time between successive crossings from + to - of x.
  const crossings: number[] = [];
  let prevX = bob.position.x;
  for (let i = 0; i < 600; i++) {
    w.step(DT);
    const x = bob.position.x;
    if (prevX > 0 && x <= 0) crossings.push(w.time - DT * (x / (x - prevX)));
    prevX = x;
  }
  assert.ok(crossings.length >= 3);
  const period = (crossings[crossings.length - 1] - crossings[0]) / (crossings.length - 1);
  // The point-mass formula; the small sphere's inertia adds a little.
  near(period, 2 * Math.PI * Math.sqrt(L / 9.81), 0.02);
});

test('hinge limits hold a swinging plank inside its range', () => {
  const w = new World({ settings: { allowSleep: false } });
  const base = anchorBody(w);
  const plank = w.addBody({ shape: new BoxShape(new Vec3(1, 0.05, 0.2)), position: new Vec3(1, 5, 0) });
  const lower = -0.5, upper = 0.3;
  const hinge = w.addJoint(new HingeJoint(base, plank, { anchor: new Vec3(0, 5, 0), axis: new Vec3(0, 0, 1), lowerLimit: lower, upperLimit: upper }));
  let minA = Infinity, maxA = -Infinity;
  for (let i = 0; i < 300; i++) {
    w.step(DT);
    minA = Math.min(minA, hinge.angle);
    maxA = Math.max(maxA, hinge.angle);
    // The plank must stay in the XY plane (rotation only about Z).
    assert.ok(Math.abs(plank.position.z) < 1e-3, 'stays in plane');
  }
  assert.ok(minA > lower - 0.03, `went below lower limit: ${minA}`);
  near(hinge.angle, lower, 0.03, 'rests on the lower limit');
  // Push it up hard: it must stop at the upper limit.
  plank.applyAngularImpulse(new Vec3(0, 0, plank.mass * 20));
  for (let i = 0; i < 60; i++) {
    w.step(DT);
    maxA = Math.max(maxA, hinge.angle);
  }
  assert.ok(maxA < upper + 0.05, `went above upper limit: ${maxA}`);
});

test('hinge motor reaches its target speed', () => {
  const w = new World({ gravity: new Vec3(0, 0, 0), settings: { allowSleep: false } });
  const base = anchorBody(w);
  const wheel = w.addBody({ shape: new BoxShape(new Vec3(0.5, 0.5, 0.1)), position: new Vec3(0, 5, 0) });
  const hinge = w.addJoint(new HingeJoint(base, wheel, { anchor: new Vec3(0, 5, 0), axis: new Vec3(0, 0, 1), motorSpeed: 3, maxMotorTorque: 5000 }));
  for (let i = 0; i < 120; i++) w.step(DT);
  near(wheel.angularVelocity.z, 3, 1e-3);
  near(wheel.angularVelocity.x, 0, 1e-6);
  assert.ok(Math.abs(hinge.angle) <= Math.PI);
});

test('slider keeps motion on its axis and stops at its limit', () => {
  const w = new World({ settings: { allowSleep: false } });
  const base = anchorBody(w);
  // A slider tilted 30 degrees from vertical.
  const axis = new Vec3(Math.sin(0.5), -Math.cos(0.5), 0);
  const block = w.addBody({ shape: new BoxShape(new Vec3(0.2, 0.2, 0.2)), position: new Vec3(0, 5, 0) });
  const slider = w.addJoint(new SliderJoint(base, block, { anchor: new Vec3(0, 5, 0), axis, lowerLimit: -0.5, upperLimit: 2 }));
  let maxT = -Infinity;
  for (let i = 0; i < 240; i++) {
    w.step(DT);
    maxT = Math.max(maxT, slider.translation);
    const off = Vec3.sub(block.position, new Vec3(0, 5, 0));
    const along = off.dot(axis);
    const perp = off.addScaled(axis, -along).length();
    assert.ok(perp < 2e-3, `left the axis by ${perp}`);
    assert.ok(block.rotation.angleTo(new Quat()) < 2e-3, 'no rotation');
  }
  assert.ok(maxT < 2.05, `passed upper limit ${maxT}`);
  near(slider.translation, 2, 0.02, 'rests at the limit');
});

test('slider motor drives at constant speed', () => {
  const w = new World({ gravity: new Vec3(0, 0, 0), settings: { allowSleep: false } });
  const base = anchorBody(w);
  const block = w.addBody({ shape: new BoxShape(new Vec3(0.2, 0.2, 0.2)), position: new Vec3(0, 5, 0) });
  w.addJoint(new SliderJoint(base, block, { anchor: new Vec3(0, 5, 0), axis: new Vec3(1, 0, 0), motorSpeed: -1.5, maxMotorForce: 1e5 }));
  for (let i = 0; i < 60; i++) w.step(DT);
  near(block.linearVelocity.x, -1.5, 1e-3);
  near(block.position.x, -1.5, 0.05);
});

test('fixed joint keeps the relative pose under load', () => {
  const w = new World({ settings: { allowSleep: false } });
  const base = anchorBody(w);
  const a = w.addBody({ shape: new BoxShape(new Vec3(0.5, 0.1, 0.1)), position: new Vec3(0.6, 5, 0) });
  const b = w.addBody({ shape: new BoxShape(new Vec3(0.5, 0.1, 0.1)), position: new Vec3(1.6, 5, 0), rotation: Quat.fromAxisAngle(new Vec3(1, 0, 0), 0.4) });
  w.addJoint(new FixedJoint(base, a, new Vec3(0.1, 5, 0)));
  const j = w.addJoint(new FixedJoint(a, b));
  const rel0 = new Quat().conjugateMultiply(a.rotation, b.rotation);
  const off0 = a.worldToLocal(b.position, new Vec3());
  for (let i = 0; i < 240; i++) w.step(DT);
  const rel = new Quat().conjugateMultiply(a.rotation, b.rotation);
  assert.ok(rel.angleTo(rel0) < 0.02, `relative rotation drifted ${rel.angleTo(rel0)}`);
  assert.ok(a.worldToLocal(b.position, new Vec3()).distanceTo(off0) < 0.02);
  assert.ok(j.appliedImpulse > 0);
  // The cantilever sags a little but holds.
  assert.ok(b.position.y > 4.7, `cantilever dropped to ${b.position.y}`);
});

test('distance spring oscillates near its natural frequency', () => {
  const w = new World({ gravity: new Vec3(0, 0, 0), settings: { allowSleep: false } });
  const base = anchorBody(w, new Vec3(0, 0, 0));
  const bob = w.addBody({ shape: new SphereShape(0.1), position: new Vec3(1.2, 0, 0), angularDamping: 0 });
  const f = 2;
  w.addJoint(new DistanceJoint(base, bob, { anchorA: new Vec3(0, 0, 0), anchorB: bob.position, length: 1, frequency: f, dampingRatio: 0 }));
  const crossings: number[] = [];
  let prev = bob.position.x - 1;
  for (let i = 0; i < 300; i++) {
    w.step(DT);
    const x = bob.position.x - 1;
    if (prev > 0 && x <= 0) crossings.push(w.time);
    prev = x;
  }
  assert.ok(crossings.length >= 3);
  const period = (crossings[crossings.length - 1] - crossings[0]) / (crossings.length - 1);
  near(1 / period, f, 0.15, 'frequency');
});

test('rope limit: distance joint with max length acts like a rope', () => {
  const w = new World({ settings: { allowSleep: false } });
  const base = anchorBody(w);
  const bob = w.addBody({ shape: new SphereShape(0.1), position: new Vec3(0.5, 5, 0) });
  w.addJoint(new DistanceJoint(base, bob, { anchorA: new Vec3(0, 5, 0), anchorB: bob.position, minLength: 0, maxLength: 2 }));
  let maxLen = 0;
  for (let i = 0; i < 180; i++) {
    w.step(DT);
    maxLen = Math.max(maxLen, bob.position.distanceTo(base.position));
  }
  assert.ok(maxLen < 2.03, `rope stretched to ${maxLen}`);
  near(bob.position.distanceTo(base.position), 2, 0.02, 'hangs at full length');
});

test('cone-twist joint keeps swing and twist inside their limits', () => {
  const w = new World({ settings: { allowSleep: false } });
  const base = anchorBody(w);
  const limb = w.addBody({ shape: new CapsuleShape(0.1, 0.4), position: new Vec3(0, 4.5, 0) });
  const span = 0.6;
  const j = w.addJoint(new ConeTwistJoint(base, limb, { anchor: new Vec3(0, 5, 0), twistAxis: new Vec3(0, -1, 0), swingSpan: span, twistLower: -0.3, twistUpper: 0.3 }));
  // Kick it sideways and spin it.
  limb.applyImpulse(new Vec3(limb.mass * 6, 0, limb.mass * 3), new Vec3(0, 4, 0));
  limb.applyAngularImpulse(new Vec3(0, 2, 0));
  let maxSwing = 0, maxTwist = 0, maxGap = 0;
  const anchorGap = (): number => limb.localToWorld(new Vec3(0, 0.5, 0), new Vec3()).distanceTo(new Vec3(0, 5, 0));
  for (let i = 0; i < 300; i++) {
    w.step(DT);
    maxSwing = Math.max(maxSwing, j.swing);
    maxTwist = Math.max(maxTwist, Math.abs(j.twist));
    maxGap = Math.max(maxGap, anchorGap());
  }
  // The hard kick stretches the joint a little for a few steps; it then closes.
  assert.ok(maxGap < 0.06, `anchor gap ${maxGap}`);
  assert.ok(anchorGap() < 0.01, `final anchor gap ${anchorGap()}`);
  assert.ok(maxSwing > 0.3, 'it did swing');
  assert.ok(maxSwing < span + 0.06, `swing exceeded: ${maxSwing}`);
  assert.ok(maxTwist < 0.36, `twist exceeded: ${maxTwist}`);
});

test('a chain of 20 ball-socket links hangs without stretching much', () => {
  const w = new World({ settings: { allowSleep: false } });
  let prev = anchorBody(w, new Vec3(0, 10, 0));
  const links: Body[] = [];
  const shape = new CapsuleShape(0.05, 0.15);
  for (let i = 0; i < 20; i++) {
    const y = 10 - 0.4 * i - 0.2;
    const link = w.addBody({ shape, position: new Vec3(0, y, 0) });
    w.addJoint(new BallSocketJoint(prev, link, new Vec3(0, y + 0.2, 0)));
    links.push(link);
    prev = link;
  }
  // Pull the end sideways once.
  links[19].applyImpulse(new Vec3(links[19].mass * 5, 0, 0));
  for (let i = 0; i < 300; i++) w.step(DT);
  const end = links[19].localToWorld(new Vec3(0, -0.2, 0), new Vec3());
  const length = end.distanceTo(new Vec3(0, 10, 0));
  assert.ok(length < 8 * 1.02, `chain stretched to ${length}`);
  for (const l of links) assert.ok(l.position.isFinite());
});

test('drag joint pulls a body to the target', () => {
  const w = new World({ settings: { allowSleep: false } });
  w.addBody({ shape: new BoxShape(new Vec3(10, 0.5, 10)), type: BodyType.Static, position: new Vec3(0, -0.5, 0) });
  const box = w.addBody({ shape: new BoxShape(new Vec3(0.5, 0.5, 0.5)), position: new Vec3(0, 0.5, 0) });
  const drag = w.addJoint(new DragJoint(box, { grabPoint: new Vec3(0, 1, 0) }));
  drag.setTarget(new Vec3(2, 3, 1));
  for (let i = 0; i < 180; i++) w.step(DT);
  const p = drag.getGrabPoint(new Vec3());
  assert.ok(p.distanceTo(new Vec3(2, 3, 1)) < 0.1, `grab point at ${p}`);
  w.removeJoint(drag);
  for (let i = 0; i < 120; i++) w.step(DT);
  assert.ok(box.position.y < 0.6, 'falls after release');
});
