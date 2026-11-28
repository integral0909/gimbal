import { test } from 'node:test';
import assert from 'node:assert/strict';
import { Vec3, Quat } from '../src/math/index.js';
import { BoxShape, SphereShape, TriangleMeshShape, HeightfieldShape, ConvexHullShape } from '../src/shapes/index.js';
import { World, BodyType } from '../src/dynamics/index.js';

const DT = 1 / 60;

function flatGrid(n: number, size: number): TriangleMeshShape {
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

function slide(withMesh: boolean): { maxVy: number; maxTilt: number; distance: number } {
  const w = new World({ settings: { allowSleep: false } });
  if (withMesh) w.addBody({ shape: flatGrid(40, 40), type: BodyType.Static, friction: 0.1 });
  else w.addBody({ shape: new BoxShape(new Vec3(20, 0.5, 20)), type: BodyType.Static, position: new Vec3(0, -0.5, 0), friction: 0.1 });
  const box = w.addBody({ shape: new BoxShape(new Vec3(0.4, 0.2, 0.3)), position: new Vec3(-15, 0.2, 0.37), rotation: Quat.fromAxisAngle(new Vec3(0, 1, 0), 0.3), friction: 0.1 });
  for (let i = 0; i < 30; i++) w.step(DT);
  box.setLinearVelocity(new Vec3(8, 0, 3));
  let maxVy = 0, maxTilt = 0;
  const start = box.position.clone();
  for (let i = 0; i < 150; i++) {
    w.step(DT);
    maxVy = Math.max(maxVy, Math.abs(box.linearVelocity.y));
    const up = box.rotation.rotate(new Vec3(0, 1, 0), new Vec3());
    maxTilt = Math.max(maxTilt, Math.acos(Math.min(1, up.y)));
  }
  return { maxVy, maxTilt, distance: box.position.distanceTo(start) };
}

test('a box slides across many triangle seams as smoothly as on a single box', () => {
  const mesh = slide(true);
  const flat = slide(false);
  assert.ok(mesh.distance > 5, `box only slid ${mesh.distance} m`);
  assert.ok(mesh.maxVy < 0.05, `vertical speed while sliding over seams: ${mesh.maxVy}`);
  assert.ok(mesh.maxTilt < 0.02, `box tipped by ${mesh.maxTilt} rad`);
  assert.ok(Math.abs(mesh.distance - flat.distance) < 0.5, `mesh ${mesh.distance} vs flat ${flat.distance}`);
});

test('spheres roll over a heightfield and hulls settle on it', () => {
  const w = new World();
  const n = 33;
  const heights: number[] = [];
  for (let j = 0; j < n; j++) for (let i = 0; i < n; i++) heights.push(0.15 * Math.abs(i - 16) + 0.05 * Math.sin(j));
  w.addBody({ shape: new HeightfieldShape(heights, n, n, 0.5, 0.5), type: BodyType.Static });
  const ball = w.addBody({ shape: new SphereShape(0.3), position: new Vec3(-6, 2.5, 0) });
  const hull = w.addBody({
    shape: new ConvexHullShape([new Vec3(-0.4, -0.3, -0.4), new Vec3(0.4, -0.3, -0.4), new Vec3(0.4, -0.3, 0.4), new Vec3(-0.4, -0.3, 0.4), new Vec3(0, 0.4, 0)]),
    position: new Vec3(0.2, 1.5, 2),
  });
  for (let i = 0; i < 600; i++) w.step(DT);
  // The ball rolls down into the valley at x = 0.
  assert.ok(Math.abs(ball.position.x) < 2, `ball at ${ball.position}`);
  assert.ok(ball.position.y > -0.5 && ball.position.y < 1);
  // The hull rests on the surface (no sinking, no hovering).
  const surface = new HeightfieldShape(heights, n, n, 0.5, 0.5).heightAt(hull.position.x, hull.position.z);
  assert.ok(hull.position.y > surface - 0.1 && hull.position.y < surface + 0.6, `hull y ${hull.position.y} surface ${surface}`);
  assert.ok(hull.linearVelocity.length() < 0.2);
});
