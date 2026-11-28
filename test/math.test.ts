import { test } from 'node:test';
import assert from 'node:assert/strict';
import { Vec3, Quat, Mat3, Mat4, Transform, AABB, Random } from '../src/math/index.js';
import { near, nearVec } from './helpers.js';

test('vec3 basic operations', () => {
  const a = new Vec3(1, 2, 3);
  const b = new Vec3(4, -5, 6);
  assert.equal(a.dot(b), 4 - 10 + 18);
  nearVec(Vec3.cross(a, b), new Vec3(2 * 6 - 3 * -5, 3 * 4 - 1 * 6, 1 * -5 - 2 * 4), 0);
  near(new Vec3(3, 4, 0).length(), 5, 1e-15);
  nearVec(new Vec3(0, 0, 0).normalize(), new Vec3(), 0, 'zero stays zero');
  const c = a.clone().addScaled(b, 2);
  nearVec(c, new Vec3(9, -8, 15), 0);
  const d = new Vec3(1, 1, 1);
  d.crossVectors(d, new Vec3(0, 0, 1));
  nearVec(d, new Vec3(1, -1, 0), 0, 'aliasing cross');
});

test('vec3 computeBasis gives an orthonormal frame', () => {
  const rng = new Random(7);
  const t1 = new Vec3();
  const t2 = new Vec3();
  for (let i = 0; i < 200; i++) {
    const n = new Vec3(rng.range(-1, 1), rng.range(-1, 1), rng.range(-1, 1)).normalize();
    if (n.lengthSq() === 0) continue;
    Vec3.computeBasis(n, t1, t2);
    near(t1.length(), 1, 1e-12);
    near(t2.length(), 1, 1e-12);
    near(t1.dot(n), 0, 1e-12);
    near(t2.dot(n), 0, 1e-12);
    near(t1.dot(t2), 0, 1e-12);
  }
});

test('quat rotation matches axis-angle', () => {
  const q = Quat.fromAxisAngle(new Vec3(0, 0, 1), Math.PI / 2);
  const v = q.rotate(new Vec3(1, 0, 0), new Vec3());
  nearVec(v, new Vec3(0, 1, 0), 1e-15);
  const back = q.rotateInverse(v, new Vec3());
  nearVec(back, new Vec3(1, 0, 0), 1e-15);
});

test('quat multiply composes rotations and matches matrix form', () => {
  const rng = new Random(3);
  for (let i = 0; i < 50; i++) {
    const a = Quat.fromEuler(rng.range(-3, 3), rng.range(-3, 3), rng.range(-3, 3));
    const b = Quat.fromEuler(rng.range(-3, 3), rng.range(-3, 3), rng.range(-3, 3));
    const v = new Vec3(rng.range(-1, 1), rng.range(-1, 1), rng.range(-1, 1));
    const ab = Quat.multiply(a, b);
    const r1 = ab.rotate(v, new Vec3());
    const r2 = a.rotate(b.rotate(v, new Vec3()), new Vec3());
    nearVec(r1, r2, 1e-12);
    const m = new Mat3().fromQuat(ab);
    nearVec(m.mulVec(v, new Vec3()), r1, 1e-12);
    const q2 = new Quat().setFromMat3(m);
    assert.ok(Math.abs(Math.abs(q2.dot(ab)) - 1) < 1e-12);
  }
});

test('quat integrate follows constant angular velocity', () => {
  const q = new Quat();
  const w = new Vec3(0, 2, 0);
  const dt = 1 / 1000;
  for (let i = 0; i < 1000; i++) q.integrate(w, dt);
  const axis = new Vec3();
  const angle = q.toAxisAngle(axis);
  near(angle, 2, 1e-5);
  nearVec(axis, new Vec3(0, 1, 0), 1e-9);
});

test('quat setFromUnitVectors and slerp', () => {
  const a = new Vec3(1, 0, 0);
  const b = new Vec3(0, 0, 1);
  const q = new Quat().setFromUnitVectors(a, b);
  nearVec(q.rotate(a, new Vec3()), b, 1e-12);
  const opp = new Quat().setFromUnitVectors(a, new Vec3(-1, 0, 0));
  nearVec(opp.rotate(a, new Vec3()), new Vec3(-1, 0, 0), 1e-12);
  const half = new Quat().slerpQuats(new Quat(), q, 0.5);
  near(half.angleTo(new Quat()), Math.PI / 4, 1e-12);
});

test('mat3 invert, transpose and tensor rotation', () => {
  const m = Mat3.fromValues(2, 1, 0, 1, 3, 1, 0, 1, 4);
  const inv = m.clone().invert();
  const id = new Mat3().multiplyMatrices(m, inv);
  assert.ok(id.equals(new Mat3(), 1e-12));
  near(m.determinant(), 2 * 11 - 1 * 4, 1e-12);
  const q = Quat.fromEuler(0.3, -0.7, 1.1);
  const r = new Mat3().fromQuat(q);
  const rt = r.clone().transpose();
  assert.ok(new Mat3().multiplyMatrices(r, rt).equals(new Mat3(), 1e-12));
  const diag = Mat3.diagonal(1, 2, 3);
  const rotated = new Mat3().rotateTensor(r, diag);
  const manual = new Mat3().multiplyMatrices(r, diag).multiply(rt);
  assert.ok(rotated.equals(manual, 1e-12));
  assert.ok(Mat3.diagonal(0, 1, 1).invert().equals(new Mat3().setZero()), 'singular gives zero');
});

test('mat3 symmetric eigen decomposition', () => {
  const q = Quat.fromEuler(0.4, 0.2, -0.9);
  const r = new Mat3().fromQuat(q);
  const m = new Mat3().rotateTensor(r, Mat3.diagonal(1, 5, 9));
  const vals = new Vec3();
  const vecs = new Mat3();
  m.eigenSymmetric(vals, vecs);
  const sorted = [vals.x, vals.y, vals.z].sort((a, b) => a - b);
  near(sorted[0], 1, 1e-10);
  near(sorted[1], 5, 1e-10);
  near(sorted[2], 9, 1e-10);
  const col = new Vec3();
  for (let c = 0; c < 3; c++) {
    vecs.getColumn(c, col);
    const mv = m.mulVec(col, new Vec3());
    nearVec(mv, col.clone().scale(vals.get(c)), 1e-9);
  }
});

test('mat4 inverse and lookAt', () => {
  const m = new Mat4().compose(new Vec3(1, 2, 3), Quat.fromEuler(0.1, 0.2, 0.3), new Vec3(2, 2, 2));
  const inv = m.clone().invert();
  const p = new Vec3(0.5, -1, 2);
  const q = inv.transformPoint(m.transformPoint(p, new Vec3()), new Vec3());
  nearVec(q, p, 1e-12);
  const view = new Mat4().lookAt(new Vec3(0, 0, 5), new Vec3(), new Vec3(0, 1, 0));
  nearVec(view.transformPoint(new Vec3(), new Vec3()), new Vec3(0, 0, -5), 1e-12);
  const proj = new Mat4().perspective(Math.PI / 2, 1, 1, 100);
  const ndc = proj.transformPoint(new Vec3(0, 0, -1), new Vec3());
  near(ndc.z, -1, 1e-12, 'near plane maps to -1');
});

test('transform compose, inverse and relative', () => {
  const a = new Transform(new Vec3(1, 0, 0), Quat.fromAxisAngle(new Vec3(0, 1, 0), 0.5));
  const b = new Transform(new Vec3(0, 2, 0), Quat.fromAxisAngle(new Vec3(1, 0, 0), -0.3));
  const ab = new Transform().multiplyTransforms(a, b);
  const p = new Vec3(0.3, 0.4, 0.5);
  nearVec(ab.applyPoint(p, new Vec3()), a.applyPoint(b.applyPoint(p, new Vec3()), new Vec3()), 1e-12);
  const rel = new Transform().relative(a, ab);
  nearVec(rel.position, b.position, 1e-12);
  assert.ok(Math.abs(Math.abs(rel.rotation.dot(b.rotation)) - 1) < 1e-12);
  const inv = a.clone().invert();
  nearVec(inv.applyPoint(a.applyPoint(p, new Vec3()), new Vec3()), p, 1e-12);
  const alias = a.clone();
  alias.multiplyTransforms(alias, b);
  nearVec(alias.position, ab.position, 1e-12, 'aliasing compose');
});

test('aabb overlap, union, ray and transform', () => {
  const a = new AABB(new Vec3(0, 0, 0), new Vec3(1, 1, 1));
  const b = new AABB(new Vec3(0.5, 0.5, 0.5), new Vec3(2, 2, 2));
  const c = new AABB(new Vec3(1.5, 0, 0), new Vec3(2, 1, 1));
  assert.ok(a.overlaps(b));
  assert.ok(!a.overlaps(c));
  const u = new AABB().unionOf(a, c);
  assert.ok(u.contains(a) && u.contains(c));
  near(a.surfaceArea(), 6, 0);
  const inv = new Vec3(1 / 1, 1 / 0, 1 / 0);
  near(a.rayIntersect(new Vec3(-1, 0.5, 0.5), inv, 10), 1, 1e-15);
  assert.equal(a.rayIntersect(new Vec3(-1, 1.5, 0.5), inv, 10), -1);
  const t = new Transform(new Vec3(), Quat.fromAxisAngle(new Vec3(0, 0, 1), Math.PI / 4));
  const local = new AABB(new Vec3(-1, -1, -1), new Vec3(1, 1, 1));
  const w = local.transformed(t, new AABB());
  near(w.max.x, Math.SQRT2, 1e-12);
  near(w.max.z, 1, 1e-12);
});
