import { test } from 'node:test';
import assert from 'node:assert/strict';
import { Vec3, Quat, Transform, AABB, Random } from '../src/math/index.js';
import {
  SphereShape, BoxShape, CapsuleShape, CylinderShape, ConvexHullShape, CompoundShape,
  TriangleMeshShape, HeightfieldShape, LocalRayHit, EdgeType, TriangleShape, Shape,
} from '../src/shapes/index.js';
import { near, nearVec } from './helpers.js';

function boxPoints(hx: number, hy: number, hz: number): Vec3[] {
  const pts: Vec3[] = [];
  for (let i = 0; i < 8; i++) pts.push(new Vec3(i & 1 ? hx : -hx, i & 2 ? hy : -hy, i & 4 ? hz : -hz));
  return pts;
}

/** Monte Carlo inertia about the origin for a shape, using its own raycast-free inside test. */
function monteCarloInertia(inside: (p: Vec3) => boolean, half: Vec3, samples: number, seed: number): { vol: number; ixx: number; iyy: number; izz: number } {
  const rng = new Random(seed);
  const p = new Vec3();
  let hits = 0, ixx = 0, iyy = 0, izz = 0;
  for (let s = 0; s < samples; s++) {
    p.set(rng.range(-half.x, half.x), rng.range(-half.y, half.y), rng.range(-half.z, half.z));
    if (!inside(p)) continue;
    hits++;
    ixx += p.y * p.y + p.z * p.z;
    iyy += p.x * p.x + p.z * p.z;
    izz += p.x * p.x + p.y * p.y;
  }
  const boxVol = 8 * half.x * half.y * half.z;
  const vol = (hits / samples) * boxVol;
  const k = boxVol / samples; // per-sample volume, density 1
  return { vol, ixx: ixx * k, iyy: iyy * k, izz: izz * k };
}

test('sphere mass properties match 2/5 m r^2', () => {
  const s = new SphereShape(0.5);
  const mp = s.computeMassProperties(2);
  near(mp.mass, 2 * (4 / 3) * Math.PI * 0.125, 1e-12);
  near(mp.inertia.get(0, 0), 0.4 * mp.mass * 0.25, 1e-12);
  near(mp.inertia.get(0, 1), 0, 0);
});

test('box mass properties match m (b^2 + c^2) / 12 for full sides', () => {
  const b = new BoxShape(new Vec3(1, 2, 3));
  const mp = b.computeMassProperties(1);
  near(mp.mass, 48, 1e-12);
  // full sides 2, 4, 6
  near(mp.inertia.get(0, 0), (48 * (16 + 36)) / 12, 1e-9);
  near(mp.inertia.get(1, 1), (48 * (4 + 36)) / 12, 1e-9);
  near(mp.inertia.get(2, 2), (48 * (4 + 16)) / 12, 1e-9);
});

test('cylinder mass properties match formulas', () => {
  const c = new CylinderShape(0.5, 1);
  const mp = c.computeMassProperties(3);
  const m = 3 * Math.PI * 0.25 * 2;
  near(mp.mass, m, 1e-12);
  near(mp.inertia.get(1, 1), 0.5 * m * 0.25, 1e-12);
  near(mp.inertia.get(0, 0), (m * (3 * 0.25 + 4)) / 12, 1e-12);
});

test('capsule inertia agrees with Monte Carlo integration', () => {
  const cap = new CapsuleShape(0.4, 0.6);
  const mp = cap.computeMassProperties(1);
  near(mp.mass, cap.volume(), 1e-12);
  const inside = (p: Vec3): boolean => {
    const cy = Math.max(-0.6, Math.min(0.6, p.y));
    return p.x * p.x + (p.y - cy) ** 2 + p.z * p.z <= 0.16;
  };
  const mc = monteCarloInertia(inside, new Vec3(0.4, 1.0, 0.4), 400000, 11);
  near(mc.vol / mp.mass, 1, 0.01, 'volume');
  near(mc.ixx / mp.inertia.get(0, 0), 1, 0.015, 'ixx');
  near(mc.iyy / mp.inertia.get(1, 1), 1, 0.015, 'iyy');
});

test('convex hull of box corners has six quad faces and box mass properties', () => {
  const pts = boxPoints(0.5, 1, 1.5);
  // Add interior points that must be dropped.
  pts.push(new Vec3(0, 0, 0), new Vec3(0.1, 0.2, 0.3));
  const hull = new ConvexHullShape(pts);
  assert.equal(hull.vertices.length, 8);
  assert.equal(hull.faces.length, 6);
  for (const f of hull.faces) assert.equal(f.indices.length, 4);
  const box = new BoxShape(new Vec3(0.5, 1, 1.5));
  const a = hull.computeMassProperties(2);
  const b = box.computeMassProperties(2);
  near(a.mass, b.mass, 1e-9);
  nearVec(a.center, new Vec3(), 1e-12);
  assert.ok(a.inertia.equals(b.inertia, 1e-9), 'inertia tensor');
});

test('convex hull of an offset rotated tetrahedron', () => {
  // Regular-ish tetrahedron: volume and centroid known analytically.
  const pts = [new Vec3(0, 0, 0), new Vec3(1, 0, 0), new Vec3(0, 1, 0), new Vec3(0, 0, 1)];
  const off = new Vec3(3, -2, 1);
  const q = Quat.fromEuler(0.3, 0.5, -0.2);
  const moved = pts.map((p) => q.rotate(p, new Vec3()).add(off));
  const hull = new ConvexHullShape(moved);
  assert.equal(hull.faces.length, 4);
  const mp = hull.computeMassProperties(1);
  near(mp.mass, 1 / 6, 1e-12);
  nearVec(mp.center, q.rotate(new Vec3(0.25, 0.25, 0.25), new Vec3()).add(off), 1e-12);
  // Faces point outward.
  for (const f of hull.faces) assert.ok(f.normal.dot(Vec3.sub(hull.vertices[f.indices[0]], mp.center)) > 0);
});

test('convex hull of random sphere points approaches sphere properties', () => {
  const rng = new Random(5);
  const pts: Vec3[] = [];
  for (let i = 0; i < 800; i++) {
    const v = new Vec3(rng.range(-1, 1), rng.range(-1, 1), rng.range(-1, 1));
    if (v.lengthSq() < 1e-6) continue;
    pts.push(v.normalize());
  }
  const hull = new ConvexHullShape(pts);
  const mp = hull.computeMassProperties(1);
  near(mp.mass / ((4 / 3) * Math.PI), 1, 0.02);
  near(mp.inertia.get(0, 0) / (0.4 * mp.mass), 1, 0.03);
  // Every input point is inside or on the hull.
  for (const p of pts) {
    for (const f of hull.faces) assert.ok(f.normal.dot(p) - f.offset < 1e-9);
  }
  // Euler characteristic of the triangle-merged polyhedron.
  let edges = 0;
  for (const f of hull.faces) edges += f.indices.length;
  assert.equal(hull.vertices.length - edges / 2 + hull.faces.length, 2);
});

test('quickhull rejects degenerate input', () => {
  assert.throws(() => new ConvexHullShape([new Vec3(0, 0, 0), new Vec3(1, 0, 0), new Vec3(0, 1, 0), new Vec3(1, 1, 0)]));
});

test('compound mass uses the parallel axis theorem', () => {
  const box = new BoxShape(new Vec3(0.5, 0.5, 0.5));
  const comp = new CompoundShape([
    { shape: box, transform: new Transform(new Vec3(-1, 0, 0)) },
    { shape: box, transform: new Transform(new Vec3(1, 0, 0)) },
  ]);
  const mp = comp.computeMassProperties(1);
  near(mp.mass, 2, 1e-12);
  nearVec(mp.center, new Vec3(), 1e-12);
  const single = box.computeMassProperties(1).inertia.get(0, 0);
  near(mp.inertia.get(0, 0), 2 * single, 1e-12);
  near(mp.inertia.get(1, 1), 2 * (single + 1), 1e-12);
  // Rotated child: a long box turned 90 degrees about Z swaps its X and Y inertia.
  const long = new BoxShape(new Vec3(2, 0.5, 0.5));
  const rot = new CompoundShape([{ shape: long, transform: new Transform(new Vec3(), Quat.fromAxisAngle(new Vec3(0, 0, 1), Math.PI / 2)) }]);
  const a = long.computeMassProperties(1).inertia;
  const b = rot.computeMassProperties(1).inertia;
  near(b.get(0, 0), a.get(1, 1), 1e-9);
  near(b.get(1, 1), a.get(0, 0), 1e-9);
});

function rayCheck(shape: Shape, origin: Vec3, dir: Vec3, expectT: number, expectN: Vec3 | null): void {
  const hit = new LocalRayHit();
  const ok = shape.raycastLocal(origin, dir, 100, hit);
  if (expectT < 0) {
    assert.ok(!ok, `expected miss on ${ShapeName(shape)}`);
    return;
  }
  assert.ok(ok, `expected hit on ${ShapeName(shape)}`);
  near(hit.t, expectT, 1e-9, ShapeName(shape));
  if (expectN) nearVec(hit.normal, expectN, 1e-9, ShapeName(shape));
}

function ShapeName(s: Shape): string {
  return s.constructor.name;
}

test('raycasts against primitive shapes', () => {
  const down = new Vec3(0, -1, 0);
  rayCheck(new SphereShape(1), new Vec3(0, 5, 0), down, 4, new Vec3(0, 1, 0));
  rayCheck(new SphereShape(1), new Vec3(2, 5, 0), down, -1, null);
  rayCheck(new BoxShape(new Vec3(1, 2, 3)), new Vec3(0.5, 5, 0), down, 3, new Vec3(0, 1, 0));
  rayCheck(new BoxShape(new Vec3(1, 2, 3)), new Vec3(-5, 0, 0), new Vec3(1, 0, 0), 4, new Vec3(-1, 0, 0));
  rayCheck(new CapsuleShape(0.5, 1), new Vec3(0, 5, 0), down, 3.5, new Vec3(0, 1, 0));
  rayCheck(new CapsuleShape(0.5, 1), new Vec3(5, 0.3, 0), new Vec3(-1, 0, 0), 4.5, new Vec3(1, 0, 0));
  rayCheck(new CylinderShape(0.5, 1), new Vec3(0.2, 5, 0), down, 4, new Vec3(0, 1, 0));
  rayCheck(new CylinderShape(0.5, 1), new Vec3(0, 0, -5), new Vec3(0, 0, 1), 4.5, new Vec3(0, 0, -1));
  rayCheck(new CylinderShape(0.5, 1), new Vec3(0.6, 5, 0), down, -1, null);
  const hull = new ConvexHullShape(boxPoints(1, 1, 1));
  rayCheck(hull, new Vec3(0, 0, 5), new Vec3(0, 0, -1), 4, new Vec3(0, 0, 1));
  rayCheck(hull, new Vec3(0, 3, 5), new Vec3(0, 0, -1), -1, null);
});

test('support functions return farthest points', () => {
  const rng = new Random(2);
  const shapes = [new BoxShape(new Vec3(1, 0.5, 2)), new CylinderShape(0.7, 0.4), new CapsuleShape(0.3, 1), new SphereShape(0.8)];
  const out = new Vec3();
  for (const s of shapes) {
    for (let i = 0; i < 50; i++) {
      const d = new Vec3(rng.range(-1, 1), rng.range(-1, 1), rng.range(-1, 1)).normalize();
      s.support(d, out);
      // Compare with a ray from far away against the shape along -d through the support point's projection:
      // the support value must be at least the value of any surface point found by rays.
      const hit = new LocalRayHit();
      const origin = d.clone().scale(10);
      if (s.raycastLocal(origin, d.clone().negate(), 20, hit)) {
        const p = origin.clone().addScaled(d, -hit.t);
        assert.ok(out.dot(d) >= p.dot(d) - 1e-9);
      }
    }
  }
});

test('triangle mesh BVH query matches brute force', () => {
  const rng = new Random(9);
  const verts: number[] = [];
  const idx: number[] = [];
  for (let t = 0; t < 300; t++) {
    const cx = rng.range(-20, 20), cy = rng.range(-5, 5), cz = rng.range(-20, 20);
    for (let k = 0; k < 3; k++) verts.push(cx + rng.range(-1, 1), cy + rng.range(-1, 1), cz + rng.range(-1, 1));
    idx.push(t * 3, t * 3 + 1, t * 3 + 2);
  }
  const mesh = new TriangleMeshShape(verts, idx);
  const tri = new TriangleShape();
  const tb = new AABB();
  for (let q = 0; q < 50; q++) {
    const c = new Vec3(rng.range(-20, 20), rng.range(-5, 5), rng.range(-20, 20));
    const box = AABB.fromCenterExtents(c, new Vec3(rng.range(0.5, 5), rng.range(0.5, 5), rng.range(0.5, 5)));
    const fromTree = new Set<number>();
    mesh.queryTriangles(box, (i) => fromTree.add(i));
    for (let i = 0; i < mesh.triangleCount; i++) {
      mesh.getTriangle(i, tri);
      tri.computeLocalBounds(tb);
      if (tb.overlaps(box)) assert.ok(fromTree.has(i), 'tree missed a triangle');
    }
  }
  // Raycast against mesh equals brute force closest.
  const hit = new LocalRayHit();
  for (let q = 0; q < 50; q++) {
    const o = new Vec3(rng.range(-25, 25), 20, rng.range(-25, 25));
    const d = new Vec3(rng.range(-0.3, 0.3), -1, rng.range(-0.3, 0.3));
    let best = Infinity;
    for (let i = 0; i < mesh.triangleCount; i++) {
      mesh.getTriangle(i, tri);
      const h = new LocalRayHit();
      if (tri.raycastLocal(o, d, 100, h) && h.t < best) best = h.t;
    }
    const ok = mesh.raycastLocal(o, d, 100, hit);
    if (best === Infinity) assert.ok(!ok);
    else {
      assert.ok(ok);
      near(hit.t, best, 1e-12);
    }
  }
});

function gridMesh(n: number, size: number, heightFn: (x: number, z: number) => number): TriangleMeshShape {
  const verts: number[] = [];
  const idx: number[] = [];
  for (let j = 0; j <= n; j++) {
    for (let i = 0; i <= n; i++) {
      const x = (i / n - 0.5) * size, z = (j / n - 0.5) * size;
      verts.push(x, heightFn(x, z), z);
    }
  }
  for (let j = 0; j < n; j++) {
    for (let i = 0; i < n; i++) {
      const a = j * (n + 1) + i, b = a + 1, c = a + n + 1, d = c + 1;
      idx.push(a, c, b, b, c, d);
    }
  }
  return new TriangleMeshShape(verts, idx);
}

test('triangle mesh edge classification', () => {
  const flat = gridMesh(4, 4, () => 0);
  const tri = new TriangleShape();
  let internal = 0, boundary = 0;
  for (let t = 0; t < flat.triangleCount; t++) {
    flat.getTriangle(t, tri);
    near(tri.normal.y, 1, 1e-12, 'grid winding faces up');
    for (const e of tri.edgeTypes) {
      if (e === EdgeType.Internal) internal++;
      if (e === EdgeType.Boundary) boundary++;
      assert.notEqual(e, EdgeType.Convex);
    }
  }
  assert.equal(boundary, 16);
  // A ridge: z < 0 rises, z > 0 falls, so edges along z = 0 are convex.
  const ridge = gridMesh(2, 4, (_x, z) => -Math.abs(z));
  let convex = 0;
  for (let t = 0; t < ridge.triangleCount; t++) {
    ridge.getTriangle(t, tri);
    for (const e of tri.edgeTypes) if (e === EdgeType.Convex) convex++;
  }
  assert.ok(convex >= 4);
});

test('heightfield triangles, height lookup and raycast', () => {
  const nx = 9, nz = 7;
  const heights: number[] = [];
  for (let j = 0; j < nz; j++) for (let i = 0; i < nx; i++) heights.push(Math.sin(i * 0.7) * 0.5 + Math.cos(j * 0.4) * 0.3);
  const hf = new HeightfieldShape(heights, nx, nz, 1.5, 2);
  const tri = new TriangleShape();
  for (let t = 0; t < hf.triangleCount; t++) {
    hf.getTriangle(t, tri);
    assert.ok(tri.normal.y > 0, 'triangles face up');
  }
  const rng = new Random(4);
  const hit = new LocalRayHit();
  for (let q = 0; q < 100; q++) {
    const x = rng.range(-5.5, 5.5), z = rng.range(-5.5, 5.5);
    const h = hf.heightAt(x, z);
    assert.ok(Number.isFinite(h));
    const ok = hf.raycastLocal(new Vec3(x, 10, z), new Vec3(0, -1, 0), 20, hit);
    assert.ok(ok, 'vertical ray hits');
    near(10 - hit.t, h, 1e-9);
    // Slanted ray: hit point lies on the surface.
    const o = new Vec3(rng.range(-6, 6), 5, rng.range(-6, 6));
    const d = new Vec3(rng.range(-1, 1), -1, rng.range(-1, 1));
    if (hf.raycastLocal(o, d, 20, hit)) {
      const p = o.clone().addScaled(d, hit.t);
      near(p.y, hf.heightAt(p.x, p.z), 1e-9, 'slanted');
    }
  }
  // Query returns triangles under a box.
  const found: number[] = [];
  hf.queryTriangles(new AABB(new Vec3(-0.1, -5, -0.1), new Vec3(0.1, 5, 0.1)), (i) => found.push(i));
  assert.ok(found.length >= 2 && found.length <= 8);
});

test('shape bounds contain the shape for random rotations', () => {
  const rng = new Random(12);
  const shapes: Shape[] = [new BoxShape(new Vec3(1, 0.2, 0.5)), new CapsuleShape(0.3, 0.8), new CylinderShape(0.5, 0.9), new ConvexHullShape(boxPoints(0.3, 0.6, 0.9))];
  const b = new AABB();
  const p = new Vec3();
  for (const s of shapes) {
    for (let i = 0; i < 20; i++) {
      const t = new Transform(new Vec3(rng.range(-3, 3), rng.range(-3, 3), rng.range(-3, 3)), Quat.fromEuler(rng.range(-3, 3), rng.range(-3, 3), rng.range(-3, 3)));
      s.computeBounds(t, b);
      if (s instanceof BoxShape || s instanceof CapsuleShape || s instanceof CylinderShape || s instanceof ConvexHullShape) {
        for (let k = 0; k < 30; k++) {
          const d = new Vec3(rng.range(-1, 1), rng.range(-1, 1), rng.range(-1, 1)).normalize();
          const ld = t.applyInverseDirection(d, new Vec3());
          s.support(ld, p);
          t.applyPoint(p, p);
          assert.ok(b.containsPoint(p.clone().addScaled(d, -1e-9)), 'support point inside bounds');
        }
      }
    }
  }
});
