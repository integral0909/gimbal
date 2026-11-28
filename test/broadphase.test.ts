import { test } from 'node:test';
import assert from 'node:assert/strict';
import { Vec3, AABB, Random } from '../src/math/index.js';
import { AABBTree, BroadPhase, shouldCollide } from '../src/collision/index.js';

function randomBox(rng: Random, range: number, maxSize: number): AABB {
  const c = new Vec3(rng.range(-range, range), rng.range(-range, range), rng.range(-range, range));
  const h = new Vec3(rng.range(0.05, maxSize), rng.range(0.05, maxSize), rng.range(0.05, maxSize));
  return AABB.fromCenterExtents(c, h);
}

test('aabb tree query matches brute force and stays valid', () => {
  const rng = new Random(42);
  const tree = new AABBTree(0.1);
  const boxes = new Map<number, AABB>();
  for (let i = 0; i < 500; i++) {
    const b = randomBox(rng, 30, 2);
    const id = tree.createProxy(b, i);
    boxes.set(id, b);
  }
  tree.validate();
  // Remove a third, move a third.
  const ids = [...boxes.keys()];
  for (let i = 0; i < ids.length; i += 3) {
    tree.destroyProxy(ids[i]);
    boxes.delete(ids[i]);
  }
  for (let i = 1; i < ids.length; i += 3) {
    const b = randomBox(rng, 30, 2);
    tree.moveProxy(ids[i], b, new Vec3(rng.range(-1, 1), 0, 0));
    boxes.set(ids[i], b);
  }
  tree.validate();
  assert.ok(tree.height() < 30, `tree height ${tree.height()} is too large`);
  for (let q = 0; q < 100; q++) {
    const query = randomBox(rng, 30, 5);
    const found = new Set<number>();
    tree.query(query, (id) => {
      found.add(id);
    });
    for (const [id, b] of boxes) {
      if (b.overlaps(query)) assert.ok(found.has(id), 'tree query missed an overlap');
      if (found.has(id)) assert.ok(tree.getFatAABB(id).overlaps(query));
    }
  }
});

test('aabb tree raycast reports every box the ray crosses', () => {
  const rng = new Random(8);
  const tree = new AABBTree(0);
  const boxes = new Map<number, AABB>();
  for (let i = 0; i < 300; i++) {
    const b = randomBox(rng, 20, 1.5);
    boxes.set(tree.createProxy(b, i), b);
  }
  for (let q = 0; q < 100; q++) {
    const o = new Vec3(rng.range(-25, 25), rng.range(-25, 25), rng.range(-25, 25));
    const d = new Vec3(rng.range(-1, 1), rng.range(-1, 1), rng.range(-1, 1)).normalize();
    const inv = new Vec3(1 / d.x, 1 / d.y, 1 / d.z);
    const hit = new Set<number>();
    tree.raycast(o, d, 50, (id, maxT) => {
      hit.add(id);
      return maxT;
    });
    for (const [id, b] of boxes) {
      if (b.rayIntersect(o, inv, 50) >= 0) assert.ok(hit.has(id));
    }
  }
});

test('broadphase pairs match brute force over random motion', () => {
  const rng = new Random(1234);
  const bp = new BroadPhase(0.2);
  const n = 400;
  const tight: AABB[] = [];
  const proxies: number[] = [];
  for (let i = 0; i < n; i++) {
    const b = randomBox(rng, 25, 1.5);
    tight.push(b);
    proxies.push(bp.createProxy(b, i));
  }
  const pairs = new Set<number>();
  const key = (a: number, b: number): number => Math.min(a, b) * n + Math.max(a, b);
  for (let step = 0; step < 30; step++) {
    // Move a random subset by small amounts.
    for (let i = 0; i < n; i++) {
      if (rng.next() < 0.3) {
        const d = new Vec3(rng.range(-0.5, 0.5), rng.range(-0.5, 0.5), rng.range(-0.5, 0.5));
        tight[i].min.add(d);
        tight[i].max.add(d);
        bp.moveProxy(proxies[i], tight[i], d);
      }
    }
    bp.updatePairs((a, b) => {
      assert.notEqual(a, b);
      pairs.add(key(a, b));
    });
    // Drop pairs whose fat boxes separated, like the world does.
    for (const k of [...pairs]) {
      const a = Math.floor(k / n), b = k % n;
      if (!bp.testOverlap(proxies[a], proxies[b])) pairs.delete(k);
    }
    // Every overlapping pair of tight boxes must be known.
    let overlapping = 0;
    for (let i = 0; i < n; i++) {
      for (let j = i + 1; j < n; j++) {
        if (tight[i].overlaps(tight[j])) {
          overlapping++;
          assert.ok(pairs.has(key(i, j)), `missing pair ${i}-${j} at step ${step}`);
        }
      }
    }
    assert.ok(overlapping > 0);
  }
  bp.tree.validate();
});

test('collision filter groups and masks', () => {
  assert.ok(shouldCollide(1, 0xffff, 2, 0xffff));
  assert.ok(!shouldCollide(1, 0xfffe, 1, 0xfffe));
  assert.ok(!shouldCollide(2, 1, 4, 0xffff));
  assert.ok(shouldCollide(2, 4, 4, 2));
});
