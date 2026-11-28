import type { Vec3 } from '../math/vec3.js';
import type { AABB } from '../math/aabb.js';
import { AABBTree } from './aabb-tree.js';

/**
 * Collision filter: two objects can collide when each one's group bits
 * intersect the other's mask bits.
 */
export function shouldCollide(groupA: number, maskA: number, groupB: number, maskB: number): boolean {
  return (groupA & maskB) !== 0 && (groupB & maskA) !== 0;
}

/**
 * Broadphase on top of the dynamic AABB tree. Proxies whose fat AABB had to
 * be rebuilt are put in a move buffer, and only those are used to look for
 * new pairs. Existing pairs are kept by the caller until their fat AABBs stop
 * overlapping.
 */
export class BroadPhase {
  readonly tree: AABBTree;
  private moveBuffer: number[] = [];
  private moved: Uint8Array = new Uint8Array(64);

  constructor(margin = 0.1) {
    this.tree = new AABBTree(margin);
  }

  private markMoved(id: number): void {
    if (id >= this.moved.length) {
      const grown = new Uint8Array(Math.max(id + 1, this.moved.length * 2));
      grown.set(this.moved);
      this.moved = grown;
    }
    if (this.moved[id] === 0) {
      this.moved[id] = 1;
      this.moveBuffer.push(id);
    }
  }

  createProxy(aabb: AABB, userData: number): number {
    const id = this.tree.createProxy(aabb, userData);
    this.markMoved(id);
    return id;
  }

  createProxyWithFatAABB(fat: AABB, userData: number): number {
    const id = this.tree.createProxyWithFatAABB(fat, userData);
    this.markMoved(id);
    return id;
  }

  destroyProxy(id: number): void {
    if (id < this.moved.length && this.moved[id]) {
      this.moved[id] = 0;
      const i = this.moveBuffer.indexOf(id);
      if (i >= 0) this.moveBuffer.splice(i, 1);
    }
    this.tree.destroyProxy(id);
  }

  /** Updates a proxy's AABB. `displacement` is the expected motion this step, used to extend the fat AABB. */
  moveProxy(id: number, aabb: AABB, displacement: Vec3): void {
    if (this.tree.moveProxy(id, aabb, displacement)) this.markMoved(id);
  }

  /** Forces the proxy to be re-tested for new pairs on the next update. */
  touchProxy(id: number): void {
    this.markMoved(id);
  }

  getFatAABB(id: number): AABB {
    return this.tree.getFatAABB(id);
  }

  testOverlap(a: number, b: number): boolean {
    return this.tree.getFatAABB(a).overlaps(this.tree.getFatAABB(b));
  }

  /**
   * Reports every potentially new pair as (userDataA, userDataB). A pair may
   * be reported that already exists; the caller deduplicates.
   */
  updatePairs(fn: (userA: number, userB: number) => void): void {
    const tree = this.tree;
    const buffer = this.moveBuffer;
    // Sort for a deterministic order independent of insertion history.
    buffer.sort((a, b) => a - b);
    for (const id of buffer) {
      const fat = tree.getFatAABB(id);
      const userA = tree.getUserData(id);
      tree.query(fat, (other) => {
        if (other === id) return;
        // When both moved, report the pair only once.
        if (this.moved[other] && other < id) return;
        fn(userA, tree.getUserData(other));
      });
    }
    for (const id of buffer) this.moved[id] = 0;
    buffer.length = 0;
  }

  get proxyCount(): number {
    return this.tree.leafCount;
  }
}
