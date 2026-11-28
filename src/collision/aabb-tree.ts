import { Vec3 } from '../math/vec3.js';
import { AABB } from '../math/aabb.js';

const NULL = -1;

class TreeNode {
  readonly aabb = new AABB();
  parent = NULL;
  child1 = NULL;
  child2 = NULL;
  /** Leaf = 0, free node = -1. */
  height = -1;
  userData = 0;

  isLeaf(): boolean {
    return this.child1 === NULL;
  }
}

/**
 * Dynamic bounding volume tree. Leaves store "fat" AABBs (enlarged by a
 * margin) so small motions do not require tree updates. Insertion picks
 * siblings by surface area cost, and the tree is kept balanced with AVL-style
 * rotations. The design follows the dynamic tree in Box2D.
 */
export class AABBTree {
  private nodes: TreeNode[] = [];
  private freeList = NULL;
  private root = NULL;
  private _leafCount = 0;
  private readonly stack: number[] = [];
  private querying = false;
  /** Margin added on each side of a proxy's AABB. */
  readonly margin: number;
  /** How far ahead along the displacement the fat AABB is extended. */
  readonly displacementMultiplier: number;

  constructor(margin = 0.1, displacementMultiplier = 2) {
    this.margin = margin;
    this.displacementMultiplier = displacementMultiplier;
  }

  get leafCount(): number {
    return this._leafCount;
  }

  private allocate(): number {
    if (this.freeList === NULL) {
      this.nodes.push(new TreeNode());
      const id = this.nodes.length - 1;
      this.nodes[id].height = 0;
      return id;
    }
    const id = this.freeList;
    const n = this.nodes[id];
    this.freeList = n.parent;
    n.parent = NULL;
    n.child1 = NULL;
    n.child2 = NULL;
    n.height = 0;
    n.userData = 0;
    return id;
  }

  private free(id: number): void {
    const n = this.nodes[id];
    n.parent = this.freeList;
    n.height = -1;
    this.freeList = id;
  }

  /** Inserts a proxy with the tight AABB `aabb`. Returns the proxy id. */
  createProxy(aabb: AABB, userData: number): number {
    const id = this.allocate();
    const n = this.nodes[id];
    n.aabb.copy(aabb).expandByScalar(this.margin);
    n.userData = userData;
    n.height = 0;
    this.insertLeaf(id);
    this._leafCount++;
    return id;
  }

  /** Inserts a proxy with an exact fat AABB (used when restoring snapshots). */
  createProxyWithFatAABB(fat: AABB, userData: number): number {
    const id = this.allocate();
    const n = this.nodes[id];
    n.aabb.copy(fat);
    n.userData = userData;
    n.height = 0;
    this.insertLeaf(id);
    this._leafCount++;
    return id;
  }

  destroyProxy(id: number): void {
    this.removeLeaf(id);
    this.free(id);
    this._leafCount--;
  }

  /**
   * Updates a proxy. Returns true if the fat AABB had to be rebuilt (the proxy
   * moved out of it), which means new pairs may exist.
   */
  moveProxy(id: number, aabb: AABB, displacement: Vec3): boolean {
    const n = this.nodes[id];
    if (n.aabb.contains(aabb)) {
      // Still inside. Shrink if the fat box got far too large.
      const big = _big.copy(aabb).expandByScalar(this.margin * 4);
      if (big.contains(n.aabb)) return false;
    }
    this.removeLeaf(id);
    const fat = n.aabb.copy(aabb).expandByScalar(this.margin);
    _d.copy(displacement).scale(this.displacementMultiplier);
    fat.expandByDisplacement(_d);
    this.insertLeaf(id);
    return true;
  }

  getFatAABB(id: number): AABB {
    return this.nodes[id].aabb;
  }

  getUserData(id: number): number {
    return this.nodes[id].userData;
  }

  private insertLeaf(leaf: number): void {
    const nodes = this.nodes;
    if (this.root === NULL) {
      this.root = leaf;
      nodes[leaf].parent = NULL;
      return;
    }
    const leafBox = nodes[leaf].aabb;
    // Find the best sibling by descending with a surface area cost.
    let index = this.root;
    const combined = _combined;
    while (!nodes[index].isLeaf()) {
      const node = nodes[index];
      const c1 = node.child1, c2 = node.child2;
      const area = node.aabb.surfaceArea();
      combined.unionOf(node.aabb, leafBox);
      const combinedArea = combined.surfaceArea();
      const cost = 2 * combinedArea;
      const inheritance = 2 * (combinedArea - area);
      const childCost = (c: number): number => {
        combined.unionOf(leafBox, nodes[c].aabb);
        if (nodes[c].isLeaf()) return combined.surfaceArea() + inheritance;
        return combined.surfaceArea() - nodes[c].aabb.surfaceArea() + inheritance;
      };
      const cost1 = childCost(c1);
      const cost2 = childCost(c2);
      if (cost < cost1 && cost < cost2) break;
      index = cost1 < cost2 ? c1 : c2;
    }
    const sibling = index;
    const oldParent = nodes[sibling].parent;
    const newParent = this.allocate();
    const np = nodes[newParent];
    np.parent = oldParent;
    np.userData = 0;
    np.aabb.unionOf(leafBox, nodes[sibling].aabb);
    np.height = nodes[sibling].height + 1;
    if (oldParent !== NULL) {
      if (nodes[oldParent].child1 === sibling) nodes[oldParent].child1 = newParent;
      else nodes[oldParent].child2 = newParent;
    } else {
      this.root = newParent;
    }
    np.child1 = sibling;
    np.child2 = leaf;
    nodes[sibling].parent = newParent;
    nodes[leaf].parent = newParent;
    this.refit(nodes[leaf].parent);
  }

  private removeLeaf(leaf: number): void {
    const nodes = this.nodes;
    if (leaf === this.root) {
      this.root = NULL;
      return;
    }
    const parent = nodes[leaf].parent;
    const grand = nodes[parent].parent;
    const sibling = nodes[parent].child1 === leaf ? nodes[parent].child2 : nodes[parent].child1;
    if (grand !== NULL) {
      if (nodes[grand].child1 === parent) nodes[grand].child1 = sibling;
      else nodes[grand].child2 = sibling;
      nodes[sibling].parent = grand;
      this.free(parent);
      this.refit(grand);
    } else {
      this.root = sibling;
      nodes[sibling].parent = NULL;
      this.free(parent);
    }
  }

  /** Walks up from `index`, balancing and recomputing boxes and heights. */
  private refit(index: number): void {
    const nodes = this.nodes;
    while (index !== NULL) {
      index = this.balance(index);
      const n = nodes[index];
      const c1 = nodes[n.child1], c2 = nodes[n.child2];
      n.height = 1 + Math.max(c1.height, c2.height);
      n.aabb.unionOf(c1.aabb, c2.aabb);
      index = n.parent;
    }
  }

  /** Performs a left or right rotation if node A is imbalanced. Returns the new subtree root. */
  private balance(iA: number): number {
    const nodes = this.nodes;
    const A = nodes[iA];
    if (A.isLeaf() || A.height < 2) return iA;
    const iB = A.child1, iC = A.child2;
    const B = nodes[iB], C = nodes[iC];
    const bal = C.height - B.height;
    if (bal > 1) return this.rotate(iA, iC, iB, true);
    if (bal < -1) return this.rotate(iA, iB, iC, false);
    return iA;
  }

  /**
   * Promotes `iUp` (a child of A) over A. `iOther` is A's other child.
   * `upIsChild2` tells which slot of A held iUp.
   */
  private rotate(iA: number, iUp: number, iOther: number, upIsChild2: boolean): number {
    const nodes = this.nodes;
    const A = nodes[iA];
    const U = nodes[iUp];
    const iF = U.child1, iG = U.child2;
    const F = nodes[iF], G = nodes[iG];
    // Swap A and U.
    U.child1 = iA;
    U.parent = A.parent;
    A.parent = iUp;
    if (U.parent !== NULL) {
      if (nodes[U.parent].child1 === iA) nodes[U.parent].child1 = iUp;
      else nodes[U.parent].child2 = iUp;
    } else {
      this.root = iUp;
    }
    const other = nodes[iOther];
    // Keep the taller grandchild under U, give the shorter to A.
    const keep = F.height > G.height ? iF : iG;
    const give = keep === iF ? iG : iF;
    U.child2 = keep;
    if (upIsChild2) A.child2 = give;
    else A.child1 = give;
    nodes[give].parent = iA;
    A.aabb.unionOf(other.aabb, nodes[give].aabb);
    U.aabb.unionOf(A.aabb, nodes[keep].aabb);
    A.height = 1 + Math.max(other.height, nodes[give].height);
    U.height = 1 + Math.max(A.height, nodes[keep].height);
    return iUp;
  }

  /** Calls fn(proxyId) for each leaf whose fat AABB overlaps `aabb`. Stop early by returning false. */
  query(aabb: AABB, fn: (proxy: number) => boolean | void): void {
    if (this.root === NULL) return;
    // Reuse one stack, but fall back to a fresh one if a callback queries again.
    const stack = this.querying ? [] : this.stack;
    this.querying = true;
    let top = 0;
    stack[top++] = this.root;
    const nodes = this.nodes;
    while (top > 0) {
      const id = stack[--top];
      const n = nodes[id];
      if (!n.aabb.overlaps(aabb)) continue;
      if (n.isLeaf()) {
        if (fn(id) === false) break;
      } else {
        stack[top++] = n.child1;
        stack[top++] = n.child2;
      }
    }
    if (stack === this.stack) this.querying = false;
  }

  /**
   * Ray traversal for origin + t * dir, t in [0, maxT]. fn returns the new
   * max t (to clip the ray), or a negative value to stop.
   */
  raycast(origin: Vec3, dir: Vec3, maxT: number, fn: (proxy: number, maxT: number) => number): void {
    if (this.root === NULL) return;
    const inv = _inv.set(1 / dir.x, 1 / dir.y, 1 / dir.z);
    const stack: number[] = [this.root];
    const nodes = this.nodes;
    let tMax = maxT;
    while (stack.length > 0) {
      const id = stack.pop()!;
      const n = nodes[id];
      if (n.aabb.rayIntersect(origin, inv, tMax) < 0) continue;
      if (n.isLeaf()) {
        const r = fn(id, tMax);
        if (r < 0) return;
        tMax = r;
      } else {
        stack.push(n.child1, n.child2);
      }
    }
  }

  /** Tree height (0 for a single leaf, -1 when empty). */
  height(): number {
    return this.root === NULL ? -1 : this.nodes[this.root].height;
  }

  /** Checks parent links, heights and boxes. Throws on the first problem. For tests. */
  validate(): void {
    if (this.root === NULL) return;
    let leaves = 0;
    const walk = (id: number, parent: number): void => {
      const n = this.nodes[id];
      if (n.parent !== parent) throw new Error('bad parent link');
      if (n.isLeaf()) {
        leaves++;
        if (n.height !== 0) throw new Error('leaf height');
        return;
      }
      walk(n.child1, id);
      walk(n.child2, id);
      const c1 = this.nodes[n.child1], c2 = this.nodes[n.child2];
      if (n.height !== 1 + Math.max(c1.height, c2.height)) throw new Error('bad height');
      if (!n.aabb.contains(c1.aabb) || !n.aabb.contains(c2.aabb)) throw new Error('box does not contain children');
    };
    walk(this.root, NULL);
    if (leaves !== this._leafCount) throw new Error('leaf count mismatch');
  }
}

const _big = new AABB();
const _d = new Vec3();
const _combined = new AABB();
const _inv = new Vec3();
