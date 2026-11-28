import { Vec3 } from '../math/vec3.js';
import { AABB } from '../math/aabb.js';
import { LocalRayHit, MassProperties, Shape, ShapeType } from './shape.js';
import { EdgeType, TriangleShape, TriangleSource, classifyEdge, computeTriangleNormal, rayTriangle } from './triangle.js';

const LEAF_SIZE = 4;

/**
 * Static bounding volume hierarchy over triangles. Built once by splitting at
 * the median centroid along the longest axis. Nodes live in flat typed arrays.
 */
export class TriangleBVH {
  /** min x,y,z then max x,y,z per node. */
  readonly bounds: Float64Array;
  /** For inner nodes: index of the right child (left child is node + 1). For leaves: -1. */
  readonly right: Int32Array;
  /** For leaves: first entry in `order` and the count. */
  readonly start: Int32Array;
  readonly count: Int32Array;
  /** Triangle indices in leaf order. */
  readonly order: Int32Array;
  readonly nodeCount: number;

  constructor(triBounds: Float64Array, triCount: number) {
    const maxNodes = Math.max(1, 2 * triCount);
    const bounds = new Float64Array(maxNodes * 6);
    const right = new Int32Array(maxNodes);
    const start = new Int32Array(maxNodes);
    const count = new Int32Array(maxNodes);
    const order = new Int32Array(triCount);
    const centroid = new Float64Array(triCount * 3);
    for (let i = 0; i < triCount; i++) {
      order[i] = i;
      for (let a = 0; a < 3; a++) centroid[i * 3 + a] = (triBounds[i * 6 + a] + triBounds[i * 6 + 3 + a]) * 0.5;
    }
    let nodes = 0;
    const build = (lo: number, hi: number): number => {
      const node = nodes++;
      let mnx = Infinity, mny = Infinity, mnz = Infinity, mxx = -Infinity, mxy = -Infinity, mxz = -Infinity;
      let cmnx = Infinity, cmny = Infinity, cmnz = Infinity, cmxx = -Infinity, cmxy = -Infinity, cmxz = -Infinity;
      for (let k = lo; k < hi; k++) {
        const t = order[k] * 6;
        mnx = Math.min(mnx, triBounds[t]); mny = Math.min(mny, triBounds[t + 1]); mnz = Math.min(mnz, triBounds[t + 2]);
        mxx = Math.max(mxx, triBounds[t + 3]); mxy = Math.max(mxy, triBounds[t + 4]); mxz = Math.max(mxz, triBounds[t + 5]);
        const c = order[k] * 3;
        cmnx = Math.min(cmnx, centroid[c]); cmny = Math.min(cmny, centroid[c + 1]); cmnz = Math.min(cmnz, centroid[c + 2]);
        cmxx = Math.max(cmxx, centroid[c]); cmxy = Math.max(cmxy, centroid[c + 1]); cmxz = Math.max(cmxz, centroid[c + 2]);
      }
      const b = node * 6;
      bounds[b] = mnx; bounds[b + 1] = mny; bounds[b + 2] = mnz;
      bounds[b + 3] = mxx; bounds[b + 4] = mxy; bounds[b + 5] = mxz;
      if (hi - lo <= LEAF_SIZE) {
        right[node] = -1;
        start[node] = lo;
        count[node] = hi - lo;
        return node;
      }
      const ex = cmxx - cmnx, ey = cmxy - cmny, ez = cmxz - cmnz;
      const axis = ex >= ey && ex >= ez ? 0 : ey >= ez ? 1 : 2;
      // Sort the range by centroid on that axis (stable, deterministic).
      const slice = Array.from(order.subarray(lo, hi));
      slice.sort((p, q) => centroid[p * 3 + axis] - centroid[q * 3 + axis] || p - q);
      order.set(slice, lo);
      const mid = (lo + hi) >> 1;
      build(lo, mid);
      right[node] = build(mid, hi);
      return node;
    };
    if (triCount > 0) build(0, triCount);
    this.nodeCount = nodes;
    this.bounds = bounds;
    this.right = right;
    this.start = start;
    this.count = count;
    this.order = order;
  }

  /** Calls fn for every triangle whose bounds overlap the box. */
  query(box: AABB, fn: (tri: number) => void): void {
    if (this.nodeCount === 0) return;
    const stack: number[] = [0];
    const bd = this.bounds;
    while (stack.length > 0) {
      const node = stack.pop()!;
      const b = node * 6;
      if (
        box.max.x < bd[b] || box.min.x > bd[b + 3] ||
        box.max.y < bd[b + 1] || box.min.y > bd[b + 4] ||
        box.max.z < bd[b + 2] || box.min.z > bd[b + 5]
      ) continue;
      if (this.right[node] < 0) {
        const s = this.start[node];
        const e = s + this.count[node];
        for (let k = s; k < e; k++) fn(this.order[k]);
      } else {
        stack.push(this.right[node]);
        stack.push(node + 1);
      }
    }
  }

  /** Ray traversal. fn returns a new max t (to shrink the ray) or the current one. */
  raycast(origin: Vec3, dir: Vec3, maxT: number, fn: (tri: number, maxT: number) => number): void {
    if (this.nodeCount === 0) return;
    const inv = new Vec3(1 / dir.x, 1 / dir.y, 1 / dir.z);
    const box = new AABB();
    const stack: number[] = [0];
    const bd = this.bounds;
    let tMax = maxT;
    while (stack.length > 0) {
      const node = stack.pop()!;
      const b = node * 6;
      box.setValues(bd[b], bd[b + 1], bd[b + 2], bd[b + 3], bd[b + 4], bd[b + 5]);
      if (box.rayIntersect(origin, inv, tMax) < 0) continue;
      if (this.right[node] < 0) {
        const s = this.start[node];
        const e = s + this.count[node];
        for (let k = s; k < e; k++) tMax = fn(this.order[k], tMax);
      } else {
        stack.push(this.right[node]);
        stack.push(node + 1);
      }
    }
  }
}

/**
 * Static triangle mesh. Triangles are wound counter-clockwise when seen from
 * the front. Shared edges are found at build time and classified so contacts
 * on flat or concave internal edges can be corrected (no bumps when sliding
 * across triangle borders).
 */
export class TriangleMeshShape extends Shape implements TriangleSource {
  readonly type = ShapeType.TriangleMesh;
  readonly vertices: Float64Array;
  readonly indices: Uint32Array;
  readonly triangleCount: number;
  readonly bvh: TriangleBVH;
  readonly normals: Float64Array;
  /** EdgeType per triangle edge (3 per triangle). */
  readonly edgeTypes: Uint8Array;
  private readonly _bounds = new AABB();
  private readonly _radius: number;

  constructor(vertices: ArrayLike<number>, indices: ArrayLike<number>) {
    super();
    if (indices.length % 3 !== 0) throw new Error('index count must be a multiple of 3');
    this.vertices = Float64Array.from(vertices);
    this.indices = Uint32Array.from(indices);
    const triCount = (this.triangleCount = this.indices.length / 3);
    const triBounds = new Float64Array(triCount * 6);
    this.normals = new Float64Array(triCount * 3);
    const a = new Vec3(), b = new Vec3(), c = new Vec3(), n = new Vec3();
    let radius = 0;
    for (let i = 0; i < this.vertices.length; i += 3) {
      radius = Math.max(radius, Math.hypot(this.vertices[i], this.vertices[i + 1], this.vertices[i + 2]));
      this._bounds.expandByPoint(a.fromArray(this.vertices, i));
    }
    this._radius = radius;
    for (let t = 0; t < triCount; t++) {
      this.vertex(this.indices[t * 3], a);
      this.vertex(this.indices[t * 3 + 1], b);
      this.vertex(this.indices[t * 3 + 2], c);
      computeTriangleNormal(a, b, c, n);
      this.normals[t * 3] = n.x;
      this.normals[t * 3 + 1] = n.y;
      this.normals[t * 3 + 2] = n.z;
      triBounds[t * 6] = Math.min(a.x, b.x, c.x);
      triBounds[t * 6 + 1] = Math.min(a.y, b.y, c.y);
      triBounds[t * 6 + 2] = Math.min(a.z, b.z, c.z);
      triBounds[t * 6 + 3] = Math.max(a.x, b.x, c.x);
      triBounds[t * 6 + 4] = Math.max(a.y, b.y, c.y);
      triBounds[t * 6 + 5] = Math.max(a.z, b.z, c.z);
    }
    this.bvh = new TriangleBVH(triBounds, triCount);
    this.edgeTypes = this.buildEdgeTypes();
  }

  private buildEdgeTypes(): Uint8Array {
    const types = new Uint8Array(this.triangleCount * 3);
    const idx = this.indices;
    const nv = this.vertices.length / 3;
    // Map undirected edge -> list of (triangle, edge slot).
    const edges = new Map<number, number[]>();
    for (let t = 0; t < this.triangleCount; t++) {
      for (let k = 0; k < 3; k++) {
        const u = idx[t * 3 + k], v = idx[t * 3 + ((k + 1) % 3)];
        const key = Math.min(u, v) * nv + Math.max(u, v);
        let list = edges.get(key);
        if (!list) edges.set(key, (list = []));
        list.push(t * 3 + k);
      }
    }
    const n = new Vec3(), p = new Vec3(), q = new Vec3(), w = new Vec3();
    for (const list of edges.values()) {
      if (list.length !== 2) continue; // border or non-manifold edge: keep Boundary
      for (let s = 0; s < 2; s++) {
        const slot = list[s];
        const other = list[1 - s];
        const t = (slot / 3) | 0, k = slot % 3;
        const ot = (other / 3) | 0, ok = other % 3;
        n.fromArray(this.normals, t * 3);
        this.vertex(idx[t * 3 + k], p);
        this.vertex(idx[t * 3 + ((k + 1) % 3)], q);
        this.vertex(idx[ot * 3 + ((ok + 2) % 3)], w);
        types[slot] = classifyEdge(n, p, w, p.distanceTo(q));
      }
    }
    return types;
  }

  vertex(i: number, out: Vec3): Vec3 {
    return out.fromArray(this.vertices, i * 3);
  }

  getTriangle(index: number, out: TriangleShape): void {
    const i = index * 3;
    const v = this.vertices;
    const ia = this.indices[i] * 3, ib = this.indices[i + 1] * 3, ic = this.indices[i + 2] * 3;
    out.a.set(v[ia], v[ia + 1], v[ia + 2]);
    out.b.set(v[ib], v[ib + 1], v[ib + 2]);
    out.c.set(v[ic], v[ic + 1], v[ic + 2]);
    out.normal.fromArray(this.normals, i);
    out.edgeTypes[0] = this.edgeTypes[i];
    out.edgeTypes[1] = this.edgeTypes[i + 1];
    out.edgeTypes[2] = this.edgeTypes[i + 2];
  }

  queryTriangles(bounds: AABB, fn: (index: number) => void): void {
    this.bvh.query(bounds, fn);
  }

  computeLocalBounds(out: AABB): AABB {
    return out.copy(this._bounds);
  }

  volume(): number {
    return 0;
  }

  computeMassProperties(_density: number, out = new MassProperties()): MassProperties {
    out.mass = 0;
    out.center.setZero();
    out.inertia.setZero();
    return out;
  }

  raycastLocal(origin: Vec3, dir: Vec3, maxT: number, hit: LocalRayHit): boolean {
    let found = false;
    const a = new Vec3(), b = new Vec3(), c = new Vec3();
    this.bvh.raycast(origin, dir, maxT, (tri, tMax) => {
      this.vertex(this.indices[tri * 3], a);
      this.vertex(this.indices[tri * 3 + 1], b);
      this.vertex(this.indices[tri * 3 + 2], c);
      const t = rayTriangle(origin, dir, a, b, c);
      if (t >= 0 && t <= tMax) {
        found = true;
        hit.t = t;
        hit.subShape = tri;
        hit.normal.fromArray(this.normals, tri * 3);
        if (hit.normal.dot(dir) > 0) hit.normal.negate();
        return t;
      }
      return tMax;
    });
    return found;
  }

  boundingRadius(): number {
    return this._radius;
  }

  override get isStaticOnly(): boolean {
    return true;
  }

  /** EdgeType of edge k of triangle t. */
  edgeType(t: number, k: number): EdgeType {
    return this.edgeTypes[t * 3 + k] as EdgeType;
  }
}
