import { Vec3 } from '../math/vec3.js';
import { AABB } from '../math/aabb.js';
import { LocalRayHit, MassProperties, Shape, ShapeType } from './shape.js';
import { EdgeType, TriangleShape, TriangleSource, classifyEdge, computeTriangleNormal, rayTriangle } from './triangle.js';

/**
 * Static height grid in the local XZ plane, centered on the origin.
 * Sample (i, j) sits at x = (i - (numX - 1) / 2) * scaleX, z = (j - (numZ - 1) / 2) * scaleZ
 * and has height heights[j * numX + i].
 *
 * Each cell is split into two triangles. Triangle index = (j * (numX - 1) + i) * 2 + k.
 */
export class HeightfieldShape extends Shape implements TriangleSource {
  readonly type = ShapeType.Heightfield;
  readonly numX: number;
  readonly numZ: number;
  readonly scaleX: number;
  readonly scaleZ: number;
  readonly heights: Float64Array;
  private readonly minH: number;
  private readonly maxH: number;
  private readonly x0: number;
  private readonly z0: number;

  constructor(heights: ArrayLike<number>, numX: number, numZ: number, scaleX: number, scaleZ: number) {
    super();
    if (numX < 2 || numZ < 2) throw new Error('heightfield needs at least 2x2 samples');
    if (heights.length !== numX * numZ) throw new Error('heights length must be numX * numZ');
    this.numX = numX;
    this.numZ = numZ;
    this.scaleX = scaleX;
    this.scaleZ = scaleZ;
    this.heights = Float64Array.from(heights);
    let mn = Infinity, mx = -Infinity;
    for (const h of this.heights) {
      mn = Math.min(mn, h);
      mx = Math.max(mx, h);
    }
    this.minH = mn;
    this.maxH = mx;
    this.x0 = (-(numX - 1) / 2) * scaleX;
    this.z0 = (-(numZ - 1) / 2) * scaleZ;
  }

  height(i: number, j: number): number {
    return this.heights[j * this.numX + i];
  }

  /** Local position of sample (i, j). */
  sample(i: number, j: number, out: Vec3): Vec3 {
    return out.set(this.x0 + i * this.scaleX, this.height(i, j), this.z0 + j * this.scaleZ);
  }

  /** Interpolated surface height at local (x, z), or NaN outside the grid. */
  heightAt(x: number, z: number): number {
    const fx = (x - this.x0) / this.scaleX;
    const fz = (z - this.z0) / this.scaleZ;
    if (fx < 0 || fz < 0 || fx > this.numX - 1 || fz > this.numZ - 1) return NaN;
    const i = Math.min(this.numX - 2, Math.floor(fx));
    const j = Math.min(this.numZ - 2, Math.floor(fz));
    const u = fx - i, v = fz - j;
    const h00 = this.height(i, j), h10 = this.height(i + 1, j);
    const h01 = this.height(i, j + 1), h11 = this.height(i + 1, j + 1);
    if (u + v <= 1) return h00 + (h10 - h00) * u + (h01 - h00) * v;
    return h11 + (h01 - h11) * (1 - u) + (h10 - h11) * (1 - v);
  }

  get triangleCount(): number {
    return (this.numX - 1) * (this.numZ - 1) * 2;
  }

  private cornerOf(i: number, j: number, k: number, slot: number, out: Vec3): Vec3 {
    // k = 0: (00, 01, 10); k = 1: (10, 01, 11)
    if (k === 0) {
      if (slot === 0) return this.sample(i, j, out);
      if (slot === 1) return this.sample(i, j + 1, out);
      return this.sample(i + 1, j, out);
    }
    if (slot === 0) return this.sample(i + 1, j, out);
    if (slot === 1) return this.sample(i, j + 1, out);
    return this.sample(i + 1, j + 1, out);
  }

  getTriangle(index: number, out: TriangleShape): void {
    const k = index & 1;
    const cell = index >> 1;
    const cells = this.numX - 1;
    const i = cell % cells;
    const j = (cell / cells) | 0;
    this.cornerOf(i, j, k, 0, out.a);
    this.cornerOf(i, j, k, 1, out.b);
    this.cornerOf(i, j, k, 2, out.c);
    computeTriangleNormal(out.a, out.b, out.c, out.normal);
    // Opposite vertices of the neighbors across each edge (see class docs for layout).
    if (k === 0) {
      this.classify(out, 0, i - 1, j + 1); // edge 00-01, neighbor tri 1 of cell (i-1, j)
      this.classify(out, 1, i + 1, j + 1); // diagonal, neighbor tri 1 of the same cell
      this.classify(out, 2, i + 1, j - 1); // edge 10-00, neighbor tri 1 of cell (i, j-1)
    } else {
      this.classify(out, 0, i, j); // diagonal, neighbor tri 0 of the same cell
      this.classify(out, 1, i, j + 2); // edge 01-11, neighbor tri 0 of cell (i, j+1)
      this.classify(out, 2, i + 2, j); // edge 11-10, neighbor tri 0 of cell (i+1, j)
    }
  }

  private classify(out: TriangleShape, slot: number, wi: number, wj: number): void {
    if (wi < 0 || wj < 0 || wi >= this.numX || wj >= this.numZ) {
      out.edgeTypes[slot] = EdgeType.Boundary;
      return;
    }
    this.sample(wi, wj, _w);
    const p = out.vertex(slot);
    const q = out.vertex((slot + 1) % 3);
    out.edgeTypes[slot] = classifyEdge(out.normal, p, _w, p.distanceTo(q));
  }

  /** Cell index range overlapping a local box, clamped to the grid. Returns false if empty. */
  private cellRange(box: AABB, out: number[]): boolean {
    if (box.max.y < this.minH || box.min.y > this.maxH) return false;
    const i0 = Math.max(0, Math.floor((box.min.x - this.x0) / this.scaleX));
    const i1 = Math.min(this.numX - 2, Math.floor((box.max.x - this.x0) / this.scaleX));
    const j0 = Math.max(0, Math.floor((box.min.z - this.z0) / this.scaleZ));
    const j1 = Math.min(this.numZ - 2, Math.floor((box.max.z - this.z0) / this.scaleZ));
    if (i0 > i1 || j0 > j1) return false;
    out[0] = i0; out[1] = i1; out[2] = j0; out[3] = j1;
    return true;
  }

  queryTriangles(box: AABB, fn: (index: number) => void): void {
    const r = _range;
    if (!this.cellRange(box, r)) return;
    const cells = this.numX - 1;
    for (let j = r[2]; j <= r[3]; j++) {
      for (let i = r[0]; i <= r[1]; i++) {
        const h00 = this.height(i, j), h10 = this.height(i + 1, j);
        const h01 = this.height(i, j + 1), h11 = this.height(i + 1, j + 1);
        const lo = Math.min(h00, h10, h01, h11), hi = Math.max(h00, h10, h01, h11);
        if (box.max.y < lo || box.min.y > hi) continue;
        const cell = j * cells + i;
        fn(cell * 2);
        fn(cell * 2 + 1);
      }
    }
  }

  computeLocalBounds(out: AABB): AABB {
    return out.setValues(this.x0, this.minH, this.z0, -this.x0, this.maxH, -this.z0);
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
    // Clip the ray to the bounds, then walk the cells it crosses in XZ (2D DDA).
    const bounds = this.computeLocalBounds(_box);
    const inv = _inv.set(1 / dir.x, 1 / dir.y, 1 / dir.z);
    const tEnter = bounds.rayIntersect(origin, inv, maxT);
    if (tEnter < 0) return false;
    const cells = this.numX - 1;
    const px = origin.x + dir.x * tEnter, pz = origin.z + dir.z * tEnter;
    let i = Math.min(this.numX - 2, Math.max(0, Math.floor((px - this.x0) / this.scaleX)));
    let j = Math.min(this.numZ - 2, Math.max(0, Math.floor((pz - this.z0) / this.scaleZ)));
    const stepI = dir.x > 0 ? 1 : dir.x < 0 ? -1 : 0;
    const stepJ = dir.z > 0 ? 1 : dir.z < 0 ? -1 : 0;
    const nextBoundary = (cellIdx: number, step: number, o: number, d: number, start: number, scale: number): number => {
      if (step === 0) return Infinity;
      const edge = start + (cellIdx + (step > 0 ? 1 : 0)) * scale;
      return (edge - o) / d;
    };
    let tNextI = nextBoundary(i, stepI, origin.x, dir.x, this.x0, this.scaleX);
    let tNextJ = nextBoundary(j, stepJ, origin.z, dir.z, this.z0, this.scaleZ);
    const dtI = stepI !== 0 ? this.scaleX / Math.abs(dir.x) : Infinity;
    const dtJ = stepJ !== 0 ? this.scaleZ / Math.abs(dir.z) : Infinity;
    const tri = _tri;
    let bestT = Infinity;
    for (let guard = 0; guard < this.numX + this.numZ + 4; guard++) {
      for (let k = 0; k < 2; k++) {
        this.cornerOf(i, j, k, 0, tri.a);
        this.cornerOf(i, j, k, 1, tri.b);
        this.cornerOf(i, j, k, 2, tri.c);
        const t = rayTriangle(origin, dir, tri.a, tri.b, tri.c);
        if (t >= 0 && t <= maxT && t < bestT) {
          bestT = t;
          hit.t = t;
          hit.subShape = (j * cells + i) * 2 + k;
          computeTriangleNormal(tri.a, tri.b, tri.c, hit.normal);
          if (hit.normal.dot(dir) > 0) hit.normal.negate();
        }
      }
      if (bestT < Infinity) return true;
      if (tNextI < tNextJ) {
        if (tNextI > maxT) break;
        i += stepI;
        tNextI += dtI;
      } else {
        if (tNextJ > maxT) break;
        j += stepJ;
        tNextJ += dtJ;
      }
      if (i < 0 || j < 0 || i > this.numX - 2 || j > this.numZ - 2) break;
    }
    return false;
  }

  boundingRadius(): number {
    const hx = -this.x0, hz = -this.z0;
    const hy = Math.max(Math.abs(this.minH), Math.abs(this.maxH));
    return Math.sqrt(hx * hx + hy * hy + hz * hz);
  }

  override get isStaticOnly(): boolean {
    return true;
  }
}

const _w = new Vec3();
const _range: number[] = [0, 0, 0, 0];
const _box = new AABB();
const _inv = new Vec3();
const _tri = new TriangleShape();
