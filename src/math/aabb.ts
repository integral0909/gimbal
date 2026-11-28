import { Vec3 } from './vec3.js';
import type { Transform } from './transform.js';

/** Axis-aligned bounding box. */
export class AABB {
  readonly min: Vec3;
  readonly max: Vec3;

  constructor(min?: Vec3, max?: Vec3) {
    this.min = min ? min.clone() : new Vec3(Infinity, Infinity, Infinity);
    this.max = max ? max.clone() : new Vec3(-Infinity, -Infinity, -Infinity);
  }

  static fromCenterExtents(center: Vec3, halfExtents: Vec3): AABB {
    return new AABB().setFromCenterExtents(center, halfExtents);
  }

  set(min: Vec3, max: Vec3): this {
    this.min.copy(min);
    this.max.copy(max);
    return this;
  }

  setValues(minX: number, minY: number, minZ: number, maxX: number, maxY: number, maxZ: number): this {
    this.min.set(minX, minY, minZ);
    this.max.set(maxX, maxY, maxZ);
    return this;
  }

  setFromCenterExtents(c: Vec3, h: Vec3): this {
    this.min.set(c.x - h.x, c.y - h.y, c.z - h.z);
    this.max.set(c.x + h.x, c.y + h.y, c.z + h.z);
    return this;
  }

  /** Resets to an empty box that any point will expand. */
  makeEmpty(): this {
    this.min.set(Infinity, Infinity, Infinity);
    this.max.set(-Infinity, -Infinity, -Infinity);
    return this;
  }

  isEmpty(): boolean {
    return this.max.x < this.min.x || this.max.y < this.min.y || this.max.z < this.min.z;
  }

  copy(b: AABB): this {
    this.min.copy(b.min);
    this.max.copy(b.max);
    return this;
  }

  clone(): AABB {
    return new AABB(this.min, this.max);
  }

  expandByPoint(p: Vec3): this {
    this.min.min(p);
    this.max.max(p);
    return this;
  }

  expandByScalar(m: number): this {
    this.min.x -= m; this.min.y -= m; this.min.z -= m;
    this.max.x += m; this.max.y += m; this.max.z += m;
    return this;
  }

  /** Extends the box along a displacement, so it covers the swept volume. */
  expandByDisplacement(d: Vec3): this {
    if (d.x < 0) this.min.x += d.x; else this.max.x += d.x;
    if (d.y < 0) this.min.y += d.y; else this.max.y += d.y;
    if (d.z < 0) this.min.z += d.z; else this.max.z += d.z;
    return this;
  }

  union(b: AABB): this {
    this.min.min(b.min);
    this.max.max(b.max);
    return this;
  }

  unionOf(a: AABB, b: AABB): this {
    this.min.set(Math.min(a.min.x, b.min.x), Math.min(a.min.y, b.min.y), Math.min(a.min.z, b.min.z));
    this.max.set(Math.max(a.max.x, b.max.x), Math.max(a.max.y, b.max.y), Math.max(a.max.z, b.max.z));
    return this;
  }

  overlaps(b: AABB): boolean {
    return !(
      this.max.x < b.min.x || this.min.x > b.max.x ||
      this.max.y < b.min.y || this.min.y > b.max.y ||
      this.max.z < b.min.z || this.min.z > b.max.z
    );
  }

  /** True when b lies fully inside this box. */
  contains(b: AABB): boolean {
    return (
      this.min.x <= b.min.x && this.min.y <= b.min.y && this.min.z <= b.min.z &&
      this.max.x >= b.max.x && this.max.y >= b.max.y && this.max.z >= b.max.z
    );
  }

  containsPoint(p: Vec3): boolean {
    return (
      p.x >= this.min.x && p.x <= this.max.x &&
      p.y >= this.min.y && p.y <= this.max.y &&
      p.z >= this.min.z && p.z <= this.max.z
    );
  }

  getCenter(out: Vec3): Vec3 {
    return out.set((this.min.x + this.max.x) * 0.5, (this.min.y + this.max.y) * 0.5, (this.min.z + this.max.z) * 0.5);
  }

  getHalfExtents(out: Vec3): Vec3 {
    return out.set((this.max.x - this.min.x) * 0.5, (this.max.y - this.min.y) * 0.5, (this.max.z - this.min.z) * 0.5);
  }

  surfaceArea(): number {
    const dx = this.max.x - this.min.x;
    const dy = this.max.y - this.min.y;
    const dz = this.max.z - this.min.z;
    return 2 * (dx * dy + dy * dz + dz * dx);
  }

  volume(): number {
    return (this.max.x - this.min.x) * (this.max.y - this.min.y) * (this.max.z - this.min.z);
  }

  /**
   * Slab test for the ray origin + t * dir with t in [0, maxT].
   * `invDir` holds 1 / dir per component (Infinity for zero components).
   * Returns the entry t or -1 when the ray misses.
   */
  rayIntersect(origin: Vec3, invDir: Vec3, maxT: number): number {
    let tmin = 0;
    let tmax = maxT;
    // X
    let t1 = (this.min.x - origin.x) * invDir.x;
    let t2 = (this.max.x - origin.x) * invDir.x;
    if (Number.isNaN(t1) || Number.isNaN(t2)) {
      if (origin.x < this.min.x || origin.x > this.max.x) return -1;
    } else {
      if (t1 > t2) { const t = t1; t1 = t2; t2 = t; }
      if (t1 > tmin) tmin = t1;
      if (t2 < tmax) tmax = t2;
      if (tmin > tmax) return -1;
    }
    // Y
    t1 = (this.min.y - origin.y) * invDir.y;
    t2 = (this.max.y - origin.y) * invDir.y;
    if (Number.isNaN(t1) || Number.isNaN(t2)) {
      if (origin.y < this.min.y || origin.y > this.max.y) return -1;
    } else {
      if (t1 > t2) { const t = t1; t1 = t2; t2 = t; }
      if (t1 > tmin) tmin = t1;
      if (t2 < tmax) tmax = t2;
      if (tmin > tmax) return -1;
    }
    // Z
    t1 = (this.min.z - origin.z) * invDir.z;
    t2 = (this.max.z - origin.z) * invDir.z;
    if (Number.isNaN(t1) || Number.isNaN(t2)) {
      if (origin.z < this.min.z || origin.z > this.max.z) return -1;
    } else {
      if (t1 > t2) { const t = t1; t1 = t2; t2 = t; }
      if (t1 > tmin) tmin = t1;
      if (t2 < tmax) tmax = t2;
      if (tmin > tmax) return -1;
    }
    return tmin;
  }

  /** Bounds of this local-space box after applying a rigid transform. */
  transformed(t: Transform, out: AABB): AABB {
    const c = _c.set((this.min.x + this.max.x) * 0.5, (this.min.y + this.max.y) * 0.5, (this.min.z + this.max.z) * 0.5);
    const hx = (this.max.x - this.min.x) * 0.5;
    const hy = (this.max.y - this.min.y) * 0.5;
    const hz = (this.max.z - this.min.z) * 0.5;
    t.applyPoint(c, c);
    const { x, y, z, w } = t.rotation;
    const x2 = x + x, y2 = y + y, z2 = z + z;
    const xx = x * x2, xy = x * y2, xz = x * z2;
    const yy = y * y2, yz = y * z2, zz = z * z2;
    const wx = w * x2, wy = w * y2, wz = w * z2;
    const ex =
      Math.abs(1 - (yy + zz)) * hx + Math.abs(xy - wz) * hy + Math.abs(xz + wy) * hz;
    const ey =
      Math.abs(xy + wz) * hx + Math.abs(1 - (xx + zz)) * hy + Math.abs(yz - wx) * hz;
    const ez =
      Math.abs(xz - wy) * hx + Math.abs(yz + wx) * hy + Math.abs(1 - (xx + yy)) * hz;
    out.min.set(c.x - ex, c.y - ey, c.z - ez);
    out.max.set(c.x + ex, c.y + ey, c.z + ez);
    return out;
  }

  equals(b: AABB, eps = 0): boolean {
    return this.min.equals(b.min, eps) && this.max.equals(b.max, eps);
  }
}

const _c = new Vec3();
