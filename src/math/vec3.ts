/**
 * A mutable 3D vector.
 *
 * Instance methods change `this` and return it, so they never allocate.
 * Use them in hot paths. The static helpers (`Vec3.add`, `Vec3.cross`, ...)
 * return a new vector and are meant for setup code and tests.
 */
export class Vec3 {
  x: number;
  y: number;
  z: number;

  constructor(x = 0, y = 0, z = 0) {
    this.x = x;
    this.y = y;
    this.z = z;
  }

  set(x: number, y: number, z: number): this {
    this.x = x;
    this.y = y;
    this.z = z;
    return this;
  }

  setZero(): this {
    this.x = 0;
    this.y = 0;
    this.z = 0;
    return this;
  }

  copy(v: Vec3): this {
    this.x = v.x;
    this.y = v.y;
    this.z = v.z;
    return this;
  }

  clone(): Vec3 {
    return new Vec3(this.x, this.y, this.z);
  }

  add(v: Vec3): this {
    this.x += v.x;
    this.y += v.y;
    this.z += v.z;
    return this;
  }

  sub(v: Vec3): this {
    this.x -= v.x;
    this.y -= v.y;
    this.z -= v.z;
    return this;
  }

  scale(s: number): this {
    this.x *= s;
    this.y *= s;
    this.z *= s;
    return this;
  }

  /** this += v * s */
  addScaled(v: Vec3, s: number): this {
    this.x += v.x * s;
    this.y += v.y * s;
    this.z += v.z * s;
    return this;
  }

  addVectors(a: Vec3, b: Vec3): this {
    this.x = a.x + b.x;
    this.y = a.y + b.y;
    this.z = a.z + b.z;
    return this;
  }

  subVectors(a: Vec3, b: Vec3): this {
    this.x = a.x - b.x;
    this.y = a.y - b.y;
    this.z = a.z - b.z;
    return this;
  }

  /** this = a + b * s */
  addScaledVectors(a: Vec3, b: Vec3, s: number): this {
    this.x = a.x + b.x * s;
    this.y = a.y + b.y * s;
    this.z = a.z + b.z * s;
    return this;
  }

  scaleVector(v: Vec3, s: number): this {
    this.x = v.x * s;
    this.y = v.y * s;
    this.z = v.z * s;
    return this;
  }

  multiply(v: Vec3): this {
    this.x *= v.x;
    this.y *= v.y;
    this.z *= v.z;
    return this;
  }

  dot(v: Vec3): number {
    return this.x * v.x + this.y * v.y + this.z * v.z;
  }

  /** this = this × v */
  cross(v: Vec3): this {
    const x = this.y * v.z - this.z * v.y;
    const y = this.z * v.x - this.x * v.z;
    const z = this.x * v.y - this.y * v.x;
    this.x = x;
    this.y = y;
    this.z = z;
    return this;
  }

  /** this = a × b. Safe when `this` aliases a or b. */
  crossVectors(a: Vec3, b: Vec3): this {
    const x = a.y * b.z - a.z * b.y;
    const y = a.z * b.x - a.x * b.z;
    const z = a.x * b.y - a.y * b.x;
    this.x = x;
    this.y = y;
    this.z = z;
    return this;
  }

  lengthSq(): number {
    return this.x * this.x + this.y * this.y + this.z * this.z;
  }

  length(): number {
    return Math.sqrt(this.x * this.x + this.y * this.y + this.z * this.z);
  }

  distanceTo(v: Vec3): number {
    return Math.sqrt(this.distanceSqTo(v));
  }

  distanceSqTo(v: Vec3): number {
    const dx = this.x - v.x;
    const dy = this.y - v.y;
    const dz = this.z - v.z;
    return dx * dx + dy * dy + dz * dz;
  }

  /** Normalizes in place. A zero vector stays zero. Returns this. */
  normalize(): this {
    const l = this.length();
    if (l > 0) {
      const inv = 1 / l;
      this.x *= inv;
      this.y *= inv;
      this.z *= inv;
    }
    return this;
  }

  negate(): this {
    this.x = -this.x;
    this.y = -this.y;
    this.z = -this.z;
    return this;
  }

  min(v: Vec3): this {
    if (v.x < this.x) this.x = v.x;
    if (v.y < this.y) this.y = v.y;
    if (v.z < this.z) this.z = v.z;
    return this;
  }

  max(v: Vec3): this {
    if (v.x > this.x) this.x = v.x;
    if (v.y > this.y) this.y = v.y;
    if (v.z > this.z) this.z = v.z;
    return this;
  }

  abs(): this {
    this.x = Math.abs(this.x);
    this.y = Math.abs(this.y);
    this.z = Math.abs(this.z);
    return this;
  }

  lerpVectors(a: Vec3, b: Vec3, t: number): this {
    this.x = a.x + (b.x - a.x) * t;
    this.y = a.y + (b.y - a.y) * t;
    this.z = a.z + (b.z - a.z) * t;
    return this;
  }

  equals(v: Vec3, eps = 0): boolean {
    return (
      Math.abs(this.x - v.x) <= eps && Math.abs(this.y - v.y) <= eps && Math.abs(this.z - v.z) <= eps
    );
  }

  isFinite(): boolean {
    return Number.isFinite(this.x) && Number.isFinite(this.y) && Number.isFinite(this.z);
  }

  /** Component by index 0, 1, 2. */
  get(i: number): number {
    return i === 0 ? this.x : i === 1 ? this.y : this.z;
  }

  setComponent(i: number, v: number): this {
    if (i === 0) this.x = v;
    else if (i === 1) this.y = v;
    else this.z = v;
    return this;
  }

  maxComponent(): number {
    return Math.max(this.x, this.y, this.z);
  }

  /** Index of the component with the largest absolute value. */
  maxAxis(): number {
    const ax = Math.abs(this.x);
    const ay = Math.abs(this.y);
    const az = Math.abs(this.z);
    if (ax >= ay && ax >= az) return 0;
    return ay >= az ? 1 : 2;
  }

  toArray(out: number[] = [], offset = 0): number[] {
    out[offset] = this.x;
    out[offset + 1] = this.y;
    out[offset + 2] = this.z;
    return out;
  }

  fromArray(a: ArrayLike<number>, offset = 0): this {
    this.x = a[offset];
    this.y = a[offset + 1];
    this.z = a[offset + 2];
    return this;
  }

  toString(): string {
    return `(${this.x}, ${this.y}, ${this.z})`;
  }

  // ---- allocating helpers ----

  static add(a: Vec3, b: Vec3): Vec3 {
    return new Vec3(a.x + b.x, a.y + b.y, a.z + b.z);
  }

  static sub(a: Vec3, b: Vec3): Vec3 {
    return new Vec3(a.x - b.x, a.y - b.y, a.z - b.z);
  }

  static scale(a: Vec3, s: number): Vec3 {
    return new Vec3(a.x * s, a.y * s, a.z * s);
  }

  static dot(a: Vec3, b: Vec3): number {
    return a.x * b.x + a.y * b.y + a.z * b.z;
  }

  static cross(a: Vec3, b: Vec3): Vec3 {
    return new Vec3().crossVectors(a, b);
  }

  static normalize(a: Vec3): Vec3 {
    return a.clone().normalize();
  }

  static lerp(a: Vec3, b: Vec3, t: number): Vec3 {
    return new Vec3().lerpVectors(a, b, t);
  }

  static distance(a: Vec3, b: Vec3): number {
    return a.distanceTo(b);
  }

  /**
   * Builds two unit vectors that form an orthonormal basis with unit vector n.
   * The result depends only on n, so it is stable from frame to frame.
   */
  static computeBasis(n: Vec3, t1: Vec3, t2: Vec3): void {
    // Branch-free basis from Duff et al., "Building an Orthonormal Basis, Revisited".
    const sign = n.z >= 0 ? 1 : -1;
    const a = -1 / (sign + n.z);
    const b = n.x * n.y * a;
    t1.set(1 + sign * n.x * n.x * a, sign * b, -sign * n.x);
    t2.set(b, sign + n.y * n.y * a, -n.y);
  }

  // Shared constants. They are not frozen (frozen objects get a different
  // hidden class and slow down every Vec3 call site); do not modify them.
  static readonly ZERO: Readonly<Vec3> = new Vec3(0, 0, 0);
  static readonly UNIT_X: Readonly<Vec3> = new Vec3(1, 0, 0);
  static readonly UNIT_Y: Readonly<Vec3> = new Vec3(0, 1, 0);
  static readonly UNIT_Z: Readonly<Vec3> = new Vec3(0, 0, 1);
}

/** Shorthand constructor. */
export function vec3(x = 0, y = 0, z = 0): Vec3 {
  return new Vec3(x, y, z);
}
