import { Vec3 } from './vec3.js';
import type { Mat3 } from './mat3.js';

/**
 * A mutable quaternion (x, y, z, w). Unit quaternions represent rotations.
 * Mutating methods return `this` and do not allocate.
 */
export class Quat {
  x: number;
  y: number;
  z: number;
  w: number;

  constructor(x = 0, y = 0, z = 0, w = 1) {
    this.x = x;
    this.y = y;
    this.z = z;
    this.w = w;
  }

  set(x: number, y: number, z: number, w: number): this {
    this.x = x;
    this.y = y;
    this.z = z;
    this.w = w;
    return this;
  }

  identity(): this {
    return this.set(0, 0, 0, 1);
  }

  copy(q: Quat): this {
    this.x = q.x;
    this.y = q.y;
    this.z = q.z;
    this.w = q.w;
    return this;
  }

  clone(): Quat {
    return new Quat(this.x, this.y, this.z, this.w);
  }

  /** Rotation of `angle` radians about the unit vector `axis`. */
  setFromAxisAngle(axis: Vec3, angle: number): this {
    const h = angle * 0.5;
    const s = Math.sin(h);
    return this.set(axis.x * s, axis.y * s, axis.z * s, Math.cos(h));
  }

  /** Euler angles in radians, applied in X, then Y, then Z order (intrinsic XYZ). */
  setFromEuler(x: number, y: number, z: number): this {
    const c1 = Math.cos(x / 2), c2 = Math.cos(y / 2), c3 = Math.cos(z / 2);
    const s1 = Math.sin(x / 2), s2 = Math.sin(y / 2), s3 = Math.sin(z / 2);
    return this.set(
      s1 * c2 * c3 + c1 * s2 * s3,
      c1 * s2 * c3 - s1 * c2 * s3,
      c1 * c2 * s3 + s1 * s2 * c3,
      c1 * c2 * c3 - s1 * s2 * s3,
    );
  }

  /** Shortest rotation that takes unit vector a to unit vector b. */
  setFromUnitVectors(a: Vec3, b: Vec3): this {
    const d = a.dot(b);
    if (d < -1 + 1e-12) {
      // Opposite vectors: rotate 180 degrees about any perpendicular axis.
      let x = 0, y = -a.z, z = a.y;
      if (Math.abs(a.x) > Math.abs(a.z)) {
        x = -a.y;
        y = a.x;
        z = 0;
      }
      return this.set(x, y, z, 0).normalize();
    }
    const cx = a.y * b.z - a.z * b.y;
    const cy = a.z * b.x - a.x * b.z;
    const cz = a.x * b.y - a.y * b.x;
    return this.set(cx, cy, cz, 1 + d).normalize();
  }

  /** From a pure rotation matrix. */
  setFromMat3(m: Mat3): this {
    const e = m.e;
    const m00 = e[0], m01 = e[1], m02 = e[2];
    const m10 = e[3], m11 = e[4], m12 = e[5];
    const m20 = e[6], m21 = e[7], m22 = e[8];
    const trace = m00 + m11 + m22;
    if (trace > 0) {
      const s = 0.5 / Math.sqrt(trace + 1);
      return this.set((m21 - m12) * s, (m02 - m20) * s, (m10 - m01) * s, 0.25 / s);
    }
    if (m00 > m11 && m00 > m22) {
      const s = 2 * Math.sqrt(1 + m00 - m11 - m22);
      return this.set(0.25 * s, (m01 + m10) / s, (m02 + m20) / s, (m21 - m12) / s);
    }
    if (m11 > m22) {
      const s = 2 * Math.sqrt(1 + m11 - m00 - m22);
      return this.set((m01 + m10) / s, 0.25 * s, (m12 + m21) / s, (m02 - m20) / s);
    }
    const s = 2 * Math.sqrt(1 + m22 - m00 - m11);
    return this.set((m02 + m20) / s, (m12 + m21) / s, 0.25 * s, (m10 - m01) / s);
  }

  /** this = a * b (apply b first, then a). Safe with aliasing. */
  multiplyQuats(a: Quat, b: Quat): this {
    const ax = a.x, ay = a.y, az = a.z, aw = a.w;
    const bx = b.x, by = b.y, bz = b.z, bw = b.w;
    return this.set(
      aw * bx + ax * bw + ay * bz - az * by,
      aw * by - ax * bz + ay * bw + az * bx,
      aw * bz + ax * by - ay * bx + az * bw,
      aw * bw - ax * bx - ay * by - az * bz,
    );
  }

  /** this = this * q */
  multiply(q: Quat): this {
    return this.multiplyQuats(this, q);
  }

  /** this = q * this */
  premultiply(q: Quat): this {
    return this.multiplyQuats(q, this);
  }

  /** this = conj(a) * b, the rotation from a to b expressed in a's frame. */
  conjugateMultiply(a: Quat, b: Quat): this {
    const ax = -a.x, ay = -a.y, az = -a.z, aw = a.w;
    const bx = b.x, by = b.y, bz = b.z, bw = b.w;
    return this.set(
      aw * bx + ax * bw + ay * bz - az * by,
      aw * by - ax * bz + ay * bw + az * bx,
      aw * bz + ax * by - ay * bx + az * bw,
      aw * bw - ax * bx - ay * by - az * bz,
    );
  }

  conjugate(): this {
    this.x = -this.x;
    this.y = -this.y;
    this.z = -this.z;
    return this;
  }

  /** Inverse; for unit quaternions this equals the conjugate. */
  invert(): this {
    const l = this.lengthSq();
    if (l === 0) return this.identity();
    const inv = 1 / l;
    return this.set(-this.x * inv, -this.y * inv, -this.z * inv, this.w * inv);
  }

  dot(q: Quat): number {
    return this.x * q.x + this.y * q.y + this.z * q.z + this.w * q.w;
  }

  lengthSq(): number {
    return this.x * this.x + this.y * this.y + this.z * this.z + this.w * this.w;
  }

  length(): number {
    return Math.sqrt(this.lengthSq());
  }

  normalize(): this {
    const l = this.length();
    if (l === 0) return this.identity();
    const inv = 1 / l;
    this.x *= inv;
    this.y *= inv;
    this.z *= inv;
    this.w *= inv;
    return this;
  }

  /** Rotates v by this quaternion into out. out may alias v. */
  rotate(v: Vec3, out: Vec3): Vec3 {
    const qx = this.x, qy = this.y, qz = this.z, qw = this.w;
    const vx = v.x, vy = v.y, vz = v.z;
    // t = 2 * (q.xyz × v)
    const tx = 2 * (qy * vz - qz * vy);
    const ty = 2 * (qz * vx - qx * vz);
    const tz = 2 * (qx * vy - qy * vx);
    out.x = vx + qw * tx + (qy * tz - qz * ty);
    out.y = vy + qw * ty + (qz * tx - qx * tz);
    out.z = vz + qw * tz + (qx * ty - qy * tx);
    return out;
  }

  /** Rotates v by the inverse of this unit quaternion. */
  rotateInverse(v: Vec3, out: Vec3): Vec3 {
    const qx = -this.x, qy = -this.y, qz = -this.z, qw = this.w;
    const vx = v.x, vy = v.y, vz = v.z;
    const tx = 2 * (qy * vz - qz * vy);
    const ty = 2 * (qz * vx - qx * vz);
    const tz = 2 * (qx * vy - qy * vx);
    out.x = vx + qw * tx + (qy * tz - qz * ty);
    out.y = vy + qw * ty + (qz * tx - qx * tz);
    out.z = vz + qw * tz + (qx * ty - qy * tx);
    return out;
  }

  /**
   * Advances the orientation by angular velocity w over dt:
   * q += 0.5 * dt * (w, 0) * q, then normalize.
   */
  integrate(w: Vec3, dt: number): this {
    const hx = w.x * dt * 0.5, hy = w.y * dt * 0.5, hz = w.z * dt * 0.5;
    const qx = this.x, qy = this.y, qz = this.z, qw = this.w;
    this.x = qx + (hx * qw + hy * qz - hz * qy);
    this.y = qy + (hy * qw + hz * qx - hx * qz);
    this.z = qz + (hz * qw + hx * qy - hy * qx);
    this.w = qw + (-hx * qx - hy * qy - hz * qz);
    return this.normalize();
  }

  slerpQuats(a: Quat, b: Quat, t: number): this {
    let bx = b.x, by = b.y, bz = b.z, bw = b.w;
    let cos = a.x * bx + a.y * by + a.z * bz + a.w * bw;
    if (cos < 0) {
      cos = -cos;
      bx = -bx; by = -by; bz = -bz; bw = -bw;
    }
    let k0: number, k1: number;
    if (cos > 0.9995) {
      k0 = 1 - t;
      k1 = t;
    } else {
      const sin = Math.sqrt(1 - cos * cos);
      const ang = Math.atan2(sin, cos);
      k0 = Math.sin((1 - t) * ang) / sin;
      k1 = Math.sin(t * ang) / sin;
    }
    this.set(a.x * k0 + bx * k1, a.y * k0 + by * k1, a.z * k0 + bz * k1, a.w * k0 + bw * k1);
    return this.normalize();
  }

  /** Angle in radians of the rotation from this to q. */
  angleTo(q: Quat): number {
    const d = Math.min(1, Math.abs(this.dot(q)));
    return 2 * Math.acos(d);
  }

  /** Rotation angle in [0, pi] and writes the unit axis into `axis`. */
  toAxisAngle(axis: Vec3): number {
    let w = this.w, x = this.x, y = this.y, z = this.z;
    if (w < 0) { w = -w; x = -x; y = -y; z = -z; }
    const s = Math.sqrt(x * x + y * y + z * z);
    if (s < 1e-12) {
      axis.set(1, 0, 0);
      return 0;
    }
    axis.set(x / s, y / s, z / s);
    return 2 * Math.atan2(s, w);
  }

  equals(q: Quat, eps = 0): boolean {
    return (
      Math.abs(this.x - q.x) <= eps &&
      Math.abs(this.y - q.y) <= eps &&
      Math.abs(this.z - q.z) <= eps &&
      Math.abs(this.w - q.w) <= eps
    );
  }

  isFinite(): boolean {
    return Number.isFinite(this.x) && Number.isFinite(this.y) && Number.isFinite(this.z) && Number.isFinite(this.w);
  }

  static fromAxisAngle(axis: Vec3, angle: number): Quat {
    return new Quat().setFromAxisAngle(axis, angle);
  }

  static fromEuler(x: number, y: number, z: number): Quat {
    return new Quat().setFromEuler(x, y, z);
  }

  static multiply(a: Quat, b: Quat): Quat {
    return new Quat().multiplyQuats(a, b);
  }
}
