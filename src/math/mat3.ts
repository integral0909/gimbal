import { Vec3 } from './vec3.js';
import type { Quat } from './quat.js';

/**
 * A 3x3 matrix stored in row-major order: e[row * 3 + col].
 * Used for rotation matrices and inertia tensors.
 */
export class Mat3 {
  readonly e: Float64Array;

  constructor() {
    this.e = new Float64Array(9);
    this.e[0] = 1;
    this.e[4] = 1;
    this.e[8] = 1;
  }

  static fromValues(
    m00: number, m01: number, m02: number,
    m10: number, m11: number, m12: number,
    m20: number, m21: number, m22: number,
  ): Mat3 {
    return new Mat3().set(m00, m01, m02, m10, m11, m12, m20, m21, m22);
  }

  static diagonal(x: number, y: number, z: number): Mat3 {
    return new Mat3().setDiagonal(x, y, z);
  }

  set(
    m00: number, m01: number, m02: number,
    m10: number, m11: number, m12: number,
    m20: number, m21: number, m22: number,
  ): this {
    const e = this.e;
    e[0] = m00; e[1] = m01; e[2] = m02;
    e[3] = m10; e[4] = m11; e[5] = m12;
    e[6] = m20; e[7] = m21; e[8] = m22;
    return this;
  }

  identity(): this {
    return this.set(1, 0, 0, 0, 1, 0, 0, 0, 1);
  }

  setZero(): this {
    this.e.fill(0);
    return this;
  }

  setDiagonal(x: number, y: number, z: number): this {
    return this.set(x, 0, 0, 0, y, 0, 0, 0, z);
  }

  copy(m: Mat3): this {
    this.e.set(m.e);
    return this;
  }

  clone(): Mat3 {
    return new Mat3().copy(this);
  }

  get(r: number, c: number): number {
    return this.e[r * 3 + c];
  }

  setElement(r: number, c: number, v: number): this {
    this.e[r * 3 + c] = v;
    return this;
  }

  /** Rotation matrix from a unit quaternion. */
  fromQuat(q: Quat): this {
    const { x, y, z, w } = q;
    const x2 = x + x, y2 = y + y, z2 = z + z;
    const xx = x * x2, xy = x * y2, xz = x * z2;
    const yy = y * y2, yz = y * z2, zz = z * z2;
    const wx = w * x2, wy = w * y2, wz = w * z2;
    return this.set(
      1 - (yy + zz), xy - wz, xz + wy,
      xy + wz, 1 - (xx + zz), yz - wx,
      xz - wy, yz + wx, 1 - (xx + yy),
    );
  }

  /** this = a * b. Safe when this aliases a or b. */
  multiplyMatrices(a: Mat3, b: Mat3): this {
    const ae = a.e, be = b.e;
    const a00 = ae[0], a01 = ae[1], a02 = ae[2];
    const a10 = ae[3], a11 = ae[4], a12 = ae[5];
    const a20 = ae[6], a21 = ae[7], a22 = ae[8];
    const b00 = be[0], b01 = be[1], b02 = be[2];
    const b10 = be[3], b11 = be[4], b12 = be[5];
    const b20 = be[6], b21 = be[7], b22 = be[8];
    return this.set(
      a00 * b00 + a01 * b10 + a02 * b20, a00 * b01 + a01 * b11 + a02 * b21, a00 * b02 + a01 * b12 + a02 * b22,
      a10 * b00 + a11 * b10 + a12 * b20, a10 * b01 + a11 * b11 + a12 * b21, a10 * b02 + a11 * b12 + a12 * b22,
      a20 * b00 + a21 * b10 + a22 * b20, a20 * b01 + a21 * b11 + a22 * b21, a20 * b02 + a21 * b12 + a22 * b22,
    );
  }

  multiply(m: Mat3): this {
    return this.multiplyMatrices(this, m);
  }

  premultiply(m: Mat3): this {
    return this.multiplyMatrices(m, this);
  }

  transpose(): this {
    const e = this.e;
    let t = e[1]; e[1] = e[3]; e[3] = t;
    t = e[2]; e[2] = e[6]; e[6] = t;
    t = e[5]; e[5] = e[7]; e[7] = t;
    return this;
  }

  determinant(): number {
    const e = this.e;
    return (
      e[0] * (e[4] * e[8] - e[5] * e[7]) -
      e[1] * (e[3] * e[8] - e[5] * e[6]) +
      e[2] * (e[3] * e[7] - e[4] * e[6])
    );
  }

  /** Inverts in place. A singular matrix becomes all zeros. */
  invert(): this {
    const e = this.e;
    const a00 = e[0], a01 = e[1], a02 = e[2];
    const a10 = e[3], a11 = e[4], a12 = e[5];
    const a20 = e[6], a21 = e[7], a22 = e[8];
    const c00 = a11 * a22 - a12 * a21;
    const c01 = a12 * a20 - a10 * a22;
    const c02 = a10 * a21 - a11 * a20;
    const det = a00 * c00 + a01 * c01 + a02 * c02;
    if (det === 0 || !Number.isFinite(det)) return this.setZero();
    const inv = 1 / det;
    return this.set(
      c00 * inv, (a02 * a21 - a01 * a22) * inv, (a01 * a12 - a02 * a11) * inv,
      c01 * inv, (a00 * a22 - a02 * a20) * inv, (a02 * a10 - a00 * a12) * inv,
      c02 * inv, (a01 * a20 - a00 * a21) * inv, (a00 * a11 - a01 * a10) * inv,
    );
  }

  scale(s: number): this {
    const e = this.e;
    for (let i = 0; i < 9; i++) e[i] *= s;
    return this;
  }

  add(m: Mat3): this {
    const e = this.e, f = m.e;
    for (let i = 0; i < 9; i++) e[i] += f[i];
    return this;
  }

  sub(m: Mat3): this {
    const e = this.e, f = m.e;
    for (let i = 0; i < 9; i++) e[i] -= f[i];
    return this;
  }

  /** Writes M * v into out. out may alias v. */
  mulVec(v: Vec3, out: Vec3): Vec3 {
    const e = this.e;
    const x = v.x, y = v.y, z = v.z;
    out.x = e[0] * x + e[1] * y + e[2] * z;
    out.y = e[3] * x + e[4] * y + e[5] * z;
    out.z = e[6] * x + e[7] * y + e[8] * z;
    return out;
  }

  /** Writes M^T * v into out. out may alias v. */
  mulTransposeVec(v: Vec3, out: Vec3): Vec3 {
    const e = this.e;
    const x = v.x, y = v.y, z = v.z;
    out.x = e[0] * x + e[3] * y + e[6] * z;
    out.y = e[1] * x + e[4] * y + e[7] * z;
    out.z = e[2] * x + e[5] * y + e[8] * z;
    return out;
  }

  /** this = R * M * R^T, used to rotate an inertia tensor into world space. */
  rotateTensor(r: Mat3, m: Mat3): this {
    const re = r.e, me = m.e;
    // t = R * M
    const t0 = re[0] * me[0] + re[1] * me[3] + re[2] * me[6];
    const t1 = re[0] * me[1] + re[1] * me[4] + re[2] * me[7];
    const t2 = re[0] * me[2] + re[1] * me[5] + re[2] * me[8];
    const t3 = re[3] * me[0] + re[4] * me[3] + re[5] * me[6];
    const t4 = re[3] * me[1] + re[4] * me[4] + re[5] * me[7];
    const t5 = re[3] * me[2] + re[4] * me[5] + re[5] * me[8];
    const t6 = re[6] * me[0] + re[7] * me[3] + re[8] * me[6];
    const t7 = re[6] * me[1] + re[7] * me[4] + re[8] * me[7];
    const t8 = re[6] * me[2] + re[7] * me[5] + re[8] * me[8];
    // this = t * R^T
    return this.set(
      t0 * re[0] + t1 * re[1] + t2 * re[2], t0 * re[3] + t1 * re[4] + t2 * re[5], t0 * re[6] + t1 * re[7] + t2 * re[8],
      t3 * re[0] + t4 * re[1] + t5 * re[2], t3 * re[3] + t4 * re[4] + t5 * re[5], t3 * re[6] + t4 * re[7] + t5 * re[8],
      t6 * re[0] + t7 * re[1] + t8 * re[2], t6 * re[3] + t7 * re[4] + t8 * re[5], t6 * re[6] + t7 * re[7] + t8 * re[8],
    );
  }

  /** Skew-symmetric matrix of v, so that skew(v) * u = v × u. */
  setSkew(v: Vec3): this {
    return this.set(0, -v.z, v.y, v.z, 0, -v.x, -v.y, v.x, 0);
  }

  /** Column c as a vector. */
  getColumn(c: number, out: Vec3): Vec3 {
    const e = this.e;
    return out.set(e[c], e[3 + c], e[6 + c]);
  }

  getRow(r: number, out: Vec3): Vec3 {
    const e = this.e;
    return out.set(e[r * 3], e[r * 3 + 1], e[r * 3 + 2]);
  }

  /** Adds the parallel axis term m * (|d|^2 I - d d^T). */
  addParallelAxis(mass: number, d: Vec3): this {
    const e = this.e;
    const dd = d.lengthSq();
    e[0] += mass * (dd - d.x * d.x);
    e[1] -= mass * d.x * d.y;
    e[2] -= mass * d.x * d.z;
    e[3] -= mass * d.y * d.x;
    e[4] += mass * (dd - d.y * d.y);
    e[5] -= mass * d.y * d.z;
    e[6] -= mass * d.z * d.x;
    e[7] -= mass * d.z * d.y;
    e[8] += mass * (dd - d.z * d.z);
    return this;
  }

  equals(m: Mat3, eps = 0): boolean {
    for (let i = 0; i < 9; i++) if (Math.abs(this.e[i] - m.e[i]) > eps) return false;
    return true;
  }

  isFinite(): boolean {
    for (let i = 0; i < 9; i++) if (!Number.isFinite(this.e[i])) return false;
    return true;
  }

  /**
   * Eigen decomposition of a symmetric matrix by cyclic Jacobi rotations.
   * Writes eigenvalues into `values` and eigenvectors as the columns of `vectors`.
   */
  eigenSymmetric(values: Vec3, vectors: Mat3): void {
    const a = [
      [this.e[0], this.e[1], this.e[2]],
      [this.e[3], this.e[4], this.e[5]],
      [this.e[6], this.e[7], this.e[8]],
    ];
    const v = [
      [1, 0, 0],
      [0, 1, 0],
      [0, 0, 1],
    ];
    for (let sweep = 0; sweep < 50; sweep++) {
      const off = a[0][1] * a[0][1] + a[0][2] * a[0][2] + a[1][2] * a[1][2];
      if (off < 1e-30) break;
      for (let p = 0; p < 2; p++) {
        for (let q = p + 1; q < 3; q++) {
          if (Math.abs(a[p][q]) < 1e-300) continue;
          const theta = (a[q][q] - a[p][p]) / (2 * a[p][q]);
          const t = Math.sign(theta || 1) / (Math.abs(theta) + Math.sqrt(theta * theta + 1));
          const c = 1 / Math.sqrt(t * t + 1);
          const s = t * c;
          for (let k = 0; k < 3; k++) {
            const akp = a[k][p], akq = a[k][q];
            a[k][p] = c * akp - s * akq;
            a[k][q] = s * akp + c * akq;
          }
          for (let k = 0; k < 3; k++) {
            const apk = a[p][k], aqk = a[q][k];
            a[p][k] = c * apk - s * aqk;
            a[q][k] = s * apk + c * aqk;
          }
          for (let k = 0; k < 3; k++) {
            const vkp = v[k][p], vkq = v[k][q];
            v[k][p] = c * vkp - s * vkq;
            v[k][q] = s * vkp + c * vkq;
          }
        }
      }
    }
    values.set(a[0][0], a[1][1], a[2][2]);
    vectors.set(v[0][0], v[0][1], v[0][2], v[1][0], v[1][1], v[1][2], v[2][0], v[2][1], v[2][2]);
  }
}
