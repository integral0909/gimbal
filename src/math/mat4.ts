import { Vec3 } from './vec3.js';
import type { Quat } from './quat.js';

/**
 * A 4x4 matrix in column-major order (e[col * 4 + row]), the layout WebGL expects.
 * Mostly used by the renderer and for converting transforms.
 */
export class Mat4 {
  readonly e: Float64Array;

  constructor() {
    this.e = new Float64Array(16);
    this.identity();
  }

  identity(): this {
    const e = this.e;
    e.fill(0);
    e[0] = 1;
    e[5] = 1;
    e[10] = 1;
    e[15] = 1;
    return this;
  }

  copy(m: Mat4): this {
    this.e.set(m.e);
    return this;
  }

  clone(): Mat4 {
    return new Mat4().copy(this);
  }

  /** this = a * b. Safe with aliasing. */
  multiplyMatrices(a: Mat4, b: Mat4): this {
    const ae = a.e, be = b.e;
    const out = this.e;
    const r = new Float64Array(16);
    for (let c = 0; c < 4; c++) {
      for (let rI = 0; rI < 4; rI++) {
        r[c * 4 + rI] =
          ae[rI] * be[c * 4] +
          ae[4 + rI] * be[c * 4 + 1] +
          ae[8 + rI] * be[c * 4 + 2] +
          ae[12 + rI] * be[c * 4 + 3];
      }
    }
    out.set(r);
    return this;
  }

  multiply(m: Mat4): this {
    return this.multiplyMatrices(this, m);
  }

  /** Rigid transform plus optional per-axis scale: T * R * S. */
  compose(position: Vec3, rotation: Quat, scale?: Vec3): this {
    const e = this.e;
    const { x, y, z, w } = rotation;
    const x2 = x + x, y2 = y + y, z2 = z + z;
    const xx = x * x2, xy = x * y2, xz = x * z2;
    const yy = y * y2, yz = y * z2, zz = z * z2;
    const wx = w * x2, wy = w * y2, wz = w * z2;
    const sx = scale ? scale.x : 1, sy = scale ? scale.y : 1, sz = scale ? scale.z : 1;
    e[0] = (1 - (yy + zz)) * sx;
    e[1] = (xy + wz) * sx;
    e[2] = (xz - wy) * sx;
    e[3] = 0;
    e[4] = (xy - wz) * sy;
    e[5] = (1 - (xx + zz)) * sy;
    e[6] = (yz + wx) * sy;
    e[7] = 0;
    e[8] = (xz + wy) * sz;
    e[9] = (yz - wx) * sz;
    e[10] = (1 - (xx + yy)) * sz;
    e[11] = 0;
    e[12] = position.x;
    e[13] = position.y;
    e[14] = position.z;
    e[15] = 1;
    return this;
  }

  perspective(fovY: number, aspect: number, near: number, far: number): this {
    const f = 1 / Math.tan(fovY / 2);
    const e = this.e;
    e.fill(0);
    e[0] = f / aspect;
    e[5] = f;
    e[10] = (far + near) / (near - far);
    e[11] = -1;
    e[14] = (2 * far * near) / (near - far);
    return this;
  }

  orthographic(left: number, right: number, bottom: number, top: number, near: number, far: number): this {
    const e = this.e;
    e.fill(0);
    e[0] = 2 / (right - left);
    e[5] = 2 / (top - bottom);
    e[10] = -2 / (far - near);
    e[12] = -(right + left) / (right - left);
    e[13] = -(top + bottom) / (top - bottom);
    e[14] = -(far + near) / (far - near);
    e[15] = 1;
    return this;
  }

  lookAt(eye: Vec3, target: Vec3, up: Vec3): this {
    const f = new Vec3().subVectors(eye, target).normalize(); // camera +Z
    if (f.lengthSq() === 0) f.set(0, 0, 1);
    const s = new Vec3().crossVectors(up, f);
    if (s.lengthSq() < 1e-12) s.set(1, 0, 0);
    s.normalize();
    const u = new Vec3().crossVectors(f, s);
    const e = this.e;
    e[0] = s.x; e[4] = s.y; e[8] = s.z; e[12] = -s.dot(eye);
    e[1] = u.x; e[5] = u.y; e[9] = u.z; e[13] = -u.dot(eye);
    e[2] = f.x; e[6] = f.y; e[10] = f.z; e[14] = -f.dot(eye);
    e[3] = 0; e[7] = 0; e[11] = 0; e[15] = 1;
    return this;
  }

  invert(): this {
    const m = this.e;
    const inv = new Float64Array(16);
    inv[0] = m[5] * m[10] * m[15] - m[5] * m[11] * m[14] - m[9] * m[6] * m[15] + m[9] * m[7] * m[14] + m[13] * m[6] * m[11] - m[13] * m[7] * m[10];
    inv[4] = -m[4] * m[10] * m[15] + m[4] * m[11] * m[14] + m[8] * m[6] * m[15] - m[8] * m[7] * m[14] - m[12] * m[6] * m[11] + m[12] * m[7] * m[10];
    inv[8] = m[4] * m[9] * m[15] - m[4] * m[11] * m[13] - m[8] * m[5] * m[15] + m[8] * m[7] * m[13] + m[12] * m[5] * m[11] - m[12] * m[7] * m[9];
    inv[12] = -m[4] * m[9] * m[14] + m[4] * m[10] * m[13] + m[8] * m[5] * m[14] - m[8] * m[6] * m[13] - m[12] * m[5] * m[10] + m[12] * m[6] * m[9];
    inv[1] = -m[1] * m[10] * m[15] + m[1] * m[11] * m[14] + m[9] * m[2] * m[15] - m[9] * m[3] * m[14] - m[13] * m[2] * m[11] + m[13] * m[3] * m[10];
    inv[5] = m[0] * m[10] * m[15] - m[0] * m[11] * m[14] - m[8] * m[2] * m[15] + m[8] * m[3] * m[14] + m[12] * m[2] * m[11] - m[12] * m[3] * m[10];
    inv[9] = -m[0] * m[9] * m[15] + m[0] * m[11] * m[13] + m[8] * m[1] * m[15] - m[8] * m[3] * m[13] - m[12] * m[1] * m[11] + m[12] * m[3] * m[9];
    inv[13] = m[0] * m[9] * m[14] - m[0] * m[10] * m[13] - m[8] * m[1] * m[14] + m[8] * m[2] * m[13] + m[12] * m[1] * m[10] - m[12] * m[2] * m[9];
    inv[2] = m[1] * m[6] * m[15] - m[1] * m[7] * m[14] - m[5] * m[2] * m[15] + m[5] * m[3] * m[14] + m[13] * m[2] * m[7] - m[13] * m[3] * m[6];
    inv[6] = -m[0] * m[6] * m[15] + m[0] * m[7] * m[14] + m[4] * m[2] * m[15] - m[4] * m[3] * m[14] - m[12] * m[2] * m[7] + m[12] * m[3] * m[6];
    inv[10] = m[0] * m[5] * m[15] - m[0] * m[7] * m[13] - m[4] * m[1] * m[15] + m[4] * m[3] * m[13] + m[12] * m[1] * m[7] - m[12] * m[3] * m[5];
    inv[14] = -m[0] * m[5] * m[14] + m[0] * m[6] * m[13] + m[4] * m[1] * m[14] - m[4] * m[2] * m[13] - m[12] * m[1] * m[6] + m[12] * m[2] * m[5];
    inv[3] = -m[1] * m[6] * m[11] + m[1] * m[7] * m[10] + m[5] * m[2] * m[11] - m[5] * m[3] * m[10] - m[9] * m[2] * m[7] + m[9] * m[3] * m[6];
    inv[7] = m[0] * m[6] * m[11] - m[0] * m[7] * m[10] - m[4] * m[2] * m[11] + m[4] * m[3] * m[10] + m[8] * m[2] * m[7] - m[8] * m[3] * m[6];
    inv[11] = -m[0] * m[5] * m[11] + m[0] * m[7] * m[9] + m[4] * m[1] * m[11] - m[4] * m[3] * m[9] - m[8] * m[1] * m[7] + m[8] * m[3] * m[5];
    inv[15] = m[0] * m[5] * m[10] - m[0] * m[6] * m[9] - m[4] * m[1] * m[10] + m[4] * m[2] * m[9] + m[8] * m[1] * m[6] - m[8] * m[2] * m[5];
    let det = m[0] * inv[0] + m[1] * inv[4] + m[2] * inv[8] + m[3] * inv[12];
    if (det === 0) return this.identity();
    det = 1 / det;
    for (let i = 0; i < 16; i++) m[i] = inv[i] * det;
    return this;
  }

  /** Transforms a point (w = 1) with perspective divide. */
  transformPoint(p: Vec3, out: Vec3): Vec3 {
    const e = this.e;
    const x = p.x, y = p.y, z = p.z;
    const w = e[3] * x + e[7] * y + e[11] * z + e[15];
    const iw = w !== 0 ? 1 / w : 1;
    out.x = (e[0] * x + e[4] * y + e[8] * z + e[12]) * iw;
    out.y = (e[1] * x + e[5] * y + e[9] * z + e[13]) * iw;
    out.z = (e[2] * x + e[6] * y + e[10] * z + e[14]) * iw;
    return out;
  }

  transformDirection(d: Vec3, out: Vec3): Vec3 {
    const e = this.e;
    const x = d.x, y = d.y, z = d.z;
    out.x = e[0] * x + e[4] * y + e[8] * z;
    out.y = e[1] * x + e[5] * y + e[9] * z;
    out.z = e[2] * x + e[6] * y + e[10] * z;
    return out;
  }

  /** Copies into a Float32Array for upload to the GPU. */
  toFloat32(out: Float32Array = new Float32Array(16), offset = 0): Float32Array {
    for (let i = 0; i < 16; i++) out[offset + i] = this.e[i];
    return out;
  }
}
