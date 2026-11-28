import { Vec3 } from './vec3.js';
import { Quat } from './quat.js';

const _tmp = new Vec3();

/** A rigid transform: rotate, then translate. */
export class Transform {
  readonly position: Vec3;
  readonly rotation: Quat;

  constructor(position?: Vec3, rotation?: Quat) {
    this.position = position ? position.clone() : new Vec3();
    this.rotation = rotation ? rotation.clone() : new Quat();
  }

  set(position: Vec3, rotation: Quat): this {
    this.position.copy(position);
    this.rotation.copy(rotation);
    return this;
  }

  identity(): this {
    this.position.setZero();
    this.rotation.identity();
    return this;
  }

  copy(t: Transform): this {
    this.position.copy(t.position);
    this.rotation.copy(t.rotation);
    return this;
  }

  clone(): Transform {
    return new Transform(this.position, this.rotation);
  }

  /** Local point to world point. out may alias p. */
  applyPoint(p: Vec3, out: Vec3): Vec3 {
    this.rotation.rotate(p, out);
    return out.add(this.position);
  }

  /** World point to local point. out may alias p. */
  applyInversePoint(p: Vec3, out: Vec3): Vec3 {
    out.subVectors(p, this.position);
    return this.rotation.rotateInverse(out, out);
  }

  applyDirection(d: Vec3, out: Vec3): Vec3 {
    return this.rotation.rotate(d, out);
  }

  applyInverseDirection(d: Vec3, out: Vec3): Vec3 {
    return this.rotation.rotateInverse(d, out);
  }

  /** this = a * b, so applying the result equals applying b then a. Safe with aliasing. */
  multiplyTransforms(a: Transform, b: Transform): this {
    a.rotation.rotate(b.position, _tmp);
    _tmp.add(a.position);
    this.rotation.multiplyQuats(a.rotation, b.rotation);
    this.position.copy(_tmp);
    return this;
  }

  /** this = inverse(a) * b: b expressed in the local frame of a. */
  relative(a: Transform, b: Transform): this {
    const dx = b.position.x - a.position.x;
    const dy = b.position.y - a.position.y;
    const dz = b.position.z - a.position.z;
    this.position.set(dx, dy, dz);
    a.rotation.rotateInverse(this.position, this.position);
    this.rotation.conjugateMultiply(a.rotation, b.rotation);
    return this;
  }

  invert(): this {
    this.rotation.conjugate();
    this.rotation.rotate(this.position, this.position);
    this.position.negate();
    return this;
  }
}
