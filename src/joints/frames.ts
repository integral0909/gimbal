import { Vec3 } from '../math/vec3.js';
import { Quat } from '../math/quat.js';
import type { Body } from '../dynamics/body.js';

/**
 * Anchor bookkeeping shared by the joints: a point fixed in each body,
 * stored in body space, and the per-step world quantities derived from it.
 */
export class AnchorPair {
  /** Anchor in body A's frame (relative to its origin). */
  readonly localA = new Vec3();
  readonly localB = new Vec3();
  /** World anchor points this step. */
  readonly pA = new Vec3();
  readonly pB = new Vec3();
  /** Offsets from each center of mass to its anchor this step. */
  readonly rA = new Vec3();
  readonly rB = new Vec3();
  /** pB - pA */
  readonly d = new Vec3();

  /** Sets both anchors from one world point. */
  setWorld(a: Body, b: Body, worldPoint: Vec3): this {
    a.worldToLocal(worldPoint, this.localA);
    b.worldToLocal(worldPoint, this.localB);
    return this;
  }

  setWorldPair(a: Body, b: Body, worldA: Vec3, worldB: Vec3): this {
    a.worldToLocal(worldA, this.localA);
    b.worldToLocal(worldB, this.localB);
    return this;
  }

  update(a: Body, b: Body): void {
    a.localToWorld(this.localA, this.pA);
    b.localToWorld(this.localB, this.pB);
    this.rA.subVectors(this.pA, a.worldCenter);
    this.rB.subVectors(this.pB, b.worldCenter);
    this.d.subVectors(this.pB, this.pA);
  }
}

/** Rotates a world direction into a body's frame. */
export function toLocalDir(b: Body, worldDir: Vec3, out: Vec3): Vec3 {
  return b.rotation.rotateInverse(worldDir, out);
}

/** Any unit vector perpendicular to unit vector n. */
export function perpendicular(n: Vec3, out: Vec3): Vec3 {
  const t2 = new Vec3();
  Vec3.computeBasis(n, out, t2);
  return out;
}

/** Signed angle from u to v about unit axis n (u, v roughly perpendicular to n). */
export function signedAngle(u: Vec3, v: Vec3, n: Vec3): number {
  const cx = u.y * v.z - u.z * v.y;
  const cy = u.z * v.x - u.x * v.z;
  const cz = u.x * v.y - u.y * v.x;
  return Math.atan2(cx * n.x + cy * n.y + cz * n.z, u.dot(v));
}

const _q = new Quat();

/**
 * Small-angle rotation error that takes the target orientation qA * rel to qB,
 * written as a world-space rotation vector (axis * angle) into out.
 */
export function rotationError(qA: Quat, qB: Quat, rel: Quat, out: Vec3): Vec3 {
  // err = qB * conj(qA * rel)
  _q.multiplyQuats(qA, rel).conjugate();
  _q.premultiply(qB);
  if (_q.w < 0) _q.set(-_q.x, -_q.y, -_q.z, -_q.w);
  return out.set(2 * _q.x, 2 * _q.y, 2 * _q.z);
}
