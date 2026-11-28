import { Vec3 } from '../math/vec3.js';
import type { RawManifold } from '../collision/manifold.js';
import type { Body } from './body.js';

/** A persistent contact point with solver state. */
export class ContactPoint {
  /** Contact point relative to each body's origin, in body space (for debugging and matching). */
  readonly localA = new Vec3();
  readonly localB = new Vec3();
  /** World-space contact point (midpoint of the two surface points). */
  readonly position = new Vec3();
  separation = 0;
  id = 0;
  /** Accumulated impulses, kept between steps for warm starting. */
  normalImpulse = 0;
  tangentImpulse1 = 0;
  tangentImpulse2 = 0;
  tangentMass1 = 0;
  tangentMass2 = 0;
  // Solver scratch.
  /** Per row (normal, tangent 1, tangent 2): rA x d, rB x d, IA^-1 (rA x d), IB^-1 (rB x d). */
  readonly jac = new Float64Array(36);
  readonly rA = new Vec3();
  readonly rB = new Vec3();
  normalMass = 0;
  velocityBias = 0;
  /** Normal relative velocity before the solve (negative when approaching). */
  approachSpeed = 0;
  /** Target separating pseudo velocity for split impulse. */
  positionBias = 0;
  pseudoImpulse = 0;
  /** True if this point was matched to a point from the previous step. */
  persisted = false;
}

/** Contact points sharing one normal between two bodies (or two sub-shapes). */
export class ContactManifold {
  subKey = 0;
  /** From body A to body B. */
  readonly normal = new Vec3();
  readonly tangent1 = new Vec3();
  readonly tangent2 = new Vec3();
  readonly points: ContactPoint[] = [];
  count = 0;
  friction = 0.5;
  restitution = 0;
}

const MATCH_DISTANCE_SQ = 0.02 * 0.02;

/**
 * Contact state for one pair of bodies. Created when the broadphase finds the
 * pair and destroyed when their fat AABBs separate. Manifolds are rebuilt by
 * the narrowphase each step; impulses carry over by feature id.
 */
export class ContactPair {
  readonly bodyA: Body;
  readonly bodyB: Body;
  readonly key: number;
  manifolds: ContactManifold[] = [];
  private back: ContactManifold[] = [];
  private spare: ContactManifold[] = [];
  /** True if any manifold has a point with separation below zero (actual touch). */
  touching = false;
  /** True if the pair had any manifold in the previous step. */
  wasTouching = false;

  constructor(a: Body, b: Body, key: number) {
    this.bodyA = a;
    this.bodyB = b;
    this.key = key;
  }

  get pointCount(): number {
    let n = 0;
    for (const m of this.manifolds) n += m.count;
    return n;
  }

  get hasContacts(): boolean {
    return this.manifolds.length > 0;
  }

  clear(): void {
    for (const m of this.manifolds) this.spare.push(m);
    this.manifolds.length = 0;
    this.wasTouching = this.touching;
    this.touching = false;
  }

  /** Replaces the manifolds with new narrowphase output, keeping impulses of matched points. */
  update(raw: RawManifold[], count: number, friction: number, restitution: number, warmStart: boolean): void {
    const old = this.manifolds;
    const next = this.back;
    next.length = 0;
    this.wasTouching = this.touching;
    let touching = false;
    const a = this.bodyA, b = this.bodyB;
    for (let i = 0; i < count; i++) {
      const r = raw[i];
      let prev: ContactManifold | null = null;
      for (const m of old) {
        if (m.subKey === r.subKey) {
          prev = m;
          break;
        }
      }
      const m = this.spare.pop() ?? new ContactManifold();
      m.subKey = r.subKey;
      m.normal.copy(r.normal);
      Vec3.computeBasis(m.normal, m.tangent1, m.tangent2);
      m.friction = friction;
      m.restitution = restitution;
      m.count = 0;
      for (let k = 0; k < r.count; k++) {
        const rc = r.points[k];
        if (m.count === m.points.length) m.points.push(new ContactPoint());
        const p = m.points[m.count++];
        p.position.addVectors(rc.pointA, rc.pointB).scale(0.5);
        a.worldToLocal(rc.pointA, p.localA);
        b.worldToLocal(rc.pointB, p.localB);
        p.separation = rc.separation;
        p.id = rc.id;
        p.normalImpulse = 0;
        p.tangentImpulse1 = 0;
        p.tangentImpulse2 = 0;
        p.persisted = false;
        if (rc.separation < 0) touching = true;
        if (prev && warmStart) {
          let match: ContactPoint | null = null;
          for (let q = 0; q < prev.count; q++) {
            if (prev.points[q].id === rc.id) {
              match = prev.points[q];
              break;
            }
          }
          if (!match) {
            let best = MATCH_DISTANCE_SQ;
            for (let q = 0; q < prev.count; q++) {
              const d = prev.points[q].position.distanceSqTo(p.position);
              if (d < best) {
                best = d;
                match = prev.points[q];
              }
            }
          }
          if (match) {
            p.normalImpulse = match.normalImpulse;
            p.tangentImpulse1 = match.tangentImpulse1;
            p.tangentImpulse2 = match.tangentImpulse2;
            p.persisted = true;
          }
        }
      }
      next.push(m);
    }
    for (const m of old) this.spare.push(m);
    // Swap the two arrays so no new array is made each step.
    this.back = old;
    this.manifolds = next;
    this.touching = touching;
  }
}

/** Pair key for two body ids. Requires ids below 2^26. */
export function pairKey(idA: number, idB: number): number {
  return idA < idB ? idA * 67108864 + idB : idB * 67108864 + idA;
}

/** Friction mixing: geometric mean. */
export function mixFriction(a: number, b: number): number {
  return Math.sqrt(a * b);
}

/** Restitution mixing: the larger value. */
export function mixRestitution(a: number, b: number): number {
  return Math.max(a, b);
}
