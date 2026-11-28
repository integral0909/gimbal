import { Vec3 } from '../math/vec3.js';
import type { ContactManifold, ContactPair } from './contact.js';
import type { SolverSettings } from './settings.js';
import type { Body } from './body.js';

const _rn = new Vec3();
const _dv = new Vec3();
const _p = new Vec3();
const _t = new Vec3();
const _w = new Vec3();
const _ang = new Vec3();

/** Effective mass term n . ((I^-1 (r x n)) x r). */
function angularTerm(invI: { mulVec(v: Vec3, out: Vec3): Vec3 }, r: Vec3, n: Vec3): number {
  _rn.crossVectors(r, n);
  invI.mulVec(_rn, _w);
  _t.crossVectors(_w, r);
  return _t.dot(n);
}

/**
 * Sequential impulse solver for contacts (after Catto, "Iterative Dynamics
 * with Temporal Coherence").
 *
 * Each contact point has a normal row and two friction rows (along a tangent
 * basis that depends only on the normal, so warm starting stays valid).
 * Friction at a point is limited by the friction coefficient times that
 * point's normal impulse.
 *
 * Points that are not touching yet (positive separation) act as speculative
 * contacts: they only stop the approach speed that would close the gap
 * within this step.
 *
 * Penetration is fixed with split impulses: a separate set of "pseudo"
 * velocities is solved after the real velocities, used to move the bodies
 * this step, and then thrown away. Unlike a Baumgarte bias in the velocity
 * solve, this pushes bodies apart without making them bounce.
 */
export class ContactSolver {
  private pairs: ContactPair[] = [];

  setPairs(pairs: ContactPair[]): void {
    this.pairs = pairs;
  }

  prepare(dt: number, s: SolverSettings): void {
    const invDt = 1 / dt;
    for (const pair of this.pairs) {
      const a = pair.bodyA, b = pair.bodyB;
      const mA = a.invMass, mB = b.invMass;
      const iA = a.invInertiaWorld, iB = b.invInertiaWorld;
      for (const m of pair.manifolds) {
        const n = m.normal;
        for (let i = 0; i < m.count; i++) {
          const p = m.points[i];
          p.rA.subVectors(p.position, a.worldCenter);
          p.rB.subVectors(p.position, b.worldCenter);
          const kN = mA + mB + angularTerm(iA, p.rA, n) + angularTerm(iB, p.rB, n);
          p.normalMass = kN > 0 ? 1 / kN : 0;
          const kT1p = mA + mB + angularTerm(iA, p.rA, m.tangent1) + angularTerm(iB, p.rB, m.tangent1);
          const kT2p = mA + mB + angularTerm(iA, p.rA, m.tangent2) + angularTerm(iB, p.rB, m.tangent2);
          p.tangentMass1 = kT1p > 0 ? 1 / kT1p : 0;
          p.tangentMass2 = kT2p > 0 ? 1 / kT2p : 0;
          if (!s.warmStarting) {
            p.normalImpulse = 0;
            p.tangentImpulse1 = 0;
            p.tangentImpulse2 = 0;
          }
          const sep = p.separation;
          let bias = 0;
          if (sep > 0) bias = -sep * invDt; // speculative: allow closing the gap, no more
          p.positionBias = sep < -s.linearSlop ? Math.min(s.baumgarte * (-sep - s.linearSlop) * invDt, s.maxBiasVelocity) : 0;
          p.pseudoImpulse = 0;
          // Approach speed before the solve, used by applyRestitution.
          p.approachSpeed = relativeVelocity(a, b, p.rA, p.rB, _dv).dot(n);
          p.velocityBias = bias;
        }
      }
    }
  }

  warmStart(): void {
    for (const pair of this.pairs) {
      const a = pair.bodyA, b = pair.bodyB;
      for (const m of pair.manifolds) {
        for (let i = 0; i < m.count; i++) {
          const p = m.points[i];
          _p.copy(m.normal).scale(p.normalImpulse).addScaled(m.tangent1, p.tangentImpulse1).addScaled(m.tangent2, p.tangentImpulse2);
          applyImpulse(a, b, p.rA, p.rB, _p);
        }
      }
    }
  }

  /**
   * One Gauss-Seidel sweep. With `reverse`, the pairs are visited backwards.
   * Alternating the direction between iterations lets impulses travel
   * through a stack in both directions in one pair of sweeps.
   */
  solveVelocities(reverse = false): void {
    const pairs = this.pairs;
    if (reverse) {
      for (let k = pairs.length - 1; k >= 0; k--) {
        const pair = pairs[k];
        for (const m of pair.manifolds) this.solveManifold(pair.bodyA, pair.bodyB, m);
      }
    } else {
      for (const pair of pairs) {
        for (const m of pair.manifolds) this.solveManifold(pair.bodyA, pair.bodyB, m);
      }
    }
  }

  /**
   * Restitution, applied once after the velocity iterations (as in Box2D v3).
   * Points that were approaching faster than the threshold and received an
   * impulse this step get a target separating speed of e times the approach
   * speed. Doing it after the solve also works for speculative points, which
   * stop a body just short of the surface.
   */
  applyRestitution(threshold: number): void {
    for (const pair of this.pairs) {
      const a = pair.bodyA, b = pair.bodyB;
      for (const m of pair.manifolds) {
        if (m.restitution === 0) continue;
        const n = m.normal;
        for (let i = 0; i < m.count; i++) {
          const p = m.points[i];
          if (p.approachSpeed > -threshold || p.normalImpulse === 0) continue;
          const vn = relativeVelocity(a, b, p.rA, p.rB, _dv).dot(n);
          let lambda = -p.normalMass * (vn + m.restitution * p.approachSpeed);
          const old = p.normalImpulse;
          p.normalImpulse = Math.max(0, old + lambda);
          lambda = p.normalImpulse - old;
          _p.copy(n).scale(lambda);
          applyImpulse(a, b, p.rA, p.rB, _p);
        }
      }
    }
  }

  /** One split-impulse iteration over pseudo velocities. */
  solvePositions(): void {
    for (const pair of this.pairs) {
      const a = pair.bodyA, b = pair.bodyB;
      for (const m of pair.manifolds) {
        const n = m.normal;
        for (let i = 0; i < m.count; i++) {
          const p = m.points[i];
          if (p.positionBias === 0 && p.pseudoImpulse === 0) continue;
          pseudoRelativeVelocity(a, b, p.rA, p.rB, _dv);
          const vn = _dv.dot(n);
          let lambda = p.normalMass * (p.positionBias - vn);
          const old = p.pseudoImpulse;
          p.pseudoImpulse = Math.max(0, old + lambda);
          lambda = p.pseudoImpulse - old;
          _p.copy(n).scale(lambda);
          applyPseudoImpulse(a, b, p.rA, p.rB, _p);
        }
      }
    }
  }

  private solveManifold(a: Body, b: Body, m: ContactManifold): void {
    const n = m.normal;
    for (let i = 0; i < m.count; i++) {
      const p = m.points[i];
      const maxF = m.friction * p.normalImpulse;
      relativeVelocity(a, b, p.rA, p.rB, _dv);
      // Both tangent rows from the same velocity, then clamp to the friction circle.
      const o1 = p.tangentImpulse1, o2 = p.tangentImpulse2;
      let t1 = o1 - p.tangentMass1 * _dv.dot(m.tangent1);
      let t2 = o2 - p.tangentMass2 * _dv.dot(m.tangent2);
      const len = t1 * t1 + t2 * t2;
      if (len > maxF * maxF) {
        const sc = maxF / Math.sqrt(len);
        t1 *= sc;
        t2 *= sc;
      }
      p.tangentImpulse1 = t1;
      p.tangentImpulse2 = t2;
      _p.copy(m.tangent1).scale(t1 - o1).addScaled(m.tangent2, t2 - o2);
      applyImpulse(a, b, p.rA, p.rB, _p);
    }
    for (let i = 0; i < m.count; i++) {
      const p = m.points[i];
      relativeVelocity(a, b, p.rA, p.rB, _dv);
      const vn = _dv.dot(n);
      let lambda = -p.normalMass * (vn - p.velocityBias);
      const old = p.normalImpulse;
      p.normalImpulse = Math.max(0, old + lambda);
      lambda = p.normalImpulse - old;
      _p.copy(n).scale(lambda);
      applyImpulse(a, b, p.rA, p.rB, _p);
    }
  }
}

/** Velocity of B's point relative to A's point. */
function relativeVelocity(a: Body, b: Body, rA: Vec3, rB: Vec3, out: Vec3): Vec3 {
  const wa = a.angularVelocity, wb = b.angularVelocity;
  const va = a.linearVelocity, vb = b.linearVelocity;
  out.x = vb.x + (wb.y * rB.z - wb.z * rB.y) - va.x - (wa.y * rA.z - wa.z * rA.y);
  out.y = vb.y + (wb.z * rB.x - wb.x * rB.z) - va.y - (wa.z * rA.x - wa.x * rA.z);
  out.z = vb.z + (wb.x * rB.y - wb.y * rB.x) - va.z - (wa.x * rA.y - wa.y * rA.x);
  return out;
}

/** Applies impulse +P to B and -P to A at their contact offsets. */
function applyImpulse(a: Body, b: Body, rA: Vec3, rB: Vec3, P: Vec3): void {
  if (a.invMass > 0) {
    a.linearVelocity.addScaled(P, -a.invMass);
    _ang.crossVectors(rA, P);
    a.invInertiaWorld.mulVec(_ang, _ang);
    a.angularVelocity.sub(_ang);
  }
  if (b.invMass > 0) {
    b.linearVelocity.addScaled(P, b.invMass);
    _ang.crossVectors(rB, P);
    b.invInertiaWorld.mulVec(_ang, _ang);
    b.angularVelocity.add(_ang);
  }
}

function pseudoRelativeVelocity(a: Body, b: Body, rA: Vec3, rB: Vec3, out: Vec3): Vec3 {
  const wa = a.pseudoAngular, wb = b.pseudoAngular;
  const va = a.pseudoLinear, vb = b.pseudoLinear;
  out.x = vb.x + (wb.y * rB.z - wb.z * rB.y) - va.x - (wa.y * rA.z - wa.z * rA.y);
  out.y = vb.y + (wb.z * rB.x - wb.x * rB.z) - va.y - (wa.z * rA.x - wa.x * rA.z);
  out.z = vb.z + (wb.x * rB.y - wb.y * rB.x) - va.z - (wa.x * rA.y - wa.y * rA.x);
  return out;
}

function applyPseudoImpulse(a: Body, b: Body, rA: Vec3, rB: Vec3, P: Vec3): void {
  if (a.invMass > 0) {
    a.pseudoLinear.addScaled(P, -a.invMass);
    _ang.crossVectors(rA, P);
    a.invInertiaWorld.mulVec(_ang, _ang);
    a.pseudoAngular.sub(_ang);
  }
  if (b.invMass > 0) {
    b.pseudoLinear.addScaled(P, b.invMass);
    _ang.crossVectors(rB, P);
    b.invInertiaWorld.mulVec(_ang, _ang);
    b.pseudoAngular.add(_ang);
  }
}
