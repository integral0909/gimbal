import type { Vec3 } from '../math/vec3.js';
import type { ContactManifold, ContactPair, ContactPoint } from './contact.js';
import type { SolverSettings } from './settings.js';
import type { Body } from './body.js';

/**
 * Sequential impulse solver for contacts (after Catto, "Iterative Dynamics
 * with Temporal Coherence").
 *
 * Each contact point has a normal row and two friction rows (along a tangent
 * basis that depends only on the normal, so warm starting stays valid).
 * Friction at a point is limited to a circle of radius friction times that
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
 *
 * For speed, `prepare` stores per row the vectors r x d and I^-1 (r x d) for
 * both bodies in the point's `jac` array, so an iteration is plain
 * arithmetic without matrix products or temporary vectors.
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
      const iA = a.invInertiaWorld.e, iB = b.invInertiaWorld.e;
      const ca = a.worldCenter, cb = b.worldCenter;
      for (const m of pair.manifolds) {
        for (let i = 0; i < m.count; i++) {
          const p = m.points[i];
          const rax = p.position.x - ca.x, ray = p.position.y - ca.y, raz = p.position.z - ca.z;
          const rbx = p.position.x - cb.x, rby = p.position.y - cb.y, rbz = p.position.z - cb.z;
          p.rA.set(rax, ray, raz);
          p.rB.set(rbx, rby, rbz);
          const J = p.jac;
          p.normalMass = fillRow(J, 0, m.normal, rax, ray, raz, rbx, rby, rbz, mA, mB, iA, iB);
          p.tangentMass1 = fillRow(J, 12, m.tangent1, rax, ray, raz, rbx, rby, rbz, mA, mB, iA, iB);
          p.tangentMass2 = fillRow(J, 24, m.tangent2, rax, ray, raz, rbx, rby, rbz, mA, mB, iA, iB);
          if (!s.warmStarting) {
            p.normalImpulse = 0;
            p.tangentImpulse1 = 0;
            p.tangentImpulse2 = 0;
          }
          const sep = p.separation;
          // Speculative: allow closing the gap, no more.
          p.velocityBias = sep > 0 ? -sep * invDt : 0;
          p.positionBias = sep < -s.linearSlop ? Math.min(s.baumgarte * (-sep - s.linearSlop) * invDt, s.maxBiasVelocity) : 0;
          p.pseudoImpulse = 0;
          // Approach speed before the solve, used by applyRestitution.
          p.approachSpeed = rowVelocity(J, 0, m.normal, a.linearVelocity, a.angularVelocity, b.linearVelocity, b.angularVelocity);
        }
      }
    }
  }

  warmStart(): void {
    for (const pair of this.pairs) {
      const a = pair.bodyA, b = pair.bodyB;
      const mA = a.invMass, mB = b.invMass;
      const va = a.linearVelocity, wa = a.angularVelocity, vb = b.linearVelocity, wb = b.angularVelocity;
      for (const m of pair.manifolds) {
        for (let i = 0; i < m.count; i++) {
          const p = m.points[i];
          applyRow(p.jac, 0, m.normal, p.normalImpulse, mA, mB, va, wa, vb, wb);
          applyRow(p.jac, 12, m.tangent1, p.tangentImpulse1, mA, mB, va, wa, vb, wb);
          applyRow(p.jac, 24, m.tangent2, p.tangentImpulse2, mA, mB, va, wa, vb, wb);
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
        for (const m of pair.manifolds) solveManifold(pair.bodyA, pair.bodyB, m);
      }
    } else {
      for (const pair of pairs) {
        for (const m of pair.manifolds) solveManifold(pair.bodyA, pair.bodyB, m);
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
      const va = a.linearVelocity, wa = a.angularVelocity, vb = b.linearVelocity, wb = b.angularVelocity;
      for (const m of pair.manifolds) {
        if (m.restitution === 0) continue;
        for (let i = 0; i < m.count; i++) {
          const p = m.points[i];
          if (p.approachSpeed > -threshold || p.normalImpulse === 0) continue;
          const vn = rowVelocity(p.jac, 0, m.normal, va, wa, vb, wb);
          let lambda = -p.normalMass * (vn + m.restitution * p.approachSpeed);
          const old = p.normalImpulse;
          p.normalImpulse = Math.max(0, old + lambda);
          lambda = p.normalImpulse - old;
          applyRow(p.jac, 0, m.normal, lambda, a.invMass, b.invMass, va, wa, vb, wb);
        }
      }
    }
  }

  /** One split-impulse iteration over pseudo velocities. */
  solvePositions(): void {
    for (const pair of this.pairs) {
      const a = pair.bodyA, b = pair.bodyB;
      const va = a.pseudoLinear, wa = a.pseudoAngular, vb = b.pseudoLinear, wb = b.pseudoAngular;
      for (const m of pair.manifolds) {
        for (let i = 0; i < m.count; i++) {
          const p = m.points[i];
          if (p.positionBias === 0 && p.pseudoImpulse === 0) continue;
          const vn = rowVelocity(p.jac, 0, m.normal, va, wa, vb, wb);
          let lambda = p.normalMass * (p.positionBias - vn);
          const old = p.pseudoImpulse;
          p.pseudoImpulse = Math.max(0, old + lambda);
          lambda = p.pseudoImpulse - old;
          applyRow(p.jac, 0, m.normal, lambda, a.invMass, b.invMass, va, wa, vb, wb);
        }
      }
    }
  }
}

/**
 * Fills row data at offset o for direction d: [rA x d, rB x d, IA^-1 (rA x d), IB^-1 (rB x d)]
 * and returns the effective mass 1 / (mA + mB + (rA x d) IA^-1 (rA x d) + ...).
 */
function fillRow(
  J: Float64Array, o: number, d: Vec3,
  rax: number, ray: number, raz: number, rbx: number, rby: number, rbz: number,
  mA: number, mB: number, iA: Float64Array, iB: Float64Array,
): number {
  const ax = ray * d.z - raz * d.y, ay = raz * d.x - rax * d.z, az = rax * d.y - ray * d.x;
  const bx = rby * d.z - rbz * d.y, by = rbz * d.x - rbx * d.z, bz = rbx * d.y - rby * d.x;
  const iax = iA[0] * ax + iA[1] * ay + iA[2] * az;
  const iay = iA[3] * ax + iA[4] * ay + iA[5] * az;
  const iaz = iA[6] * ax + iA[7] * ay + iA[8] * az;
  const ibx = iB[0] * bx + iB[1] * by + iB[2] * bz;
  const iby = iB[3] * bx + iB[4] * by + iB[5] * bz;
  const ibz = iB[6] * bx + iB[7] * by + iB[8] * bz;
  J[o] = ax; J[o + 1] = ay; J[o + 2] = az;
  J[o + 3] = bx; J[o + 4] = by; J[o + 5] = bz;
  J[o + 6] = iax; J[o + 7] = iay; J[o + 8] = iaz;
  J[o + 9] = ibx; J[o + 10] = iby; J[o + 11] = ibz;
  const k = mA + mB + ax * iax + ay * iay + az * iaz + bx * ibx + by * iby + bz * ibz;
  return k > 0 ? 1 / k : 0;
}

/** Relative velocity along row o: d.(vB - vA) + (rB x d).wB - (rA x d).wA */
function rowVelocity(J: Float64Array, o: number, d: Vec3, va: Vec3, wa: Vec3, vb: Vec3, wb: Vec3): number {
  return (
    d.x * (vb.x - va.x) + d.y * (vb.y - va.y) + d.z * (vb.z - va.z) +
    J[o + 3] * wb.x + J[o + 4] * wb.y + J[o + 5] * wb.z -
    (J[o] * wa.x + J[o + 1] * wa.y + J[o + 2] * wa.z)
  );
}

/** Applies impulse lambda along row o: +d to B, -d to A. */
function applyRow(J: Float64Array, o: number, d: Vec3, lambda: number, mA: number, mB: number, va: Vec3, wa: Vec3, vb: Vec3, wb: Vec3): void {
  if (lambda === 0) return;
  if (mA > 0) {
    const la = mA * lambda;
    va.x -= d.x * la; va.y -= d.y * la; va.z -= d.z * la;
    wa.x -= J[o + 6] * lambda; wa.y -= J[o + 7] * lambda; wa.z -= J[o + 8] * lambda;
  }
  if (mB > 0) {
    const lb = mB * lambda;
    vb.x += d.x * lb; vb.y += d.y * lb; vb.z += d.z * lb;
    wb.x += J[o + 9] * lambda; wb.y += J[o + 10] * lambda; wb.z += J[o + 11] * lambda;
  }
}

function solveManifold(a: Body, b: Body, m: ContactManifold): void {
  const va = a.linearVelocity, wa = a.angularVelocity, vb = b.linearVelocity, wb = b.angularVelocity;
  const mA = a.invMass, mB = b.invMass;
  const t1 = m.tangent1, t2 = m.tangent2, n = m.normal;
  const points = m.points;
  const count = m.count;
  // Friction first, limited by the normal impulse from the previous iteration.
  for (let i = 0; i < count; i++) {
    const p: ContactPoint = points[i];
    const J = p.jac;
    const maxF = m.friction * p.normalImpulse;
    const v1 = rowVelocity(J, 12, t1, va, wa, vb, wb);
    const v2 = rowVelocity(J, 24, t2, va, wa, vb, wb);
    const o1 = p.tangentImpulse1, o2 = p.tangentImpulse2;
    let i1 = o1 - p.tangentMass1 * v1;
    let i2 = o2 - p.tangentMass2 * v2;
    const len = i1 * i1 + i2 * i2;
    if (len > maxF * maxF) {
      const sc = len > 0 ? maxF / Math.sqrt(len) : 0;
      i1 *= sc;
      i2 *= sc;
    }
    p.tangentImpulse1 = i1;
    p.tangentImpulse2 = i2;
    applyRow(J, 12, t1, i1 - o1, mA, mB, va, wa, vb, wb);
    applyRow(J, 24, t2, i2 - o2, mA, mB, va, wa, vb, wb);
  }
  for (let i = 0; i < count; i++) {
    const p = points[i];
    const J = p.jac;
    const vn = rowVelocity(J, 0, n, va, wa, vb, wb);
    const old = p.normalImpulse;
    const next = Math.max(0, old - p.normalMass * (vn - p.velocityBias));
    p.normalImpulse = next;
    applyRow(J, 0, n, next - old, mA, mB, va, wa, vb, wb);
  }
}
