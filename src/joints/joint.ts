import { Vec3 } from '../math/vec3.js';
import { Mat3 } from '../math/mat3.js';
import type { Body } from '../dynamics/body.js';
import type { SolverSettings } from '../dynamics/settings.js';
import type { World } from '../dynamics/world.js';

const _t = new Vec3();

/**
 * One scalar velocity constraint J v + bias = 0 (or an inequality when the
 * bounds are finite). J is split into linear and angular parts for each body.
 */
export class ConstraintRow {
  readonly linA = new Vec3();
  readonly angA = new Vec3();
  readonly linB = new Vec3();
  readonly angB = new Vec3();
  /** I^-1 * angular parts, cached in prepare. */
  readonly iAngA = new Vec3();
  readonly iAngB = new Vec3();
  effMass = 0;
  bias = 0;
  /** Softness (constraint force mixing), 0 for rigid rows. */
  gamma = 0;
  lower = -Infinity;
  upper = Infinity;
  /** Accumulated impulse, kept between steps for warm starting. */
  impulse = 0;
  active = false;


  /** Sets J for a linear constraint along unit axis d with anchor offsets rA, rB. */
  setLinear(d: Vec3, rA: Vec3, rB: Vec3): this {
    this.linA.copy(d).negate();
    this.angA.crossVectors(rA, d).negate();
    this.linB.copy(d);
    this.angB.crossVectors(rB, d);
    return this;
  }

  /** Sets J for an angular constraint about unit axis d (relative angular velocity). */
  setAngular(d: Vec3): this {
    this.linA.setZero();
    this.angA.copy(d).negate();
    this.linB.setZero();
    this.angB.copy(d);
    return this;
  }

  /** Computes the effective mass. Call after J, gamma are set. */
  finalize(a: Body, b: Body): void {
    a.invInertiaWorld.mulVec(this.angA, this.iAngA);
    b.invInertiaWorld.mulVec(this.angB, this.iAngB);
    const k =
      a.invMass * this.linA.lengthSq() + this.angA.dot(this.iAngA) +
      b.invMass * this.linB.lengthSq() + this.angB.dot(this.iAngB) + this.gamma;
    this.effMass = k > 1e-300 ? 1 / k : 0;
    this.active = true;
  }

  /**
   * Makes the row a rigid equality with Baumgarte correction: a fraction
   * beta of the position error c is removed per step through the velocity
   * target. (For joints this keeps pendulum energy much closer to constant
   * than correcting positions separately, because the inward correction
   * stands in for the centripetal term the linearized constraint misses.)
   */
  rigid(c: number, beta: number, invDt: number): this {
    this.gamma = 0;
    this.bias = beta * c * invDt;
    this.lower = -Infinity;
    this.upper = Infinity;
    return this;
  }

  /**
   * Makes the row a damped spring with the given frequency (Hz) and damping
   * ratio. `mass` is the effective mass the spring acts on.
   */
  soft(c: number, frequency: number, dampingRatio: number, dt: number, a: Body, b: Body): this {
    // Effective mass without softness.
    a.invInertiaWorld.mulVec(this.angA, _t);
    let k = a.invMass * this.linA.lengthSq() + this.angA.dot(_t);
    b.invInertiaWorld.mulVec(this.angB, _t);
    k += b.invMass * this.linB.lengthSq() + this.angB.dot(_t);
    const mass = k > 0 ? 1 / k : 0;
    const omega = 2 * Math.PI * frequency;
    const stiffness = mass * omega * omega;
    const damping = 2 * mass * dampingRatio * omega;
    const g = dt * (damping + dt * stiffness);
    this.gamma = g > 0 ? 1 / g : 0;
    this.bias = c * dt * stiffness * this.gamma;
    this.lower = -Infinity;
    this.upper = Infinity;
    return this;
  }

  jv(a: Body, b: Body): number {
    return (
      this.linA.dot(a.linearVelocity) + this.angA.dot(a.angularVelocity) +
      this.linB.dot(b.linearVelocity) + this.angB.dot(b.angularVelocity)
    );
  }

  apply(a: Body, b: Body, lambda: number): void {
    if (a.invMass > 0) {
      a.linearVelocity.addScaled(this.linA, a.invMass * lambda);
      a.angularVelocity.addScaled(this.iAngA, lambda);
    }
    if (b.invMass > 0) {
      b.linearVelocity.addScaled(this.linB, b.invMass * lambda);
      b.angularVelocity.addScaled(this.iAngB, lambda);
    }
  }

  solve(a: Body, b: Body): void {
    if (!this.active) return;
    let lambda = -this.effMass * (this.jv(a, b) + this.bias + this.gamma * this.impulse);
    const old = this.impulse;
    this.impulse = Math.max(this.lower, Math.min(this.upper, old + lambda));
    lambda = this.impulse - old;
    this.apply(a, b, lambda);
  }

  warmStart(a: Body, b: Body): void {
    if (this.active && this.impulse !== 0) this.apply(a, b, this.impulse);
  }

  /** Deactivates the row and clears its impulse. */
  disable(): void {
    this.active = false;
    this.impulse = 0;
  }
}


const _k = new Mat3();
const _s1 = new Mat3();
const _s2 = new Mat3();
const _v3 = new Vec3();
const _l3 = new Vec3();
const _ta = new Vec3();

/**
 * A 3-dimensional constraint solved as one block: either a point-to-point
 * constraint (anchors coincide) or an angular lock (no relative rotation).
 * Solving the three axes together with the inverse of the 3x3 effective mass
 * converges in one iteration for a single joint, where row-by-row
 * Gauss-Seidel converges slowly when the lever arm is long.
 */
export class BlockConstraint {
  /** true: point constraint with offsets rA, rB; false: angular lock. */
  linear = true;
  readonly rA = new Vec3();
  readonly rB = new Vec3();
  /** Inverse effective mass matrix. */
  readonly invK = new Mat3();
  readonly impulse = new Vec3();
  /** Velocity target offset (Baumgarte term or spring). */
  readonly bias = new Vec3();
  gamma = 0;
  /** Largest impulse magnitude per step (Infinity for none). */
  maxImpulse = Infinity;

  /** Point constraint: C = pB - pA, with Baumgarte factor beta. */
  preparePoint(a: Body, b: Body, rA: Vec3, rB: Vec3, c: Vec3, beta: number, invDt: number): void {
    this.linear = true;
    this.rA.copy(rA);
    this.rB.copy(rB);
    this.computePointK(a, b, 0);
    this.bias.copy(c).scale(beta * invDt);
    this.gamma = 0;
    this.maxImpulse = Infinity;
  }

  /** Soft point constraint (spring toward C = 0). */
  prepareSoftPoint(a: Body, b: Body, rA: Vec3, rB: Vec3, c: Vec3, frequency: number, dampingRatio: number, dt: number, maxImpulse: number): void {
    this.linear = true;
    this.rA.copy(rA);
    this.rB.copy(rB);
    // Spring on the effective mass of the translation (use the mean diagonal).
    this.computePointK(a, b, 0);
    const k = this.invK.clone().invert();
    const meanK = (k.e[0] + k.e[4] + k.e[8]) / 3;
    const mass = meanK > 0 ? 1 / meanK : 0;
    const omega = 2 * Math.PI * frequency;
    const stiffness = mass * omega * omega;
    const damping = 2 * mass * dampingRatio * omega;
    const g = dt * (damping + dt * stiffness);
    this.gamma = g > 0 ? 1 / g : 0;
    this.computePointK(a, b, this.gamma);
    this.bias.copy(c).scale(dt * stiffness * this.gamma);
    this.maxImpulse = maxImpulse;
  }

  /** Angular lock: c is the rotation error vector (world space). */
  prepareAngular(a: Body, b: Body, c: Vec3, beta: number, invDt: number): void {
    this.linear = false;
    _k.copy(a.invInertiaWorld).add(b.invInertiaWorld);
    this.invK.copy(_k).invert();
    this.bias.copy(c).scale(beta * invDt);
    this.gamma = 0;
    this.maxImpulse = Infinity;
  }

  private computePointK(a: Body, b: Body, gamma: number): void {
    // K = (mA + mB) I - [rA] IA [rA] - [rB] IB [rB]  (with [r] the skew matrix)
    const m = a.invMass + b.invMass + gamma;
    _k.setDiagonal(m, m, m);
    _s1.setSkew(this.rA);
    _s2.multiplyMatrices(_s1, a.invInertiaWorld).multiply(_s1);
    _k.sub(_s2);
    _s1.setSkew(this.rB);
    _s2.multiplyMatrices(_s1, b.invInertiaWorld).multiply(_s1);
    _k.sub(_s2);
    this.invK.copy(_k).invert();
  }

  /** Relative velocity of the constraint (vB at anchor - vA at anchor, or wB - wA). */
  private cdot(a: Body, b: Body, out: Vec3): Vec3 {
    const va = a.linearVelocity, wa = a.angularVelocity;
    const vb = b.linearVelocity, wb = b.angularVelocity;
    if (!this.linear) return out.subVectors(wb, wa);
    out.crossVectors(wb, this.rB).add(vb).sub(va);
    _ta.crossVectors(wa, this.rA);
    return out.sub(_ta);
  }

  /** Applies +P to B and -P to A (linear impulse at the anchors, or angular impulse). */
  private apply(a: Body, b: Body, P: Vec3): void {
    const va = a.linearVelocity, wa = a.angularVelocity;
    const vb = b.linearVelocity, wb = b.angularVelocity;
    if (this.linear) {
      if (a.invMass > 0) {
        va.addScaled(P, -a.invMass);
        _ta.crossVectors(this.rA, P);
        a.invInertiaWorld.mulVec(_ta, _ta);
        wa.sub(_ta);
      }
      if (b.invMass > 0) {
        vb.addScaled(P, b.invMass);
        _ta.crossVectors(this.rB, P);
        b.invInertiaWorld.mulVec(_ta, _ta);
        wb.add(_ta);
      }
    } else {
      if (a.invMass > 0) {
        a.invInertiaWorld.mulVec(P, _ta);
        wa.sub(_ta);
      }
      if (b.invMass > 0) {
        b.invInertiaWorld.mulVec(P, _ta);
        wb.add(_ta);
      }
    }
  }

  warmStart(a: Body, b: Body): void {
    this.apply(a, b, this.impulse);
  }

  solve(a: Body, b: Body): void {
    this.cdot(a, b, _v3);
    _v3.add(this.bias).addScaled(this.impulse, this.gamma);
    this.invK.mulVec(_v3, _l3).negate();
    if (this.maxImpulse < Infinity) {
      // Clamp the accumulated impulse length.
      _v3.copy(this.impulse);
      this.impulse.add(_l3);
      const len = this.impulse.length();
      if (len > this.maxImpulse) this.impulse.scale(this.maxImpulse / len);
      _l3.subVectors(this.impulse, _v3);
    } else {
      this.impulse.add(_l3);
    }
    this.apply(a, b, _l3);
  }

}

/** Entry K_ij = J_i M^-1 J_j^T of the effective mass matrix of two rows. */
function crossMass(ri: ConstraintRow, rj: ConstraintRow, a: Body, b: Body): number {
  return (
    a.invMass * ri.linA.dot(rj.linA) + ri.angA.dot(rj.iAngA) +
    b.invMass * ri.linB.dot(rj.linB) + ri.angB.dot(rj.iAngB)
  );
}

/**
 * Solves two rigid rows at once with the inverse of their 2x2 effective
 * mass matrix. Used for the two angular rows of a hinge and the two
 * perpendicular rows of a slider, which are strongly coupled.
 */
export function solveRowPair(r0: ConstraintRow, r1: ConstraintRow, a: Body, b: Body): void {
  const k00 = crossMass(r0, r0, a, b), k01 = crossMass(r0, r1, a, b), k11 = crossMass(r1, r1, a, b);
  const det = k00 * k11 - k01 * k01;
  if (!(Math.abs(det) > 1e-12 * (k00 * k11 + 1e-300))) {
    r0.solve(a, b);
    r1.solve(a, b);
    return;
  }
  const c0 = r0.jv(a, b) + r0.bias, c1 = r1.jv(a, b) + r1.bias;
  const inv = 1 / det;
  const l0 = -(k11 * c0 - k01 * c1) * inv;
  const l1 = -(k00 * c1 - k01 * c0) * inv;
  r0.impulse += l0;
  r1.impulse += l1;
  r0.apply(a, b, l0);
  r1.apply(a, b, l1);
}

let nextJointId = 1;

/**
 * Base class for joints. A joint is a set of constraint rows between two
 * bodies, rebuilt every step in `prepare` and solved together with contacts.
 */
export abstract class Joint {
  readonly id = nextJointId++;
  readonly bodyA: Body;
  readonly bodyB: Body;
  /** Let the two connected bodies collide with each other. Default false. */
  collideConnected = false;
  enabled = true;
  world: World | null = null;
  userData: unknown = undefined;
  protected readonly rows: ConstraintRow[] = [];
  protected readonly blocks: BlockConstraint[] = [];
  /** Active block count this step (blocks beyond it are skipped). */
  protected activeBlocks = 0;
  /** When set, rows 0 and 1 are rigid equalities solved together as a 2x2 block. */
  protected pairedRows = false;

  constructor(bodyA: Body, bodyB: Body) {
    if (bodyA === bodyB) throw new Error('a joint needs two different bodies');
    this.bodyA = bodyA;
    this.bodyB = bodyB;
  }

  protected addRows(n: number): void {
    for (let i = 0; i < n; i++) this.rows.push(new ConstraintRow());
  }

  protected addBlocks(n: number): void {
    for (let i = 0; i < n; i++) this.blocks.push(new BlockConstraint());
    this.activeBlocks = n;
  }

  /** Builds the rows for this step. */
  abstract prepare(dt: number, settings: SolverSettings): void;

  warmStart(): void {
    const a = this.bodyA, b = this.bodyB;
    for (let i = 0; i < this.activeBlocks; i++) this.blocks[i].warmStart(a, b);
    for (const r of this.rows) r.warmStart(a, b);
  }

  solveVelocity(): void {
    const a = this.bodyA, b = this.bodyB;
    // Hard block constraints first, then limits and motors.
    for (let i = 0; i < this.activeBlocks; i++) this.blocks[i].solve(a, b);
    const rows = this.rows;
    let k = 0;
    if (this.pairedRows && rows.length >= 2 && rows[0].active && rows[1].active) {
      solveRowPair(rows[0], rows[1], a, b);
      k = 2;
    }
    for (; k < rows.length; k++) rows[k].solve(a, b);
  }

  /** Accumulated impulses of all rows and blocks, for snapshots. */
  getImpulses(): number[] {
    const out = this.rows.map((r) => r.impulse);
    for (const bl of this.blocks) out.push(bl.impulse.x, bl.impulse.y, bl.impulse.z);
    return out;
  }

  setImpulses(values: number[]): void {
    let k = 0;
    for (const r of this.rows) r.impulse = values[k++] ?? 0;
    for (const bl of this.blocks) {
      bl.impulse.set(values[k] ?? 0, values[k + 1] ?? 0, values[k + 2] ?? 0);
      k += 3;
    }
  }

  /** Total impulse magnitude applied last step, a rough measure of joint load. */
  get appliedImpulse(): number {
    let s = 0;
    for (const r of this.rows) if (r.active) s += r.impulse * r.impulse;
    for (let i = 0; i < this.activeBlocks; i++) s += this.blocks[i].impulse.lengthSq();
    return Math.sqrt(s);
  }
}
