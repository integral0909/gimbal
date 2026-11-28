import { Vec3 } from '../math/vec3.js';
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

  /** Makes the row rigid with Baumgarte correction of the position error C. */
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

  constructor(bodyA: Body, bodyB: Body) {
    if (bodyA === bodyB) throw new Error('a joint needs two different bodies');
    this.bodyA = bodyA;
    this.bodyB = bodyB;
  }

  protected addRows(n: number): void {
    for (let i = 0; i < n; i++) this.rows.push(new ConstraintRow());
  }

  /** Builds the rows for this step. */
  abstract prepare(dt: number, settings: SolverSettings): void;

  warmStart(): void {
    for (const r of this.rows) r.warmStart(this.bodyA, this.bodyB);
  }

  solveVelocity(): void {
    for (const r of this.rows) r.solve(this.bodyA, this.bodyB);
  }

  /** Accumulated impulses of all rows, for snapshots. */
  getImpulses(): number[] {
    return this.rows.map((r) => r.impulse);
  }

  setImpulses(values: number[]): void {
    for (let i = 0; i < this.rows.length && i < values.length; i++) this.rows[i].impulse = values[i];
  }

  /** Total impulse magnitude applied last step, a rough measure of joint load. */
  get appliedImpulse(): number {
    let s = 0;
    for (const r of this.rows) if (r.active) s += r.impulse * r.impulse;
    return Math.sqrt(s);
  }
}
