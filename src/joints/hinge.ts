import { Vec3 } from '../math/vec3.js';
import type { Body } from '../dynamics/body.js';
import type { SolverSettings } from '../dynamics/settings.js';
import { ConstraintRow, Joint } from './joint.js';
import { AnchorPair, perpendicular, signedAngle, toLocalDir } from './frames.js';
import { preparePointBlock } from './ball-socket.js';

export interface HingeOptions {
  /** Pivot in world space at creation. */
  anchor: Vec3;
  /** Hinge axis in world space at creation (normalized internally). */
  axis: Vec3;
  /** Angle limits in radians, relative to the pose at creation. */
  lowerLimit?: number;
  upperLimit?: number;
  enableLimit?: boolean;
  /** Target relative angular speed (rad/s) about the axis. */
  motorSpeed?: number;
  /** Maximum motor torque (N m). The motor is off when this is 0. */
  maxMotorTorque?: number;
}

/** How far inside a limit the limit row turns on (radians or meters). */
export const LIMIT_SLACK = 0.1;

/**
 * Sets a one-sided limit row: keeps c >= 0 where c grows along +J. Rows
 * within LIMIT_SLACK of the limit become speculative so the limit is reached
 * without overshoot.
 */
export function limitRow(r: ConstraintRow, a: Body, b: Body, c: number, beta: number, invDt: number): void {
  if (c > LIMIT_SLACK) {
    r.disable();
    return;
  }
  r.gamma = 0;
  r.bias = c > 0 ? c * invDt : beta * c * invDt;
  r.lower = 0;
  r.upper = Infinity;
  r.finalize(a, b);
}

/** Sets a motor row: drives J v to `speed` with at most `maxImpulse`. */
export function motorRow(r: ConstraintRow, a: Body, b: Body, speed: number, maxImpulse: number): void {
  if (!(maxImpulse > 0)) {
    r.disable();
    return;
  }
  r.gamma = 0;
  r.bias = -speed;
  r.lower = -maxImpulse;
  r.upper = maxImpulse;
  r.finalize(a, b);
}

const _a1 = new Vec3();
const _a2 = new Vec3();
const _b1 = new Vec3();
const _c1 = new Vec3();
const _t = new Vec3();
const _refA = new Vec3();
const _refB = new Vec3();

/**
 * Revolute joint: the bodies share a pivot and may only rotate about one
 * axis relative to each other. Optional angle limits and a motor.
 */
export class HingeJoint extends Joint {
  readonly anchors = new AnchorPair();
  readonly axisA = new Vec3();
  readonly axisB = new Vec3();
  /** Reference directions perpendicular to the axis, used to measure the angle. */
  readonly refA = new Vec3();
  readonly refB = new Vec3();
  lowerLimit: number;
  upperLimit: number;
  enableLimit: boolean;
  motorSpeed: number;
  maxMotorTorque: number;
  /** Current hinge angle (updated each step). */
  angle = 0;

  constructor(bodyA: Body, bodyB: Body, opts: HingeOptions) {
    super(bodyA, bodyB);
    this.anchors.setWorld(bodyA, bodyB, opts.anchor);
    const axis = opts.axis.clone().normalize();
    toLocalDir(bodyA, axis, this.axisA);
    toLocalDir(bodyB, axis, this.axisB);
    const ref = perpendicular(axis, new Vec3());
    toLocalDir(bodyA, ref, this.refA);
    toLocalDir(bodyB, ref, this.refB);
    this.lowerLimit = opts.lowerLimit ?? -Math.PI;
    this.upperLimit = opts.upperLimit ?? Math.PI;
    this.enableLimit = opts.enableLimit ?? (opts.lowerLimit !== undefined || opts.upperLimit !== undefined);
    this.motorSpeed = opts.motorSpeed ?? 0;
    this.maxMotorTorque = opts.maxMotorTorque ?? 0;
    // Point block; rows: 2 angular, lower limit, upper limit, motor.
    this.addBlocks(1);
    this.addRows(5);
    this.pairedRows = true;
  }

  /** Current angle of B relative to A about the axis. */
  computeAngle(): number {
    const a = this.bodyA, b = this.bodyB;
    a.rotation.rotate(this.axisA, _a1);
    a.rotation.rotate(this.refA, _refA);
    b.rotation.rotate(this.refB, _refB);
    return signedAngle(_refA, _refB, _a1);
  }

  prepare(dt: number, s: SolverSettings): void {
    const a = this.bodyA, b = this.bodyB;
    const invDt = 1 / dt;
    const beta = s.jointBaumgarte;
    const rows = this.rows;
    this.anchors.update(a, b);
    preparePointBlock(a, b, this.blocks[0], this.anchors, beta, invDt);
    // Keep the axes aligned: a2 must stay perpendicular to b1 and c1.
    a.rotation.rotate(this.axisA, _a1);
    b.rotation.rotate(this.axisB, _a2);
    Vec3.computeBasis(_a1, _b1, _c1);
    const r3 = rows[0], r4 = rows[1];
    _t.crossVectors(_a2, _b1);
    r3.setAngular(_t).rigid(_b1.dot(_a2), beta, invDt);
    r3.finalize(a, b);
    _t.crossVectors(_a2, _c1);
    r4.setAngular(_t).rigid(_c1.dot(_a2), beta, invDt);
    r4.finalize(a, b);
    // Limits and motor about the axis.
    this.angle = this.computeAngle();
    if (this.enableLimit) {
      rows[2].setAngular(_a1);
      limitRow(rows[2], a, b, this.angle - this.lowerLimit, beta, invDt);
      _t.copy(_a1).negate();
      rows[3].setAngular(_t);
      limitRow(rows[3], a, b, this.upperLimit - this.angle, beta, invDt);
    } else {
      rows[2].disable();
      rows[3].disable();
    }
    rows[4].setAngular(_a1);
    motorRow(rows[4], a, b, this.motorSpeed, this.maxMotorTorque * dt);
  }

  setMotor(speed: number, maxTorque: number): void {
    this.motorSpeed = speed;
    this.maxMotorTorque = maxTorque;
    this.bodyA.wakeUp();
    this.bodyB.wakeUp();
  }
}
