import { Vec3 } from '../math/vec3.js';
import { Quat } from '../math/quat.js';
import type { Body } from '../dynamics/body.js';
import type { SolverSettings } from '../dynamics/settings.js';
import { Joint } from './joint.js';
import { AnchorPair, rotationError, toLocalDir } from './frames.js';
import { limitRow, motorRow } from './hinge.js';

export interface SliderOptions {
  /** A point on the slide line in world space at creation. */
  anchor: Vec3;
  /** Slide direction in world space at creation. */
  axis: Vec3;
  /** Translation limits along the axis (meters), relative to the pose at creation. */
  lowerLimit?: number;
  upperLimit?: number;
  enableLimit?: boolean;
  /** Target relative speed along the axis (m/s). */
  motorSpeed?: number;
  /** Maximum motor force (N). The motor is off when this is 0. */
  maxMotorForce?: number;
}

const _axis = new Vec3();
const _t1 = new Vec3();
const _t2 = new Vec3();
const _arm = new Vec3();
const _err = new Vec3();
const _neg = new Vec3();

/**
 * Prismatic joint: B may only translate along one axis fixed in A, with no
 * relative rotation. Optional translation limits and a motor.
 */
export class SliderJoint extends Joint {
  readonly anchors = new AnchorPair();
  readonly axisA = new Vec3();
  /** Relative rotation at creation: qB = qA * relRotation. */
  readonly relRotation = new Quat();
  lowerLimit: number;
  upperLimit: number;
  enableLimit: boolean;
  motorSpeed: number;
  maxMotorForce: number;
  /** Current translation along the axis (updated each step). */
  translation = 0;

  constructor(bodyA: Body, bodyB: Body, opts: SliderOptions) {
    super(bodyA, bodyB);
    this.anchors.setWorld(bodyA, bodyB, opts.anchor);
    toLocalDir(bodyA, opts.axis.clone().normalize(), this.axisA);
    this.relRotation.conjugateMultiply(bodyA.rotation, bodyB.rotation);
    this.lowerLimit = opts.lowerLimit ?? -Infinity;
    this.upperLimit = opts.upperLimit ?? Infinity;
    this.enableLimit = opts.enableLimit ?? (opts.lowerLimit !== undefined || opts.upperLimit !== undefined);
    this.motorSpeed = opts.motorSpeed ?? 0;
    this.maxMotorForce = opts.maxMotorForce ?? 0;
    // Angular lock block; rows: 2 perpendicular, lower, upper, motor.
    this.addBlocks(1);
    this.addRows(5);
    this.pairedRows = true;
  }

  prepare(dt: number, s: SolverSettings): void {
    const a = this.bodyA, b = this.bodyB;
    const invDt = 1 / dt;
    const beta = s.jointBaumgarte;
    const rows = this.rows;
    const an = this.anchors;
    an.update(a, b);
    a.rotation.rotate(this.axisA, _axis);
    Vec3.computeBasis(_axis, _t1, _t2);
    // Lever arm for A includes the separation d, because the axis is fixed in A.
    _arm.addVectors(an.rA, an.d);
    rows[0].setLinear(_t1, _arm, an.rB).rigid(an.d.dot(_t1), beta, invDt);
    rows[0].finalize(a, b);
    rows[1].setLinear(_t2, _arm, an.rB).rigid(an.d.dot(_t2), beta, invDt);
    rows[1].finalize(a, b);
    rotationError(a.rotation, b.rotation, this.relRotation, _err);
    this.blocks[0].prepareAngular(a, b, _err, beta, invDt);
    this.translation = an.d.dot(_axis);
    if (this.enableLimit) {
      rows[2].setLinear(_axis, _arm, an.rB);
      limitRow(rows[2], a, b, this.translation - this.lowerLimit, beta, invDt);
      _neg.copy(_axis).negate();
      rows[3].setLinear(_neg, _arm, an.rB);
      limitRow(rows[3], a, b, this.upperLimit - this.translation, beta, invDt);
    } else {
      rows[2].disable();
      rows[3].disable();
    }
    rows[4].setLinear(_axis, _arm, an.rB);
    motorRow(rows[4], a, b, this.motorSpeed, this.maxMotorForce * dt);
  }

  setMotor(speed: number, maxForce: number): void {
    this.motorSpeed = speed;
    this.maxMotorForce = maxForce;
    this.bodyA.wakeUp();
    this.bodyB.wakeUp();
  }
}
