import { Vec3 } from '../math/vec3.js';
import type { Body } from '../dynamics/body.js';
import type { SolverSettings } from '../dynamics/settings.js';
import { Joint } from './joint.js';
import { AnchorPair } from './frames.js';
import { limitRow } from './hinge.js';

export interface DistanceOptions {
  /** Anchor on A in world space at creation. */
  anchorA: Vec3;
  /** Anchor on B in world space at creation. */
  anchorB: Vec3;
  /** Rest length. Defaults to the current distance. */
  length?: number;
  /** Lower and upper length limits (rope-like behavior when the spring is off). */
  minLength?: number;
  maxLength?: number;
  /** Spring frequency in Hz. 0 means a rigid rod (or rope, with limits). */
  frequency?: number;
  /** Spring damping ratio (1 = critical). */
  dampingRatio?: number;
}

const _u = new Vec3();
const _neg = new Vec3();

/**
 * Keeps the distance between two anchors at a rest length, either rigidly
 * or as a damped spring, with optional min/max limits.
 */
export class DistanceJoint extends Joint {
  readonly anchors = new AnchorPair();
  length: number;
  minLength: number;
  maxLength: number;
  frequency: number;
  dampingRatio: number;
  /** Current distance (updated each step). */
  currentLength = 0;

  constructor(bodyA: Body, bodyB: Body, opts: DistanceOptions) {
    super(bodyA, bodyB);
    this.anchors.setWorldPair(bodyA, bodyB, opts.anchorA, opts.anchorB);
    const len = opts.anchorA.distanceTo(opts.anchorB);
    this.length = opts.length ?? len;
    this.minLength = opts.minLength ?? 0;
    this.maxLength = opts.maxLength ?? Infinity;
    this.frequency = opts.frequency ?? 0;
    this.dampingRatio = opts.dampingRatio ?? 0.7;
    // main row, min limit, max limit
    this.addRows(3);
  }

  prepare(dt: number, s: SolverSettings): void {
    const a = this.bodyA, b = this.bodyB;
    const invDt = 1 / dt;
    const an = this.anchors;
    an.update(a, b);
    const len = an.d.length();
    this.currentLength = len;
    if (len > 1e-9) _u.copy(an.d).scale(1 / len);
    else _u.set(0, 1, 0);
    const rows = this.rows;
    const hasLimits = this.minLength > 0 || this.maxLength < Infinity;
    if (this.frequency > 0) {
      rows[0].setLinear(_u, an.rA, an.rB).soft(len - this.length, this.frequency, this.dampingRatio, dt, a, b);
      rows[0].finalize(a, b);
    } else if (!hasLimits) {
      rows[0].setLinear(_u, an.rA, an.rB).rigid(len - this.length, s.jointBaumgarte, invDt);
      rows[0].finalize(a, b);
    } else {
      rows[0].disable();
    }
    if (hasLimits) {
      rows[1].setLinear(_u, an.rA, an.rB);
      limitRow(rows[1], a, b, len - this.minLength, s.jointBaumgarte, invDt);
      _neg.copy(_u).negate();
      rows[2].setLinear(_neg, an.rA, an.rB);
      limitRow(rows[2], a, b, this.maxLength - len, s.jointBaumgarte, invDt);
    } else {
      rows[1].disable();
      rows[2].disable();
    }
  }
}
