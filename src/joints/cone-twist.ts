import { Vec3 } from '../math/vec3.js';
import { Quat } from '../math/quat.js';
import type { Body } from '../dynamics/body.js';
import type { SolverSettings } from '../dynamics/settings.js';
import { Joint } from './joint.js';
import { AnchorPair, perpendicular, signedAngle, toLocalDir } from './frames.js';
import { WORLD_AXES, preparePointBlock } from './ball-socket.js';
import { limitRow } from './hinge.js';

export interface ConeTwistOptions {
  /** Pivot in world space at creation. */
  anchor: Vec3;
  /** Twist axis in world space at creation (for a limb: along the bone). */
  twistAxis: Vec3;
  /** Half angle of the swing cone in radians. */
  swingSpan: number;
  /** Twist range in radians about the twist axis. */
  twistLower?: number;
  twistUpper?: number;
  /** Friction torque (N m) that resists relative rotation. Helps ragdolls settle. */
  friction?: number;
}

const _tA = new Vec3();
const _tB = new Vec3();
const _n = new Vec3();
const _refA = new Vec3();
const _refB = new Vec3();
const _axis = new Vec3();
const _q = new Quat();

/**
 * Ball-socket with a cone limit on the swing of B's twist axis around A's,
 * a limit on the twist about that axis, and optional joint friction. This is
 * the usual joint for ragdoll shoulders, hips and necks.
 */
export class ConeTwistJoint extends Joint {
  readonly anchors = new AnchorPair();
  readonly twistA = new Vec3();
  readonly twistB = new Vec3();
  readonly refA = new Vec3();
  readonly refB = new Vec3();
  swingSpan: number;
  twistLower: number;
  twistUpper: number;
  friction: number;
  /** Current swing and twist angles (updated each step). */
  swing = 0;
  twist = 0;

  constructor(bodyA: Body, bodyB: Body, opts: ConeTwistOptions) {
    super(bodyA, bodyB);
    this.anchors.setWorld(bodyA, bodyB, opts.anchor);
    const axis = opts.twistAxis.clone().normalize();
    toLocalDir(bodyA, axis, this.twistA);
    toLocalDir(bodyB, axis, this.twistB);
    const ref = perpendicular(axis, new Vec3());
    toLocalDir(bodyA, ref, this.refA);
    toLocalDir(bodyB, ref, this.refB);
    this.swingSpan = opts.swingSpan;
    this.twistLower = opts.twistLower ?? -Math.PI;
    this.twistUpper = opts.twistUpper ?? Math.PI;
    this.friction = opts.friction ?? 0;
    // Point block; rows: swing, twist lower, twist upper, 3 friction.
    this.addBlocks(1);
    this.addRows(6);
  }

  prepare(dt: number, s: SolverSettings): void {
    const a = this.bodyA, b = this.bodyB;
    const invDt = 1 / dt;
    const beta = s.jointBaumgarte;
    const rows = this.rows;
    this.anchors.update(a, b);
    preparePointBlock(a, b, this.blocks[0], this.anchors, beta, invDt);

    a.rotation.rotate(this.twistA, _tA);
    b.rotation.rotate(this.twistB, _tB);
    // Swing: angle between the twist axes.
    const cos = Math.max(-1, Math.min(1, _tA.dot(_tB)));
    this.swing = Math.acos(cos);
    _n.crossVectors(_tA, _tB);
    const sinLen = _n.length();
    if (sinLen > 1e-6 && this.swingSpan < Math.PI) {
      _n.scale(1 / sinLen);
      // Rotating B about +n increases the swing; the limit keeps span - swing >= 0.
      _n.negate();
      rows[0].setAngular(_n);
      limitRow(rows[0], a, b, this.swingSpan - this.swing, beta, invDt);
    } else {
      rows[0].disable();
    }
    // Twist: remove the swing from B's reference, then measure about A's axis.
    _q.setFromUnitVectors(_tB, _tA);
    b.rotation.rotate(this.refB, _refB);
    _q.rotate(_refB, _refB);
    a.rotation.rotate(this.refA, _refA);
    this.twist = signedAngle(_refA, _refB, _tA);
    _axis.addVectors(_tA, _tB);
    if (_axis.lengthSq() < 1e-12) _axis.copy(_tA);
    _axis.normalize();
    if (this.twistLower > -Math.PI || this.twistUpper < Math.PI) {
      rows[1].setAngular(_axis);
      limitRow(rows[1], a, b, this.twist - this.twistLower, beta, invDt);
      _n.copy(_axis).negate();
      rows[2].setAngular(_n);
      limitRow(rows[2], a, b, this.twistUpper - this.twist, beta, invDt);
    } else {
      rows[1].disable();
      rows[2].disable();
    }
    // Joint friction: bounded rows that resist relative angular velocity.
    for (let i = 0; i < 3; i++) {
      const r = rows[3 + i];
      if (this.friction > 0) {
        r.setAngular(WORLD_AXES[i]);
        r.gamma = 0;
        r.bias = 0;
              r.lower = -this.friction * dt;
        r.upper = this.friction * dt;
        r.finalize(a, b);
      } else {
        r.disable();
      }
    }
  }
}
