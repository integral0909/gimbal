import { Vec3 } from '../math/vec3.js';
import { Body, BodyType } from '../dynamics/body.js';
import type { SolverSettings } from '../dynamics/settings.js';
import { SphereShape } from '../shapes/sphere.js';
import { Joint } from './joint.js';

export interface DragOptions {
  /** Point on the body (world space) that gets pulled. */
  grabPoint: Vec3;
  /** Spring frequency in Hz. */
  frequency?: number;
  dampingRatio?: number;
  /** Maximum pulling force in newtons. Default: 1000 times the body mass. */
  maxForce?: number;
}

const _pA = new Vec3();
const _rA = new Vec3();
const _zero = new Vec3();
const _c = new Vec3();

/** A static body that is not part of any world, used as the fixed side of a drag joint. */
function makeAnchorBody(): Body {
  return new Body({ shape: new SphereShape(0.01), type: BodyType.Static });
}

/**
 * Pulls a point of a body toward a target with a soft spring (mouse picking).
 * Body B is an internal static body; call `setTarget` every frame.
 */
export class DragJoint extends Joint {
  readonly localPoint = new Vec3();
  readonly target = new Vec3();
  frequency: number;
  dampingRatio: number;
  maxForce: number;

  constructor(body: Body, opts: DragOptions) {
    super(body, makeAnchorBody());
    this.collideConnected = true;
    body.worldToLocal(opts.grabPoint, this.localPoint);
    this.target.copy(opts.grabPoint);
    this.frequency = opts.frequency ?? 5;
    this.dampingRatio = opts.dampingRatio ?? 0.9;
    this.maxForce = opts.maxForce ?? 1000 * body.mass;
    this.addBlocks(1);
  }

  setTarget(p: Vec3): void {
    this.target.copy(p);
    this.bodyA.wakeUp();
  }

  /** The grabbed point in world space. */
  getGrabPoint(out: Vec3): Vec3 {
    return this.bodyA.localToWorld(this.localPoint, out);
  }

  prepare(dt: number, _s: SolverSettings): void {
    const a = this.bodyA, b = this.bodyB;
    a.localToWorld(this.localPoint, _pA);
    _rA.subVectors(_pA, a.worldCenter);
    _c.subVectors(this.target, _pA);
    this.blocks[0].prepareSoftPoint(a, b, _rA, _zero, _c, this.frequency, this.dampingRatio, dt, this.maxForce * dt);
  }
}
