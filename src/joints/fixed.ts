import { Vec3 } from '../math/vec3.js';
import { Quat } from '../math/quat.js';
import type { Body } from '../dynamics/body.js';
import type { SolverSettings } from '../dynamics/settings.js';
import { Joint } from './joint.js';
import { AnchorPair, rotationError } from './frames.js';
import { preparePointBlock } from './ball-socket.js';

const _err = new Vec3();

/** Welds two bodies together in their relative pose at creation. */
export class FixedJoint extends Joint {
  readonly anchors = new AnchorPair();
  readonly relRotation = new Quat();

  /** `anchor` (world) is where the weld is; defaults to the midpoint of the two centers. */
  constructor(bodyA: Body, bodyB: Body, anchor?: Vec3) {
    super(bodyA, bodyB);
    const p = anchor ?? Vec3.lerp(bodyA.worldCenter, bodyB.worldCenter, 0.5);
    this.anchors.setWorld(bodyA, bodyB, p);
    this.relRotation.conjugateMultiply(bodyA.rotation, bodyB.rotation);
    this.addBlocks(2);
  }

  prepare(dt: number, s: SolverSettings): void {
    const a = this.bodyA, b = this.bodyB;
    const invDt = 1 / dt;
    this.anchors.update(a, b);
    preparePointBlock(a, b, this.blocks[0], this.anchors, s.jointBaumgarte, invDt);
    rotationError(a.rotation, b.rotation, this.relRotation, _err);
    this.blocks[1].prepareAngular(a, b, _err, s.jointBaumgarte, invDt);
  }
}
