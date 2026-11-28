import { Vec3 } from '../math/vec3.js';
import type { Body } from '../dynamics/body.js';
import type { SolverSettings } from '../dynamics/settings.js';
import { BlockConstraint, Joint } from './joint.js';
import { AnchorPair } from './frames.js';

export const WORLD_AXES: ReadonlyArray<Vec3> = [new Vec3(1, 0, 0), new Vec3(0, 1, 0), new Vec3(0, 0, 1)];

/** Sets up a block that keeps the two anchors together. */
export function preparePointBlock(a: Body, b: Body, block: BlockConstraint, an: AnchorPair, beta: number, invDt: number): void {
  block.preparePoint(a, b, an.rA, an.rB, an.d, beta, invDt);
}

/** Keeps one point of each body together; rotation is free. */
export class BallSocketJoint extends Joint {
  readonly anchors = new AnchorPair();

  /** `anchor` is the shared point in world space at creation time. */
  constructor(bodyA: Body, bodyB: Body, anchor: Vec3) {
    super(bodyA, bodyB);
    this.anchors.setWorld(bodyA, bodyB, anchor);
    this.addBlocks(1);
  }

  prepare(dt: number, s: SolverSettings): void {
    this.anchors.update(this.bodyA, this.bodyB);
    preparePointBlock(this.bodyA, this.bodyB, this.blocks[0], this.anchors, s.jointBaumgarte, 1 / dt);
  }
}
