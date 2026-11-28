import { Vec3 } from '../math/vec3.js';
import { Transform } from '../math/transform.js';
import type { ConvexShape } from '../shapes/shape.js';

/** Something with a world-space support function, the input to GJK and EPA. */
export interface SupportFunction {
  support(dir: Vec3, out: Vec3): Vec3;
  /** Any point inside the shape, used to pick an initial search direction. */
  center(out: Vec3): Vec3;
}

/**
 * A convex shape placed in the world by a transform. With `core` set, the
 * support function ignores the shape radius (GJK then works on the cores and
 * the radii are added afterwards, which is cheaper and more robust for
 * spheres and capsules).
 */
export class TransformedConvex implements SupportFunction {
  shape!: ConvexShape;
  readonly transform = new Transform();
  core = true;
  private readonly _d = new Vec3();

  set(shape: ConvexShape, t: Transform, core = true): this {
    this.shape = shape;
    this.transform.copy(t);
    this.core = core;
    return this;
  }

  support(dir: Vec3, out: Vec3): Vec3 {
    const ld = this.transform.applyInverseDirection(dir, this._d);
    if (this.core) this.shape.supportCore(ld, out);
    else this.shape.support(ld, out);
    return this.transform.applyPoint(out, out);
  }

  center(out: Vec3): Vec3 {
    return out.copy(this.transform.position);
  }

  /** Radius that GJK did not include. */
  get skippedRadius(): number {
    return this.core ? this.shape.radius : 0;
  }
}

/** A single point (used for point queries). */
export class PointSupport implements SupportFunction {
  readonly point = new Vec3();

  support(_dir: Vec3, out: Vec3): Vec3 {
    return out.copy(this.point);
  }

  center(out: Vec3): Vec3 {
    return out.copy(this.point);
  }
}
