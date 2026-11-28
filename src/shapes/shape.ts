import { Vec3 } from '../math/vec3.js';
import { Mat3 } from '../math/mat3.js';
import { AABB } from '../math/aabb.js';
import type { Transform } from '../math/transform.js';

export enum ShapeType {
  Sphere = 0,
  Box = 1,
  Capsule = 2,
  Cylinder = 3,
  ConvexHull = 4,
  Triangle = 5,
  Compound = 6,
  TriangleMesh = 7,
  Heightfield = 8,
}

/** Mass, center of mass (in shape space) and inertia tensor about the center of mass. */
export class MassProperties {
  mass = 0;
  readonly center = new Vec3();
  readonly inertia = new Mat3().setZero();

  copy(m: MassProperties): this {
    this.mass = m.mass;
    this.center.copy(m.center);
    this.inertia.copy(m.inertia);
    return this;
  }
}

/** Result of a ray test in the shape's local space. */
export class LocalRayHit {
  /** Distance along the (not necessarily unit) direction, in units of the direction length. */
  t = 0;
  readonly normal = new Vec3();
  /** Child index, triangle index, or 0 for simple shapes. */
  subShape = 0;
}

/**
 * The feature of a convex core shape that best faces a direction: a polygon
 * (3 or more points), a segment (2 points) or a single point. Points are in
 * shape-local space. `id` identifies the feature so contact points can be
 * matched across frames.
 */
export class SupportFeature {
  readonly points: Vec3[] = [];
  count = 0;
  id = 0;

  reset(): void {
    this.count = 0;
    this.id = 0;
  }

  push(x: number, y: number, z: number): void {
    if (this.count === this.points.length) this.points.push(new Vec3());
    this.points[this.count++].set(x, y, z);
  }

  pushVec(v: Vec3): void {
    this.push(v.x, v.y, v.z);
  }
}

let nextShapeId = 1;

/** Base class for every collision shape. Shapes are immutable after creation. */
export abstract class Shape {
  abstract readonly type: ShapeType;
  /** Unique id, handy as a cache key in renderers. */
  readonly id = nextShapeId++;

  /** Bounds in the shape's own space. */
  abstract computeLocalBounds(out: AABB): AABB;

  /** World bounds for a given transform. Shapes can override this with a tighter fit. */
  computeBounds(t: Transform, out: AABB): AABB {
    this.computeLocalBounds(out);
    return out.transformed(t, out);
  }

  /** Mass properties for a uniform density. Static-only shapes return zero mass. */
  abstract computeMassProperties(density: number, out?: MassProperties): MassProperties;

  /** Volume of the shape (0 for shapes that have none, such as meshes). */
  abstract volume(): number;

  /**
   * Ray test in local space for origin + t * dir with t in [0, maxT].
   * Returns true on a hit and fills `hit` with the first hit.
   */
  abstract raycastLocal(origin: Vec3, dir: Vec3, maxT: number, hit: LocalRayHit): boolean;

  /** Radius of a sphere around the local origin that contains the shape. */
  abstract boundingRadius(): number;

  /** True for shapes that can be handled by GJK directly. */
  get isConvex(): boolean {
    return false;
  }

  /** Static-only shapes (meshes, heightfields) cannot be given to dynamic bodies. */
  get isStaticOnly(): boolean {
    return false;
  }
}

/**
 * A convex shape described by a "core" and a radius. The full shape is the
 * core swept by a sphere of that radius: a sphere is a point core, a capsule
 * is a segment core, and boxes, hulls and cylinders have radius 0.
 */
export abstract class ConvexShape extends Shape {
  /** Radius added around the core. */
  abstract readonly radius: number;

  override get isConvex(): boolean {
    return true;
  }

  /** Farthest point of the core in direction dir (local space). dir need not be unit length. */
  abstract supportCore(dir: Vec3, out: Vec3): Vec3;

  /** Farthest point of the full shape in direction dir. */
  support(dir: Vec3, out: Vec3): Vec3 {
    this.supportCore(dir, out);
    if (this.radius > 0) {
      const l = dir.length();
      if (l > 0) out.addScaled(dir, this.radius / l);
    }
    return out;
  }

  /** Core feature that best faces the unit direction dir. */
  abstract supportFeature(dir: Vec3, out: SupportFeature): void;
}

/** Inertia helper: sets a diagonal tensor. */
export function diagonalInertia(out: MassProperties, ix: number, iy: number, iz: number): void {
  out.inertia.setDiagonal(ix, iy, iz);
}
