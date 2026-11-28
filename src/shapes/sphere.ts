import { Vec3 } from '../math/vec3.js';
import type { AABB } from '../math/aabb.js';
import type { Transform } from '../math/transform.js';
import { ConvexShape, LocalRayHit, MassProperties, ShapeType, SupportFeature } from './shape.js';

/** Sphere centered on the local origin. Its core is a single point. */
export class SphereShape extends ConvexShape {
  readonly type = ShapeType.Sphere;
  readonly radius: number;

  constructor(radius: number) {
    super();
    if (!(radius > 0)) throw new Error('sphere radius must be positive');
    this.radius = radius;
  }

  supportCore(_dir: Vec3, out: Vec3): Vec3 {
    return out.setZero();
  }

  supportFeature(_dir: Vec3, out: SupportFeature): void {
    out.reset();
    out.push(0, 0, 0);
  }

  computeLocalBounds(out: AABB): AABB {
    const r = this.radius;
    return out.setValues(-r, -r, -r, r, r, r);
  }

  override computeBounds(t: Transform, out: AABB): AABB {
    const r = this.radius;
    const p = t.position;
    return out.setValues(p.x - r, p.y - r, p.z - r, p.x + r, p.y + r, p.z + r);
  }

  volume(): number {
    return (4 / 3) * Math.PI * this.radius ** 3;
  }

  computeMassProperties(density: number, out = new MassProperties()): MassProperties {
    const m = density * this.volume();
    const i = 0.4 * m * this.radius * this.radius;
    out.mass = m;
    out.center.setZero();
    out.inertia.setDiagonal(i, i, i);
    return out;
  }

  raycastLocal(origin: Vec3, dir: Vec3, maxT: number, hit: LocalRayHit): boolean {
    const t = raySphere(origin, dir, 0, 0, 0, this.radius);
    if (t < 0 || t > maxT) return false;
    hit.t = t;
    hit.normal.addScaledVectors(origin, dir, t).normalize();
    hit.subShape = 0;
    return true;
  }

  boundingRadius(): number {
    return this.radius;
  }
}

/**
 * First t >= 0 where origin + t * dir meets the sphere (cx, cy, cz, r), or -1.
 * A ray that starts inside reports t = 0.
 */
export function raySphere(origin: Vec3, dir: Vec3, cx: number, cy: number, cz: number, r: number): number {
  const mx = origin.x - cx, my = origin.y - cy, mz = origin.z - cz;
  const a = dir.x * dir.x + dir.y * dir.y + dir.z * dir.z;
  const b = mx * dir.x + my * dir.y + mz * dir.z;
  const c = mx * mx + my * my + mz * mz - r * r;
  if (c <= 0) return 0;
  if (b > 0 || a === 0) return -1;
  const disc = b * b - a * c;
  if (disc < 0) return -1;
  return (-b - Math.sqrt(disc)) / a;
}
