import { Vec3 } from '../math/vec3.js';
import type { AABB } from '../math/aabb.js';
import type { Transform } from '../math/transform.js';
import { ConvexShape, LocalRayHit, MassProperties, ShapeType, SupportFeature } from './shape.js';
import { raySphere } from './sphere.js';

/**
 * Below this |cos| between the axis and a direction, the whole core segment is
 * used as the contact feature. The clipper drops the end that is farther
 * than the contact margin, so tilted capsules still get one point, while
 * fast or nearly flat ones get both ends (which also stops them from
 * spinning through a wall).
 */
const SEGMENT_FEATURE_TOLERANCE = 0.7;

/**
 * Capsule along the local Y axis: a segment from (0, -halfHeight, 0) to
 * (0, halfHeight, 0) swept by a sphere of `radius`. Total height is
 * 2 * (halfHeight + radius).
 */
export class CapsuleShape extends ConvexShape {
  readonly type = ShapeType.Capsule;
  readonly radius: number;
  readonly halfHeight: number;

  constructor(radius: number, halfHeight: number) {
    super();
    if (!(radius > 0) || !(halfHeight >= 0)) throw new Error('invalid capsule dimensions');
    this.radius = radius;
    this.halfHeight = halfHeight;
  }

  supportCore(dir: Vec3, out: Vec3): Vec3 {
    return out.set(0, dir.y >= 0 ? this.halfHeight : -this.halfHeight, 0);
  }

  supportFeature(dir: Vec3, out: SupportFeature): void {
    out.reset();
    const l = dir.length();
    const ny = l > 0 ? dir.y / l : 1;
    if (Math.abs(ny) < SEGMENT_FEATURE_TOLERANCE && this.halfHeight > 0) {
      out.push(0, -this.halfHeight, 0);
      out.push(0, this.halfHeight, 0);
      out.id = 0;
    } else {
      out.push(0, ny >= 0 ? this.halfHeight : -this.halfHeight, 0);
      out.id = ny >= 0 ? 1 : 2;
    }
  }

  computeLocalBounds(out: AABB): AABB {
    const r = this.radius;
    const h = this.halfHeight + r;
    return out.setValues(-r, -h, -r, r, h, r);
  }

  override computeBounds(t: Transform, out: AABB): AABB {
    // Bounds of the two end spheres.
    const q = t.rotation;
    // Rotated Y axis times half height.
    const ax = 2 * (q.x * q.y - q.w * q.z) * this.halfHeight;
    const ay = (1 - 2 * (q.x * q.x + q.z * q.z)) * this.halfHeight;
    const az = 2 * (q.y * q.z + q.w * q.x) * this.halfHeight;
    const r = this.radius;
    const p = t.position;
    const ex = Math.abs(ax) + r, ey = Math.abs(ay) + r, ez = Math.abs(az) + r;
    return out.setValues(p.x - ex, p.y - ey, p.z - ez, p.x + ex, p.y + ey, p.z + ez);
  }

  volume(): number {
    const r = this.radius;
    return Math.PI * r * r * (2 * this.halfHeight) + (4 / 3) * Math.PI * r * r * r;
  }

  computeMassProperties(density: number, out = new MassProperties()): MassProperties {
    const r = this.radius;
    const h = this.halfHeight;
    const r2 = r * r;
    const mc = density * Math.PI * r2 * 2 * h; // cylinder part
    const ms = density * (4 / 3) * Math.PI * r2 * r; // both hemispheres
    const iy = mc * r2 * 0.5 + ms * 0.4 * r2;
    const ix = mc * (r2 / 4 + (h * h) / 3) + ms * (0.4 * r2 + h * h + 0.75 * h * r);
    out.mass = mc + ms;
    out.center.setZero();
    out.inertia.setDiagonal(ix, iy, ix);
    return out;
  }

  raycastLocal(origin: Vec3, dir: Vec3, maxT: number, hit: LocalRayHit): boolean {
    const t = rayCapsule(origin, dir, this.halfHeight, this.radius);
    if (t < 0 || t > maxT) return false;
    hit.t = t;
    hit.subShape = 0;
    const px = origin.x + dir.x * t, py = origin.y + dir.y * t, pz = origin.z + dir.z * t;
    const cy = Math.max(-this.halfHeight, Math.min(this.halfHeight, py));
    hit.normal.set(px, py - cy, pz).normalize();
    if (hit.normal.lengthSq() === 0) hit.normal.copy(dir).normalize().negate();
    return true;
  }

  boundingRadius(): number {
    return this.halfHeight + this.radius;
  }
}

/** Ray against a Y-axis capsule centered on the origin. Returns t or -1. */
export function rayCapsule(origin: Vec3, dir: Vec3, halfHeight: number, r: number): number {
  // Inside test.
  const cy = Math.max(-halfHeight, Math.min(halfHeight, origin.y));
  const dx0 = origin.x, dy0 = origin.y - cy, dz0 = origin.z;
  if (dx0 * dx0 + dy0 * dy0 + dz0 * dz0 <= r * r) return 0;
  let best = -1;
  // Infinite cylinder x^2 + z^2 = r^2.
  const a = dir.x * dir.x + dir.z * dir.z;
  if (a > 1e-300) {
    const b = origin.x * dir.x + origin.z * dir.z;
    const c = origin.x * origin.x + origin.z * origin.z - r * r;
    const disc = b * b - a * c;
    if (disc >= 0) {
      const t = (-b - Math.sqrt(disc)) / a;
      if (t >= 0) {
        const y = origin.y + dir.y * t;
        if (y >= -halfHeight && y <= halfHeight) best = t;
      }
    }
  }
  const t1 = raySphere(origin, dir, 0, halfHeight, 0, r);
  if (t1 >= 0 && (best < 0 || t1 < best)) best = t1;
  const t2 = raySphere(origin, dir, 0, -halfHeight, 0, r);
  if (t2 >= 0 && (best < 0 || t2 < best)) best = t2;
  return best;
}
