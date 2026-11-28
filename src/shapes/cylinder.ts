import { Vec3 } from '../math/vec3.js';
import type { AABB } from '../math/aabb.js';
import type { Transform } from '../math/transform.js';
import { ConvexShape, LocalRayHit, MassProperties, ShapeType, SupportFeature } from './shape.js';

/** Number of points used to approximate a cap when building contact manifolds. */
const CAP_POINTS = 8;
/** |cos| above which a direction counts as facing a cap. */
const CAP_TOLERANCE = 0.97;
/** |cos| below which a direction counts as facing the side. */
const SIDE_TOLERANCE = 0.05;

/** Solid cylinder along the local Y axis, centered on the origin. */
export class CylinderShape extends ConvexShape {
  readonly type = ShapeType.Cylinder;
  readonly radius = 0;
  readonly cylinderRadius: number;
  readonly halfHeight: number;

  constructor(radius: number, halfHeight: number) {
    super();
    if (!(radius > 0) || !(halfHeight > 0)) throw new Error('invalid cylinder dimensions');
    this.cylinderRadius = radius;
    this.halfHeight = halfHeight;
  }

  supportCore(dir: Vec3, out: Vec3): Vec3 {
    const l = Math.sqrt(dir.x * dir.x + dir.z * dir.z);
    const y = dir.y >= 0 ? this.halfHeight : -this.halfHeight;
    if (l < 1e-12) return out.set(0, y, 0);
    const s = this.cylinderRadius / l;
    return out.set(dir.x * s, y, dir.z * s);
  }

  supportFeature(dir: Vec3, out: SupportFeature): void {
    out.reset();
    const l = dir.length();
    const ny = l > 0 ? dir.y / l : 1;
    const r = this.cylinderRadius;
    const h = this.halfHeight;
    if (Math.abs(ny) > CAP_TOLERANCE) {
      const y = ny > 0 ? h : -h;
      // Counter-clockwise seen from outside the cap.
      for (let i = 0; i < CAP_POINTS; i++) {
        const k = ny > 0 ? CAP_POINTS - i : i;
        const a = (k * 2 * Math.PI) / CAP_POINTS;
        out.push(Math.cos(a) * r, y, Math.sin(a) * r);
      }
      out.id = ny > 0 ? 1 : 2;
      return;
    }
    const lxz = Math.sqrt(dir.x * dir.x + dir.z * dir.z);
    if (Math.abs(ny) < SIDE_TOLERANCE && lxz > 0) {
      const x = (dir.x / lxz) * r, z = (dir.z / lxz) * r;
      out.push(x, -h, z);
      out.push(x, h, z);
      out.id = 3;
      return;
    }
    const p = this.supportCore(dir, new Vec3());
    out.pushVec(p);
    out.id = 0;
  }

  computeLocalBounds(out: AABB): AABB {
    const r = this.cylinderRadius;
    const h = this.halfHeight;
    return out.setValues(-r, -h, -r, r, h, r);
  }

  override computeBounds(t: Transform, out: AABB): AABB {
    const q = t.rotation;
    // World-space axis (rotated Y).
    const ax = 2 * (q.x * q.y - q.w * q.z);
    const ay = 1 - 2 * (q.x * q.x + q.z * q.z);
    const az = 2 * (q.y * q.z + q.w * q.x);
    const r = this.cylinderRadius;
    const h = this.halfHeight;
    // Disk extent along world axis i is r * sqrt(1 - a_i^2).
    const ex = Math.abs(ax) * h + r * Math.sqrt(Math.max(0, 1 - ax * ax));
    const ey = Math.abs(ay) * h + r * Math.sqrt(Math.max(0, 1 - ay * ay));
    const ez = Math.abs(az) * h + r * Math.sqrt(Math.max(0, 1 - az * az));
    const p = t.position;
    return out.setValues(p.x - ex, p.y - ey, p.z - ez, p.x + ex, p.y + ey, p.z + ez);
  }

  volume(): number {
    return Math.PI * this.cylinderRadius ** 2 * 2 * this.halfHeight;
  }

  computeMassProperties(density: number, out = new MassProperties()): MassProperties {
    const m = density * this.volume();
    const r2 = this.cylinderRadius ** 2;
    const h = this.halfHeight;
    const ix = m * (r2 / 4 + (h * h) / 3);
    out.mass = m;
    out.center.setZero();
    out.inertia.setDiagonal(ix, 0.5 * m * r2, ix);
    return out;
  }

  raycastLocal(origin: Vec3, dir: Vec3, maxT: number, hit: LocalRayHit): boolean {
    const r = this.cylinderRadius;
    const h = this.halfHeight;
    const inside = origin.y >= -h && origin.y <= h && origin.x * origin.x + origin.z * origin.z <= r * r;
    if (inside) {
      hit.t = 0;
      hit.normal.copy(dir).normalize().negate();
      hit.subShape = 0;
      return true;
    }
    let best = Infinity;
    // Side.
    const a = dir.x * dir.x + dir.z * dir.z;
    if (a > 1e-300) {
      const b = origin.x * dir.x + origin.z * dir.z;
      const c = origin.x * origin.x + origin.z * origin.z - r * r;
      const disc = b * b - a * c;
      if (disc >= 0) {
        const t = (-b - Math.sqrt(disc)) / a;
        if (t >= 0) {
          const y = origin.y + dir.y * t;
          if (y >= -h && y <= h) {
            best = t;
            hit.normal.set(origin.x + dir.x * t, 0, origin.z + dir.z * t).normalize();
          }
        }
      }
    }
    // Caps.
    if (Math.abs(dir.y) > 1e-300) {
      for (const cap of [h, -h]) {
        const t = (cap - origin.y) / dir.y;
        if (t >= 0 && t < best) {
          const x = origin.x + dir.x * t, z = origin.z + dir.z * t;
          if (x * x + z * z <= r * r) {
            best = t;
            hit.normal.set(0, cap > 0 ? 1 : -1, 0);
          }
        }
      }
    }
    if (best === Infinity || best > maxT) return false;
    hit.t = best;
    hit.subShape = 0;
    return true;
  }

  boundingRadius(): number {
    return Math.sqrt(this.cylinderRadius ** 2 + this.halfHeight ** 2);
  }
}
