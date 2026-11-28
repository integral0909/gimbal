import { Vec3 } from '../math/vec3.js';
import type { AABB } from '../math/aabb.js';
import { ConvexShape, LocalRayHit, MassProperties, ShapeType, SupportFeature } from './shape.js';

/**
 * Face vertex order for each of the six faces, counter-clockwise seen from outside.
 * Faces: 0 +X, 1 -X, 2 +Y, 3 -Y, 4 +Z, 5 -Z. Corner index bits: x = bit 0, y = bit 1, z = bit 2.
 */
export const BOX_FACES: ReadonlyArray<readonly [number, number, number, number]> = [
  [1, 3, 7, 5], // +X
  [0, 4, 6, 2], // -X
  [2, 6, 7, 3], // +Y
  [0, 1, 5, 4], // -Y
  [4, 5, 7, 6], // +Z
  [0, 2, 3, 1], // -Z
];

export const BOX_FACE_NORMALS: ReadonlyArray<Vec3> = [
  new Vec3(1, 0, 0), new Vec3(-1, 0, 0),
  new Vec3(0, 1, 0), new Vec3(0, -1, 0),
  new Vec3(0, 0, 1), new Vec3(0, 0, -1),
];

/** Box centered on the local origin with the given half extents. */
export class BoxShape extends ConvexShape {
  readonly type = ShapeType.Box;
  readonly radius = 0;
  readonly halfExtents: Vec3;

  constructor(halfExtents: Vec3) {
    super();
    if (!(halfExtents.x > 0 && halfExtents.y > 0 && halfExtents.z > 0)) {
      throw new Error('box half extents must be positive');
    }
    this.halfExtents = halfExtents.clone();
  }

  /** Corner i (0..7), bit 0 = +x, bit 1 = +y, bit 2 = +z. */
  corner(i: number, out: Vec3): Vec3 {
    const h = this.halfExtents;
    return out.set(i & 1 ? h.x : -h.x, i & 2 ? h.y : -h.y, i & 4 ? h.z : -h.z);
  }

  supportCore(dir: Vec3, out: Vec3): Vec3 {
    const h = this.halfExtents;
    return out.set(dir.x >= 0 ? h.x : -h.x, dir.y >= 0 ? h.y : -h.y, dir.z >= 0 ? h.z : -h.z);
  }

  /** Index of the face whose normal is most aligned with dir. */
  bestFace(dir: Vec3): number {
    const ax = Math.abs(dir.x), ay = Math.abs(dir.y), az = Math.abs(dir.z);
    if (ax >= ay && ax >= az) return dir.x >= 0 ? 0 : 1;
    if (ay >= az) return dir.y >= 0 ? 2 : 3;
    return dir.z >= 0 ? 4 : 5;
  }

  supportFeature(dir: Vec3, out: SupportFeature): void {
    out.reset();
    const f = this.bestFace(dir);
    const idx = BOX_FACES[f];
    const h = this.halfExtents;
    for (let k = 0; k < 4; k++) {
      const i = idx[k];
      out.push(i & 1 ? h.x : -h.x, i & 2 ? h.y : -h.y, i & 4 ? h.z : -h.z);
    }
    out.id = f;
  }

  computeLocalBounds(out: AABB): AABB {
    const h = this.halfExtents;
    return out.setValues(-h.x, -h.y, -h.z, h.x, h.y, h.z);
  }

  volume(): number {
    const h = this.halfExtents;
    return 8 * h.x * h.y * h.z;
  }

  computeMassProperties(density: number, out = new MassProperties()): MassProperties {
    const h = this.halfExtents;
    const m = density * this.volume();
    out.mass = m;
    out.center.setZero();
    const x2 = h.x * h.x, y2 = h.y * h.y, z2 = h.z * h.z;
    out.inertia.setDiagonal((m * (y2 + z2)) / 3, (m * (x2 + z2)) / 3, (m * (x2 + y2)) / 3);
    return out;
  }

  raycastLocal(origin: Vec3, dir: Vec3, maxT: number, hit: LocalRayHit): boolean {
    const h = this.halfExtents;
    let tmin = 0;
    let tmax = maxT;
    let axis = -1;
    let sign = 0;
    for (let a = 0; a < 3; a++) {
      const o = origin.get(a);
      const d = dir.get(a);
      const e = h.get(a);
      if (Math.abs(d) < 1e-300) {
        if (o < -e || o > e) return false;
        continue;
      }
      const inv = 1 / d;
      let t1 = (-e - o) * inv;
      let t2 = (e - o) * inv;
      let s = -1;
      if (t1 > t2) {
        const t = t1; t1 = t2; t2 = t;
        s = 1;
      }
      if (t1 > tmin) {
        tmin = t1;
        axis = a;
        sign = s;
      }
      if (t2 < tmax) tmax = t2;
      if (tmin > tmax) return false;
    }
    hit.t = tmin;
    hit.subShape = 0;
    if (axis < 0) {
      // Started inside: report the direction opposite to the ray.
      hit.normal.copy(dir).normalize().negate();
    } else {
      hit.normal.setZero().setComponent(axis, sign);
    }
    return true;
  }

  boundingRadius(): number {
    return this.halfExtents.length();
  }
}
