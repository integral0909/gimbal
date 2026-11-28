import { Vec3 } from '../math/vec3.js';
import { Mat3 } from '../math/mat3.js';
import type { AABB } from '../math/aabb.js';
import { ConvexShape, LocalRayHit, MassProperties, ShapeType, SupportFeature } from './shape.js';
import { quickhull } from './quickhull.js';

export interface HullFace {
  /** Vertex indices, counter-clockwise seen from outside. */
  indices: number[];
  /** Outward unit normal. */
  normal: Vec3;
  /** Plane offset: dot(normal, p) = offset for points p on the face. */
  offset: number;
}

/**
 * Convex polyhedron built from a point cloud with quickhull. Points inside the
 * hull are dropped. Coplanar triangles are merged into polygon faces.
 */
export class ConvexHullShape extends ConvexShape {
  readonly type = ShapeType.ConvexHull;
  readonly radius = 0;
  readonly vertices: Vec3[];
  readonly faces: HullFace[];
  private readonly _bounding: number;
  private readonly _volume: number;
  private readonly _unitMass: MassProperties;

  constructor(points: ReadonlyArray<Vec3>) {
    super();
    const data = quickhull(points);
    this.vertices = data.vertices;
    this.faces = data.faces.map((indices) => {
      // Newell's method gives a robust normal for polygons.
      const nrm = new Vec3();
      for (let i = 0; i < indices.length; i++) {
        const a = this.vertices[indices[i]];
        const b = this.vertices[indices[(i + 1) % indices.length]];
        nrm.x += (a.y - b.y) * (a.z + b.z);
        nrm.y += (a.z - b.z) * (a.x + b.x);
        nrm.z += (a.x - b.x) * (a.y + b.y);
      }
      nrm.normalize();
      let offset = 0;
      for (const i of indices) offset += nrm.dot(this.vertices[i]);
      offset /= indices.length;
      return { indices, normal: nrm, offset };
    });
    let r = 0;
    for (const v of this.vertices) r = Math.max(r, v.length());
    this._bounding = r;
    this._unitMass = computeHullMass(this.vertices, this.faces, 1);
    this._volume = this._unitMass.mass;
  }

  supportCore(dir: Vec3, out: Vec3): Vec3 {
    const vs = this.vertices;
    let best = 0;
    let bestD = -Infinity;
    for (let i = 0; i < vs.length; i++) {
      const v = vs[i];
      const d = v.x * dir.x + v.y * dir.y + v.z * dir.z;
      if (d > bestD) {
        bestD = d;
        best = i;
      }
    }
    return out.copy(vs[best]);
  }

  /** Index of the face whose normal is most aligned with dir. */
  bestFace(dir: Vec3): number {
    let best = 0;
    let bestD = -Infinity;
    for (let i = 0; i < this.faces.length; i++) {
      const d = this.faces[i].normal.dot(dir);
      if (d > bestD) {
        bestD = d;
        best = i;
      }
    }
    return best;
  }

  supportFeature(dir: Vec3, out: SupportFeature): void {
    out.reset();
    const f = this.bestFace(dir);
    for (const i of this.faces[f].indices) out.pushVec(this.vertices[i]);
    out.id = f;
  }

  computeLocalBounds(out: AABB): AABB {
    out.makeEmpty();
    for (const v of this.vertices) out.expandByPoint(v);
    return out;
  }

  volume(): number {
    return this._volume;
  }

  computeMassProperties(density: number, out = new MassProperties()): MassProperties {
    out.copy(this._unitMass);
    out.mass *= density;
    out.inertia.scale(density);
    return out;
  }

  raycastLocal(origin: Vec3, dir: Vec3, maxT: number, hit: LocalRayHit): boolean {
    let tEnter = 0;
    let tExit = maxT;
    let enterFace = -1;
    for (let i = 0; i < this.faces.length; i++) {
      const f = this.faces[i];
      const denom = f.normal.dot(dir);
      const distO = f.normal.dot(origin) - f.offset;
      if (Math.abs(denom) < 1e-300) {
        if (distO > 0) return false;
        continue;
      }
      const t = -distO / denom;
      if (denom < 0) {
        if (t > tEnter) {
          tEnter = t;
          enterFace = i;
        }
      } else if (t < tExit) {
        tExit = t;
      }
      if (tEnter > tExit) return false;
    }
    hit.t = tEnter;
    hit.subShape = 0;
    if (enterFace < 0) hit.normal.copy(dir).normalize().negate();
    else hit.normal.copy(this.faces[enterFace].normal);
    return true;
  }

  boundingRadius(): number {
    return this._bounding;
  }
}

/**
 * Mass properties of a closed polyhedron by summing signed tetrahedra
 * (reference point, triangle). Uses the covariance method from
 * Blow and Binstock, "How to find the inertia tensor (or other mass properties) of a 3D solid body
 * represented by a triangle mesh".
 */
export function computeHullMass(vertices: Vec3[], faces: { indices: number[] }[], density: number): MassProperties {
  const out = new MassProperties();
  // Reference point: vertex average (inside a convex hull).
  const ref = new Vec3();
  for (const v of vertices) ref.add(v);
  ref.scale(1 / vertices.length);
  let volume = 0;
  const com = new Vec3();
  const cov = new Mat3().setZero();
  const a = new Vec3(), b = new Vec3(), c = new Vec3();
  const ce = cov.e;
  for (const f of faces) {
    const idx = f.indices;
    for (let k = 1; k + 1 < idx.length; k++) {
      a.subVectors(vertices[idx[0]], ref);
      b.subVectors(vertices[idx[k]], ref);
      c.subVectors(vertices[idx[k + 1]], ref);
      const det = a.x * (b.y * c.z - b.z * c.y) - a.y * (b.x * c.z - b.z * c.x) + a.z * (b.x * c.y - b.y * c.x);
      const vol = det / 6;
      volume += vol;
      com.x += vol * (a.x + b.x + c.x) / 4;
      com.y += vol * (a.y + b.y + c.y) / 4;
      com.z += vol * (a.z + b.z + c.z) / 4;
      // Covariance of tetrahedron (0, a, b, c): det/120 * (sum_i sum_j v_i v_j^T + sum_i v_i v_i^T).
      const s = det / 120;
      const vs = [a, b, c];
      for (let r = 0; r < 3; r++) {
        for (let q = 0; q < 3; q++) {
          let sum = 0;
          for (let i = 0; i < 3; i++) {
            for (let j = 0; j < 3; j++) {
              sum += vs[i].get(r) * vs[j].get(q) * (i === j ? 2 : 1);
            }
          }
          ce[r * 3 + q] += s * sum;
        }
      }
    }
  }
  if (volume <= 0) throw new Error('hull has no volume');
  com.scale(1 / volume);
  // Shift covariance to the center of mass: C' = C - V * com com^T.
  for (let r = 0; r < 3; r++) {
    for (let q = 0; q < 3; q++) ce[r * 3 + q] -= volume * com.get(r) * com.get(q);
  }
  const tr = ce[0] + ce[4] + ce[8];
  out.inertia.set(
    tr - ce[0], -ce[1], -ce[2],
    -ce[3], tr - ce[4], -ce[5],
    -ce[6], -ce[7], tr - ce[8],
  ).scale(density);
  out.mass = volume * density;
  out.center.addVectors(com, ref);
  return out;
}
