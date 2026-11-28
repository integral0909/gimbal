import { Vec3 } from '../math/vec3.js';
import type { AABB } from '../math/aabb.js';
import { ConvexShape, LocalRayHit, MassProperties, ShapeType, SupportFeature } from './shape.js';

/** How a mesh edge meets the neighboring triangle. */
export enum EdgeType {
  /** No neighbor: the edge is on the mesh border. */
  Boundary = 0,
  /** The neighbor bends away from the front side. */
  Convex = 1,
  /** Neighbor is coplanar or bends toward the front side. Contacts here use the face normal. */
  Internal = 2,
}

/**
 * A single triangle. Used internally to collide convex shapes with meshes and
 * heightfields, and usable as a (static) shape on its own.
 * Edge k runs from vertex k to vertex (k + 1) % 3.
 */
export class TriangleShape extends ConvexShape {
  readonly type = ShapeType.Triangle;
  readonly radius = 0;
  readonly a = new Vec3();
  readonly b = new Vec3();
  readonly c = new Vec3();
  /** Unit normal from the counter-clockwise winding. */
  readonly normal = new Vec3();
  readonly edgeTypes: [EdgeType, EdgeType, EdgeType] = [EdgeType.Boundary, EdgeType.Boundary, EdgeType.Boundary];

  constructor(a?: Vec3, b?: Vec3, c?: Vec3) {
    super();
    if (a && b && c) this.setVertices(a, b, c);
  }

  setVertices(a: Vec3, b: Vec3, c: Vec3): this {
    this.a.copy(a);
    this.b.copy(b);
    this.c.copy(c);
    computeTriangleNormal(a, b, c, this.normal);
    return this;
  }

  vertex(i: number): Vec3 {
    return i === 0 ? this.a : i === 1 ? this.b : this.c;
  }

  supportCore(dir: Vec3, out: Vec3): Vec3 {
    const da = this.a.dot(dir), db = this.b.dot(dir), dc = this.c.dot(dir);
    if (da >= db && da >= dc) return out.copy(this.a);
    return out.copy(db >= dc ? this.b : this.c);
  }

  supportFeature(dir: Vec3, out: SupportFeature): void {
    out.reset();
    if (this.normal.dot(dir) >= 0) {
      out.pushVec(this.a);
      out.pushVec(this.b);
      out.pushVec(this.c);
      out.id = 0;
    } else {
      out.pushVec(this.a);
      out.pushVec(this.c);
      out.pushVec(this.b);
      out.id = 1;
    }
  }

  computeLocalBounds(out: AABB): AABB {
    out.makeEmpty();
    out.expandByPoint(this.a).expandByPoint(this.b).expandByPoint(this.c);
    return out;
  }

  volume(): number {
    return 0;
  }

  computeMassProperties(_density: number, out = new MassProperties()): MassProperties {
    out.mass = 0;
    out.center.setZero();
    out.inertia.setZero();
    return out;
  }

  raycastLocal(origin: Vec3, dir: Vec3, maxT: number, hit: LocalRayHit): boolean {
    const t = rayTriangle(origin, dir, this.a, this.b, this.c);
    if (t < 0 || t > maxT) return false;
    hit.t = t;
    hit.normal.copy(this.normal);
    if (hit.normal.dot(dir) > 0) hit.normal.negate();
    hit.subShape = 0;
    return true;
  }

  boundingRadius(): number {
    return Math.max(this.a.length(), this.b.length(), this.c.length());
  }

  override get isStaticOnly(): boolean {
    return true;
  }
}

export function computeTriangleNormal(a: Vec3, b: Vec3, c: Vec3, out: Vec3): Vec3 {
  const e1x = b.x - a.x, e1y = b.y - a.y, e1z = b.z - a.z;
  const e2x = c.x - a.x, e2y = c.y - a.y, e2z = c.z - a.z;
  out.set(e1y * e2z - e1z * e2y, e1z * e2x - e1x * e2z, e1x * e2y - e1y * e2x);
  return out.normalize();
}

/**
 * Two-sided Moller-Trumbore ray/triangle test for origin + t * dir.
 * Returns t >= 0 or -1.
 */
export function rayTriangle(origin: Vec3, dir: Vec3, a: Vec3, b: Vec3, c: Vec3): number {
  const e1x = b.x - a.x, e1y = b.y - a.y, e1z = b.z - a.z;
  const e2x = c.x - a.x, e2y = c.y - a.y, e2z = c.z - a.z;
  const px = dir.y * e2z - dir.z * e2y;
  const py = dir.z * e2x - dir.x * e2z;
  const pz = dir.x * e2y - dir.y * e2x;
  const det = e1x * px + e1y * py + e1z * pz;
  if (Math.abs(det) < 1e-300) return -1;
  const inv = 1 / det;
  const tx = origin.x - a.x, ty = origin.y - a.y, tz = origin.z - a.z;
  const u = (tx * px + ty * py + tz * pz) * inv;
  if (u < 0 || u > 1) return -1;
  const qx = ty * e1z - tz * e1y;
  const qy = tz * e1x - tx * e1z;
  const qz = tx * e1y - ty * e1x;
  const v = (dir.x * qx + dir.y * qy + dir.z * qz) * inv;
  if (v < 0 || u + v > 1) return -1;
  const t = (e2x * qx + e2y * qy + e2z * qz) * inv;
  return t >= 0 ? t : -1;
}

/**
 * Classifies the edge shared with a neighbor triangle whose third vertex is w.
 * n is the unit normal of the triangle, p any point on the shared edge.
 */
export function classifyEdge(n: Vec3, p: Vec3, w: Vec3, edgeLength: number): EdgeType {
  const d = n.x * (w.x - p.x) + n.y * (w.y - p.y) + n.z * (w.z - p.z);
  if (d < -1e-4 * edgeLength) return EdgeType.Convex;
  return EdgeType.Internal;
}

/**
 * A source of triangles that collision code can query by local AABB.
 * Implemented by TriangleMeshShape and HeightfieldShape.
 */
export interface TriangleSource {
  /** Calls fn with the index of every triangle whose bounds may overlap the box. */
  queryTriangles(bounds: AABB, fn: (index: number) => void): void;
  /** Writes triangle `index` (vertices, normal, edge types) into out. */
  getTriangle(index: number, out: TriangleShape): void;
}
