import { Vec3 } from '../math/vec3.js';
import type { Quat } from '../math/quat.js';
import { AABB } from '../math/aabb.js';
import { Transform } from '../math/transform.js';
import { ConvexShape, LocalRayHit, Shape, ShapeType } from '../shapes/shape.js';
import type { CompoundShape } from '../shapes/compound.js';
import { TriangleShape } from '../shapes/triangle.js';
import type { TriangleSource } from '../shapes/triangle.js';
import { GJK, GjkResult } from '../collision/gjk.js';
import { TransformedConvex } from '../collision/support.js';
import { ManifoldCollector } from '../collision/manifold.js';
import { collideShapes } from '../collision/narrowphase.js';
import type { Body } from '../dynamics/body.js';
import type { World } from '../dynamics/world.js';

/** Options shared by the queries. */
export interface QueryFilter {
  /** Only bodies whose group bits intersect this mask are considered. Default: all. */
  mask?: number;
  /** Extra test; return false to skip a body. */
  filter?: (body: Body) => boolean;
  /** Skip this body (for example the caster itself). */
  exclude?: Body;
}

export interface RaycastHit {
  body: Body;
  /** Hit point in world space. */
  point: Vec3;
  /** Surface normal at the hit, facing the ray. */
  normal: Vec3;
  /** Fraction along from -> to, in [0, 1]. */
  fraction: number;
  /** Distance from `from` to the hit point. */
  distance: number;
  /** Child index (compounds) or triangle index (meshes, heightfields). */
  subShape: number;
}

export interface ShapeCastHit {
  body: Body;
  /** Fraction of the sweep at first contact, in [0, 1]. */
  fraction: number;
  /** Contact point on the hit body at that moment. */
  point: Vec3;
  /** Normal of the hit surface, facing the moving shape. */
  normal: Vec3;
}

function accepts(b: Body, f: QueryFilter | undefined): boolean {
  if (!f) return true;
  if (f.exclude === b) return false;
  if (f.mask !== undefined && (b.group & f.mask) === 0) return false;
  if (f.filter && !f.filter(b)) return false;
  return true;
}

const _o = new Vec3();
const _d = new Vec3();
const _localHit = new LocalRayHit();

function rayBody(b: Body, from: Vec3, dir: Vec3, maxT: number, hit: LocalRayHit): boolean {
  b.worldToLocal(from, _o);
  b.rotation.rotateInverse(dir, _d);
  return b.shape.raycastLocal(_o, _d, maxT, hit);
}

function makeHit(b: Body, from: Vec3, dir: Vec3, len: number, h: LocalRayHit): RaycastHit {
  const normal = b.rotation.rotate(h.normal, new Vec3()).normalize();
  return {
    body: b,
    point: from.clone().addScaled(dir, h.t),
    normal,
    fraction: h.t,
    distance: h.t * len,
    subShape: h.subShape,
  };
}

/** Closest hit along the segment from -> to, or null. */
export function raycastClosest(world: World, from: Vec3, to: Vec3, f?: QueryFilter): RaycastHit | null {
  const dir = Vec3.sub(to, from);
  const len = dir.length();
  if (len === 0) return null;
  let best: RaycastHit | null = null;
  world.broadphase.tree.raycast(from, dir, 1, (proxy, maxT) => {
    const b = world.getBodyById(world.broadphase.tree.getUserData(proxy));
    if (!b || !accepts(b, f)) return maxT;
    if (rayBody(b, from, dir, maxT, _localHit) && _localHit.t <= maxT) {
      if (!best || _localHit.t < best.fraction || (_localHit.t === best.fraction && b.id < best.body.id)) {
        best = makeHit(b, from, dir, len, _localHit);
      }
      return _localHit.t;
    }
    return maxT;
  });
  return best;
}

/** Every body hit along the segment (first hit per body), sorted by distance. */
export function raycastAll(world: World, from: Vec3, to: Vec3, f?: QueryFilter): RaycastHit[] {
  const dir = Vec3.sub(to, from);
  const len = dir.length();
  if (len === 0) return [];
  const hits: RaycastHit[] = [];
  world.broadphase.tree.raycast(from, dir, 1, (proxy, maxT) => {
    const b = world.getBodyById(world.broadphase.tree.getUserData(proxy));
    if (!b || !accepts(b, f)) return maxT;
    if (rayBody(b, from, dir, 1, _localHit)) hits.push(makeHit(b, from, dir, len, _localHit));
    return maxT;
  });
  hits.sort((a, b) => a.fraction - b.fraction || a.body.id - b.body.id);
  return hits;
}

/** Bodies whose bounds overlap the box. */
export function overlapAABB(world: World, box: AABB, f?: QueryFilter): Body[] {
  const out: Body[] = [];
  world.broadphase.tree.query(box, (proxy) => {
    const b = world.getBodyById(world.broadphase.tree.getUserData(proxy));
    if (b && accepts(b, f) && b.aabb.overlaps(box)) out.push(b);
  });
  out.sort((a, b) => a.id - b.id);
  return out;
}

const _collector = new ManifoldCollector();
const _bt = new Transform();
const _bounds = new AABB();

/** Bodies that intersect a shape placed at `transform` (touching counts). */
export function overlapShape(world: World, shape: Shape, transform: Transform, f?: QueryFilter): Body[] {
  shape.computeBounds(transform, _bounds);
  const candidates = overlapAABB(world, _bounds, f);
  const out: Body[] = [];
  for (const b of candidates) {
    _collector.clear();
    collideShapes(shape, transform, b.shape, b.getTransform(_bt), 0, _collector);
    let hit = false;
    for (let i = 0; i < _collector.count && !hit; i++) {
      const m = _collector.manifolds[i];
      for (let k = 0; k < m.count; k++) {
        if (m.points[k].separation <= 0) {
          hit = true;
          break;
        }
      }
    }
    if (hit) out.push(b);
  }
  return out;
}

// ---------------------------------------------------------------------------
// Shape casts by conservative advancement.

const gjk = new GjkResult();
const gjkSolver = new GJK();
const castProxy = new TransformedConvex();
const targetProxy = new TransformedConvex();
const _castT = new Transform();
const _start = new Vec3();
const _end = new Vec3();
const _tri = new TriangleShape();
const _identity = new Transform();
const _childT = new Transform();
const _localBox = new AABB();

interface CastResult {
  fraction: number;
  point: Vec3;
  normal: Vec3;
}

const CAST_TOLERANCE = 1e-4;

/**
 * Linear conservative advancement of convex `shape` (rotation fixed) from
 * start to start + delta against a static convex target. Returns the first
 * time of contact in [0, maxT] or null.
 */
function castConvex(shape: ConvexShape, rotation: Quat, start: Vec3, delta: Vec3, target: ConvexShape, targetT: Transform, maxT: number): CastResult | null {
  let t = 0;
  const rSum = shape.radius + target.radius;
  const len = delta.length();
  if (len === 0) return null;
  targetProxy.set(target, targetT, true);
  for (let iter = 0; iter < 64; iter++) {
    _castT.position.copy(start).addScaled(delta, t);
    _castT.rotation.copy(rotation);
    castProxy.set(shape, _castT, true);
    gjkSolver.distance(castProxy, targetProxy, gjk);
    const sep = gjk.overlap ? -1 : gjk.distance - rSum;
    if (sep < CAST_TOLERANCE) {
      if (iter === 0 && sep < 0) {
        // Already overlapping at the start.
        return { fraction: 0, point: gjk.pointB.clone(), normal: delta.clone().scale(-1 / len) };
      }
      const n = gjk.normal.clone().negate(); // from target toward the caster
      const point = gjk.pointB.clone().addScaled(n, target.radius);
      return { fraction: t, point, normal: n };
    }
    const closing = delta.dot(gjk.normal);
    if (closing <= 1e-12) return null;
    t += sep / closing;
    if (t > maxT) return null;
  }
  return null;
}

function castAgainstShape(shape: ConvexShape, rotation: Quat, start: Vec3, delta: Vec3, target: Shape, targetT: Transform, maxT: number): (CastResult & { subShape: number }) | null {
  if (target.isConvex) {
    const r = castConvex(shape, rotation, start, delta, target as ConvexShape, targetT, maxT);
    return r ? { ...r, subShape: 0 } : null;
  }
  if (target.type === ShapeType.Compound) {
    const comp = target as CompoundShape;
    let best: (CastResult & { subShape: number }) | null = null;
    for (let i = 0; i < comp.children.length; i++) {
      const c = comp.children[i];
      const ct = new Transform().multiplyTransforms(targetT, c.transform);
      const r = castAgainstShape(shape, rotation, start, delta, c.shape, ct, best ? best.fraction : maxT);
      if (r && (!best || r.fraction < best.fraction)) best = { ...r, subShape: i };
    }
    return best;
  }
  if (target.type === ShapeType.TriangleMesh || target.type === ShapeType.Heightfield) {
    const src = target as unknown as TriangleSource;
    // Swept bounds of the caster in the target's space.
    _castT.position.copy(start);
    _castT.rotation.copy(rotation);
    shape.computeBounds(_castT, _localBox);
    const swept = _localBox.clone();
    _castT.position.copy(start).add(delta);
    shape.computeBounds(_castT, _localBox);
    swept.union(_localBox);
    // Transform world box to local by transforming its corners.
    const local = new AABB();
    const corner = new Vec3();
    for (let i = 0; i < 8; i++) {
      corner.set(i & 1 ? swept.max.x : swept.min.x, i & 2 ? swept.max.y : swept.min.y, i & 4 ? swept.max.z : swept.min.z);
      targetT.applyInversePoint(corner, corner);
      local.expandByPoint(corner);
    }
    const tris: number[] = [];
    src.queryTriangles(local, (k) => {
      tris.push(k);
    });
    tris.sort((a, b) => a - b);
    let best: (CastResult & { subShape: number }) | null = null;
    for (const k of tris) {
      src.getTriangle(k, _tri);
      targetT.applyPoint(_tri.a, _tri.a);
      targetT.applyPoint(_tri.b, _tri.b);
      targetT.applyPoint(_tri.c, _tri.c);
      targetT.applyDirection(_tri.normal, _tri.normal);
      const r = castConvex(shape, rotation, start, delta, _tri, _identity, best ? best.fraction : maxT);
      if (r && (!best || r.fraction < best.fraction)) best = { ...r, subShape: k };
    }
    return best;
  }
  return null;
}

/**
 * Sweeps a convex shape with a fixed rotation from `from` to `to` and
 * returns the first body it would touch. Bodies are treated as static.
 */
export function shapeCast(world: World, shape: ConvexShape, rotation: Quat, from: Vec3, to: Vec3, f?: QueryFilter): ShapeCastHit | null {
  _start.copy(from);
  _end.copy(to);
  const delta = Vec3.sub(to, from);
  _castT.position.copy(from);
  _castT.rotation.copy(rotation);
  const swept = shape.computeBounds(_castT, new AABB());
  _castT.position.copy(to);
  swept.union(shape.computeBounds(_castT, _bounds));
  const candidates = overlapAABB(world, swept, f);
  let best: ShapeCastHit | null = null;
  for (const b of candidates) {
    const r = castAgainstShape(shape, rotation, _start, delta, b.shape, b.getTransform(_childT), best ? best.fraction : 1);
    if (r && (!best || r.fraction < best.fraction)) best = { body: b, fraction: r.fraction, point: r.point, normal: r.normal };
  }
  return best;
}
