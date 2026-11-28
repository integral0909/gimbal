import { Vec3 } from '../math/vec3.js';
import { Mat3 } from '../math/mat3.js';
import { AABB } from '../math/aabb.js';
import { Transform } from '../math/transform.js';
import { LocalRayHit, MassProperties, Shape, ShapeType } from './shape.js';

export interface CompoundChild {
  shape: Shape;
  /** Child transform relative to the compound's origin. */
  transform: Transform;
  /** Density override for this child. Defaults to the body density. */
  density?: number;
}

/**
 * A rigid group of child shapes. Children may be any shape except static-only
 * ones (for dynamic bodies). Nested compounds are allowed.
 */
export class CompoundShape extends Shape {
  readonly type = ShapeType.Compound;
  readonly children: ReadonlyArray<Readonly<CompoundChild>>;
  private readonly _radius: number;
  private readonly _t = new Transform();
  private readonly _b = new AABB();

  constructor(children: CompoundChild[]) {
    super();
    if (children.length === 0) throw new Error('compound needs at least one child');
    this.children = children.map((c) => ({ shape: c.shape, transform: c.transform.clone(), density: c.density }));
    let r = 0;
    for (const c of this.children) r = Math.max(r, c.transform.position.length() + c.shape.boundingRadius());
    this._radius = r;
  }

  override get isStaticOnly(): boolean {
    return this.children.some((c) => c.shape.isStaticOnly);
  }

  computeLocalBounds(out: AABB): AABB {
    out.makeEmpty();
    const b = new AABB();
    for (const c of this.children) out.union(c.shape.computeBounds(c.transform, b));
    return out;
  }

  override computeBounds(t: Transform, out: AABB): AABB {
    out.makeEmpty();
    const ct = this._t;
    const b = this._b;
    for (const c of this.children) {
      ct.multiplyTransforms(t, c.transform);
      out.union(c.shape.computeBounds(ct, b));
    }
    return out;
  }

  volume(): number {
    let v = 0;
    for (const c of this.children) v += c.shape.volume();
    return v;
  }

  computeMassProperties(density: number, out = new MassProperties()): MassProperties {
    const parts: MassProperties[] = [];
    let mass = 0;
    const com = new Vec3();
    const rot = new Mat3();
    for (const c of this.children) {
      const mp = c.shape.computeMassProperties(c.density ?? density);
      // Child center in compound space.
      c.transform.applyPoint(mp.center, mp.center);
      // Rotate child inertia into compound space.
      rot.fromQuat(c.transform.rotation);
      mp.inertia.rotateTensor(rot, mp.inertia);
      parts.push(mp);
      mass += mp.mass;
      com.addScaled(mp.center, mp.mass);
    }
    if (mass > 0) com.scale(1 / mass);
    out.mass = mass;
    out.center.copy(com);
    out.inertia.setZero();
    const d = new Vec3();
    for (const mp of parts) {
      out.inertia.add(mp.inertia);
      out.inertia.addParallelAxis(mp.mass, d.subVectors(mp.center, com));
    }
    return out;
  }

  raycastLocal(origin: Vec3, dir: Vec3, maxT: number, hit: LocalRayHit): boolean {
    let found = false;
    let best = maxT;
    const lo = new Vec3(), ld = new Vec3();
    const h = new LocalRayHit();
    for (let i = 0; i < this.children.length; i++) {
      const c = this.children[i];
      c.transform.applyInversePoint(origin, lo);
      c.transform.applyInverseDirection(dir, ld);
      if (c.shape.raycastLocal(lo, ld, best, h)) {
        best = h.t;
        found = true;
        hit.t = h.t;
        hit.subShape = i;
        c.transform.applyDirection(h.normal, hit.normal);
      }
    }
    return found;
  }

  boundingRadius(): number {
    return this._radius;
  }
}

