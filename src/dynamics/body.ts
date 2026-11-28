import { Vec3 } from '../math/vec3.js';
import { Quat } from '../math/quat.js';
import { Mat3 } from '../math/mat3.js';
import { AABB } from '../math/aabb.js';
import { Transform } from '../math/transform.js';
import type { Shape } from '../shapes/shape.js';
import type { World } from './world.js';

export enum BodyType {
  /** Never moves. Infinite mass. */
  Static = 0,
  /** Moved by forces, gravity and contacts. */
  Dynamic = 1,
  /** Moved only by its velocity, which the user sets. Infinite mass. */
  Kinematic = 2,
}

export interface BodyOptions {
  shape: Shape;
  type?: BodyType;
  position?: Vec3;
  rotation?: Quat;
  linearVelocity?: Vec3;
  angularVelocity?: Vec3;
  /** Density used to compute mass from the shape volume. Default 1000 (water). */
  density?: number;
  /** Overrides the computed mass; inertia is scaled to match. */
  mass?: number;
  friction?: number;
  restitution?: number;
  linearDamping?: number;
  angularDamping?: number;
  gravityScale?: number;
  /** Collision group bits. Default 1. */
  group?: number;
  /** Bits of the groups this body collides with. Default all. */
  mask?: number;
  allowSleep?: boolean;
  /** Start asleep. */
  sleeping?: boolean;
  /** Freezes rotation (infinite inertia). */
  fixedRotation?: boolean;
  userData?: unknown;
}

const _tmp = new Vec3();
const _rot = new Mat3();

/** A rigid body: a shape with a pose, velocity and mass. */
export class Body {
  /** Unique id within its world, assigned in creation order. */
  id = -1;
  type: BodyType;
  readonly shape: Shape;
  /** Origin of the shape frame in world space. */
  readonly position = new Vec3();
  readonly rotation = new Quat();
  /** Velocity of the center of mass. */
  readonly linearVelocity = new Vec3();
  readonly angularVelocity = new Vec3();
  /** Split-impulse velocities: move the body this step only, then reset. */
  readonly pseudoLinear = new Vec3();
  readonly pseudoAngular = new Vec3();
  readonly force = new Vec3();
  readonly torque = new Vec3();

  mass = 0;
  invMass = 0;
  /** Center of mass in the shape frame. */
  readonly localCenter = new Vec3();
  /** Center of mass in world space (kept in sync with position and rotation). */
  readonly worldCenter = new Vec3();
  readonly localInertia = new Mat3().setZero();
  readonly invInertiaLocal = new Mat3().setZero();
  readonly invInertiaWorld = new Mat3().setZero();

  friction: number;
  restitution: number;
  linearDamping: number;
  angularDamping: number;
  gravityScale: number;
  group: number;
  mask: number;
  allowSleep: boolean;
  fixedRotation: boolean;
  userData: unknown;

  sleeping = false;
  /** Time the body has been slow enough to sleep. */
  sleepTime = 0;

  /** World-space bounds used by the broadphase (including predicted motion). */
  readonly aabb = new AABB();
  /** Broadphase proxy id, -1 when not in a world. */
  proxyId = -1;
  world: World | null = null;
  /** Index in the world's body array. */
  index = -1;
  /** Scratch used by island building. */
  islandRoot = -1;
  /** Bound on how far a point of the body can move this step (speculative margin). */
  motionBound = 0;

  private readonly density: number;

  constructor(opts: BodyOptions) {
    this.shape = opts.shape;
    this.type = opts.type ?? BodyType.Dynamic;
    if (opts.position) this.position.copy(opts.position);
    if (opts.rotation) this.rotation.copy(opts.rotation).normalize();
    if (opts.linearVelocity) this.linearVelocity.copy(opts.linearVelocity);
    if (opts.angularVelocity) this.angularVelocity.copy(opts.angularVelocity);
    this.density = opts.density ?? 1000;
    this.friction = opts.friction ?? 0.5;
    this.restitution = opts.restitution ?? 0;
    this.linearDamping = opts.linearDamping ?? 0;
    this.angularDamping = opts.angularDamping ?? 0.01;
    this.gravityScale = opts.gravityScale ?? 1;
    this.group = opts.group ?? 1;
    this.mask = opts.mask ?? 0xffffffff;
    this.allowSleep = opts.allowSleep ?? true;
    this.fixedRotation = opts.fixedRotation ?? false;
    this.sleeping = opts.sleeping ?? false;
    this.userData = opts.userData;
    if (this.type === BodyType.Dynamic && this.shape.isStaticOnly) {
      throw new Error('meshes and heightfields can only be used by static or kinematic bodies');
    }
    this.updateMassProperties(opts.mass);
  }

  get isStatic(): boolean {
    return this.type === BodyType.Static;
  }

  get isDynamic(): boolean {
    return this.type === BodyType.Dynamic;
  }

  get isKinematic(): boolean {
    return this.type === BodyType.Kinematic;
  }

  /** Recomputes mass, center of mass and inertia from the shape. */
  updateMassProperties(massOverride?: number): void {
    if (this.type !== BodyType.Dynamic) {
      this.mass = 0;
      this.invMass = 0;
      this.localCenter.setZero();
      this.localInertia.setZero();
      this.invInertiaLocal.setZero();
      this.invInertiaWorld.setZero();
      this.syncCenter();
      return;
    }
    const mp = this.shape.computeMassProperties(this.density);
    let mass = mp.mass;
    const inertia = mp.inertia.clone();
    if (massOverride !== undefined) {
      if (!(massOverride > 0)) throw new Error('mass must be positive');
      if (mass > 0) inertia.scale(massOverride / mass);
      mass = massOverride;
    }
    if (!(mass > 0)) throw new Error('dynamic body needs a shape with volume or a mass');
    this.mass = mass;
    this.invMass = 1 / mass;
    this.localCenter.copy(mp.center);
    this.localInertia.copy(inertia);
    if (this.fixedRotation) this.invInertiaLocal.setZero();
    else this.invInertiaLocal.copy(inertia).invert();
    this.syncCenter();
    this.updateInertia();
  }

  /** Updates worldCenter from position and rotation. */
  syncCenter(): void {
    this.rotation.rotate(this.localCenter, this.worldCenter).add(this.position);
  }

  /** Updates position from worldCenter and rotation. */
  syncPosition(): void {
    this.rotation.rotate(this.localCenter, _tmp);
    this.position.subVectors(this.worldCenter, _tmp);
  }

  /** Rotates the inverse inertia tensor into world space. */
  updateInertia(): void {
    if (this.type !== BodyType.Dynamic) return;
    _rot.fromQuat(this.rotation);
    this.invInertiaWorld.rotateTensor(_rot, this.invInertiaLocal);
  }

  getTransform(out: Transform): Transform {
    out.position.copy(this.position);
    out.rotation.copy(this.rotation);
    return out;
  }

  /** Moves the body. Wakes it and refreshes derived state. */
  setPosition(p: Vec3): void {
    this.position.copy(p);
    this.syncCenter();
    this.wakeUp();
    this.world?.notifyMoved(this);
  }

  setRotation(q: Quat): void {
    this.rotation.copy(q).normalize();
    this.syncCenter();
    this.updateInertia();
    this.wakeUp();
    this.world?.notifyMoved(this);
  }

  setLinearVelocity(v: Vec3): void {
    if (this.type === BodyType.Static) return;
    this.linearVelocity.copy(v);
    if (v.lengthSq() > 0) this.wakeUp();
  }

  setAngularVelocity(w: Vec3): void {
    if (this.type === BodyType.Static) return;
    this.angularVelocity.copy(w);
    if (w.lengthSq() > 0) this.wakeUp();
  }

  /** Adds a force for the next step, at a world point (center of mass if omitted). */
  applyForce(f: Vec3, worldPoint?: Vec3): void {
    if (this.type !== BodyType.Dynamic) return;
    this.force.add(f);
    if (worldPoint) {
      _tmp.subVectors(worldPoint, this.worldCenter).cross(f);
      this.torque.add(_tmp);
    }
    this.wakeUp();
  }

  applyTorque(t: Vec3): void {
    if (this.type !== BodyType.Dynamic) return;
    this.torque.add(t);
    this.wakeUp();
  }

  /** Instant change of momentum at a world point (center of mass if omitted). */
  applyImpulse(impulse: Vec3, worldPoint?: Vec3): void {
    if (this.type !== BodyType.Dynamic) return;
    this.linearVelocity.addScaled(impulse, this.invMass);
    if (worldPoint) {
      _tmp.subVectors(worldPoint, this.worldCenter).cross(impulse);
      this.invInertiaWorld.mulVec(_tmp, _tmp);
      this.angularVelocity.add(_tmp);
    }
    this.wakeUp();
  }

  applyAngularImpulse(impulse: Vec3): void {
    if (this.type !== BodyType.Dynamic) return;
    this.invInertiaWorld.mulVec(impulse, _tmp);
    this.angularVelocity.add(_tmp);
    this.wakeUp();
  }

  /** Velocity of a world point attached to the body. */
  getVelocityAtPoint(worldPoint: Vec3, out: Vec3): Vec3 {
    _tmp.subVectors(worldPoint, this.worldCenter);
    out.crossVectors(this.angularVelocity, _tmp);
    return out.add(this.linearVelocity);
  }

  localToWorld(local: Vec3, out: Vec3): Vec3 {
    return this.rotation.rotate(local, out).add(this.position);
  }

  worldToLocal(world: Vec3, out: Vec3): Vec3 {
    out.subVectors(world, this.position);
    return this.rotation.rotateInverse(out, out);
  }

  wakeUp(): void {
    if (this.type === BodyType.Static) return;
    this.sleeping = false;
    this.sleepTime = 0;
  }

  /** Puts the body to sleep right away and zeroes its velocity. */
  sleep(): void {
    if (this.type !== BodyType.Dynamic) return;
    this.sleeping = true;
    this.linearVelocity.setZero();
    this.angularVelocity.setZero();
    this.force.setZero();
    this.torque.setZero();
  }

  /** Kinetic energy (translation + rotation). */
  kineticEnergy(): number {
    if (this.type !== BodyType.Dynamic) return 0;
    const v = this.linearVelocity;
    const w = this.angularVelocity;
    _rot.fromQuat(this.rotation);
    const iw = new Mat3().rotateTensor(_rot, this.localInertia);
    iw.mulVec(w, _tmp);
    return 0.5 * this.mass * v.lengthSq() + 0.5 * w.dot(_tmp);
  }

  /** Translational momentum m * v. */
  linearMomentum(out: Vec3): Vec3 {
    return out.copy(this.linearVelocity).scale(this.mass);
  }
}
