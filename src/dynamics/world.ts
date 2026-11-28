import { Vec3 } from '../math/vec3.js';
import { Transform } from '../math/transform.js';
import { BroadPhase, shouldCollide } from '../collision/broadphase.js';
import { ManifoldCollector } from '../collision/manifold.js';
import { collideShapes } from '../collision/narrowphase.js';
import { Body, BodyOptions, BodyType } from './body.js';
import { ContactPair, mixFriction, mixRestitution, pairKey } from './contact.js';
import { ContactSolver } from './contact-solver.js';
import { Island, UnionFind } from './island.js';
import { SolverSettings, defaultSettings } from './settings.js';
import type { Joint } from '../joints/joint.js';
import type { Quat } from '../math/quat.js';
import type { AABB } from '../math/aabb.js';
import type { Shape, ConvexShape } from '../shapes/shape.js';
import {
  raycastClosest, raycastAll, overlapAABB, overlapShape, shapeCast,
} from '../query/queries.js';
import type { QueryFilter, RaycastHit, ShapeCastHit } from '../query/queries.js';
import { saveSnapshot, restoreSnapshot, stateHash } from './snapshot.js';
import type { WorldSnapshot } from './snapshot.js';

export interface WorldOptions {
  gravity?: Vec3;
  settings?: Partial<SolverSettings>;
}

export interface StepStats {
  bodies: number;
  awakeBodies: number;
  pairs: number;
  manifolds: number;
  contactPoints: number;
  islands: number;
  /** Milliseconds spent in each stage during the last step. */
  broadphaseMs: number;
  narrowphaseMs: number;
  solverMs: number;
}

const _t1 = new Transform();
const _t2 = new Transform();
const _disp = new Vec3();
const _v = new Vec3();

type WorldIsland = Island<Body, ContactPair, Joint>;

/**
 * The simulation. Holds bodies, joints and contact state and advances them
 * with `step(dt)`.
 *
 * One step runs: bounds update and broadphase, narrowphase on every pair,
 * island building (union-find over touching and jointed bodies), and then for
 * each awake island: velocity integration, constraint solving with warm
 * starting, position integration and the sleep check.
 */
export class World {
  readonly gravity = new Vec3(0, -9.81, 0);
  readonly settings: SolverSettings;
  readonly bodies: Body[] = [];
  readonly joints: Joint[] = [];
  readonly broadphase: BroadPhase;
  /** Contact pairs sorted by key, so the solve order never depends on hash or tree order. */
  pairs: ContactPair[] = [];
  private readonly pairMap = new Map<number, ContactPair>();
  private readonly bodyById = new Map<number, Body>();
  private nextBodyId = 0;
  private readonly collector = new ManifoldCollector();
  private readonly contactSolver = new ContactSolver();
  private readonly uf = new UnionFind();
  private islandPool: WorldIsland[] = [];
  private readonly movedStatic = new Set<Body>();
  /** Counts joints per body pair that disable collision. */
  private readonly jointFilter = new Map<number, number>();
  private pendingNewPairs = false;

  /** Simulated time and step count. */
  time = 0;
  stepCount = 0;
  islandCount = 0;
  readonly stats: StepStats = {
    bodies: 0, awakeBodies: 0, pairs: 0, manifolds: 0, contactPoints: 0, islands: 0,
    broadphaseMs: 0, narrowphaseMs: 0, solverMs: 0,
  };
  /** Set to collect per-stage timings in `stats` (uses performance.now()). */
  profile = false;

  /** Called when two bodies start touching (separation below zero). */
  onContactBegin: ((pair: ContactPair) => void) | null = null;
  /** Called when two bodies stop touching. */
  onContactEnd: ((pair: ContactPair) => void) | null = null;

  constructor(opts: WorldOptions = {}) {
    if (opts.gravity) this.gravity.copy(opts.gravity);
    this.settings = { ...defaultSettings(), ...opts.settings };
    this.broadphase = new BroadPhase(this.settings.aabbMargin);
  }

  // ------------------------------------------------------------------
  // Bodies

  /** Creates a body from options (or adds an existing body) and returns it. */
  addBody(opts: BodyOptions | Body): Body {
    const body = opts instanceof Body ? opts : new Body(opts);
    if (body.world) throw new Error('body already belongs to a world');
    body.id = this.nextBodyId++;
    if (body.id >= 67108864) throw new Error('too many bodies');
    body.world = this;
    body.index = this.bodies.length;
    this.bodies.push(body);
    this.bodyById.set(body.id, body);
    body.syncCenter();
    body.updateInertia();
    this.computeBodyBounds(body, 0);
    body.proxyId = this.broadphase.createProxy(body.aabb, body.id);
    return body;
  }

  removeBody(body: Body): void {
    if (body.world !== this) return;
    for (const j of [...this.joints]) {
      if (j.bodyA === body || j.bodyB === body) this.removeJoint(j);
    }
    this.pairs = this.pairs.filter((p) => {
      if (p.bodyA !== body && p.bodyB !== body) return true;
      this.pairMap.delete(p.key);
      (p.bodyA === body ? p.bodyB : p.bodyA).wakeUp();
      return false;
    });
    this.broadphase.destroyProxy(body.proxyId);
    body.proxyId = -1;
    const i = body.index;
    this.bodies.splice(i, 1);
    for (let k = i; k < this.bodies.length; k++) this.bodies[k].index = k;
    this.bodyById.delete(body.id);
    this.movedStatic.delete(body);
    body.world = null;
    body.index = -1;
  }

  getBodyById(id: number): Body | undefined {
    return this.bodyById.get(id);
  }

  /**
   * Must be called after teleporting a static body so the broadphase sees it.
   * Body.setPosition / setRotation call it automatically.
   */
  notifyMoved(body: Body): void {
    if (body.world !== this) return;
    if (body.type !== BodyType.Dynamic) this.movedStatic.add(body);
  }

  // ------------------------------------------------------------------
  // Joints

  addJoint<J extends Joint>(joint: J): J {
    if (joint.world) throw new Error('joint already belongs to a world');
    const inWorld = (b: Body): boolean => b.world === this || (b.world === null && b.type === BodyType.Static);
    if (!inWorld(joint.bodyA) || !inWorld(joint.bodyB)) throw new Error('joint bodies must be in this world');
    joint.world = this;
    this.joints.push(joint);
    if (!joint.collideConnected) {
      const key = pairKey(joint.bodyA.id, joint.bodyB.id);
      this.jointFilter.set(key, (this.jointFilter.get(key) ?? 0) + 1);
      const p = this.pairMap.get(key);
      if (p) {
        this.pairMap.delete(key);
        this.pairs = this.pairs.filter((q) => q !== p);
      }
    }
    joint.bodyA.wakeUp();
    joint.bodyB.wakeUp();
    return joint;
  }

  removeJoint(joint: Joint): void {
    const i = this.joints.indexOf(joint);
    if (i < 0) return;
    this.joints.splice(i, 1);
    joint.world = null;
    if (!joint.collideConnected) {
      const key = pairKey(joint.bodyA.id, joint.bodyB.id);
      const n = (this.jointFilter.get(key) ?? 1) - 1;
      if (n <= 0) this.jointFilter.delete(key);
      else this.jointFilter.set(key, n);
      if (joint.bodyA.proxyId >= 0) this.broadphase.touchProxy(joint.bodyA.proxyId);
    }
    joint.bodyA.wakeUp();
    joint.bodyB.wakeUp();
  }

  // ------------------------------------------------------------------
  // Stepping

  /** Advances the simulation by dt seconds (split into `settings.substeps` substeps). */
  step(dt: number): void {
    if (!(dt > 0)) return;
    const n = Math.max(1, Math.floor(this.settings.substeps));
    const h = dt / n;
    for (let i = 0; i < n; i++) this.singleStep(h);
    for (const b of this.bodies) {
      b.force.setZero();
      b.torque.setZero();
    }
    this.stepCount++;
  }

  private now(): number {
    return this.profile ? performance.now() : 0;
  }

  private singleStep(h: number): void {
    const t0 = this.now();
    this.updateBroadphase(h);
    const t1 = this.now();
    this.narrowphase();
    const t2 = this.now();
    this.solve(h);
    const t3 = this.now();
    this.time += h;
    if (this.profile) {
      this.stats.broadphaseMs = t1 - t0;
      this.stats.narrowphaseMs = t2 - t1;
      this.stats.solverMs = t3 - t2;
    }
  }

  /** A body takes part in collision detection this step if it is awake and not static. */
  private isActive(b: Body): boolean {
    if (b.type === BodyType.Static) return false;
    if (b.type === BodyType.Kinematic) return true;
    return !b.sleeping;
  }

  private computeBodyBounds(b: Body, h: number): void {
    b.getTransform(_t1);
    b.shape.computeBounds(_t1, b.aabb);
    if (b.type === BodyType.Static || h === 0) {
      b.motionBound = 0;
      return;
    }
    // Predicted motion this step, including gravity.
    _v.copy(b.linearVelocity);
    if (b.type === BodyType.Dynamic) _v.addScaled(this.gravity, b.gravityScale * h);
    _disp.copy(_v).scale(h);
    const radius = b.shape.boundingRadius() + b.localCenter.length();
    const angular = b.angularVelocity.length() * h * radius;
    b.motionBound = _disp.length() + angular;
    b.aabb.expandByDisplacement(_disp);
    b.aabb.expandByScalar(angular + this.settings.speculativeDistance * 0.5);
  }

  private canCollide(a: Body, b: Body): boolean {
    if (a === b) return false;
    if (a.type !== BodyType.Dynamic && b.type !== BodyType.Dynamic) return false;
    if (!shouldCollide(a.group, a.mask, b.group, b.mask)) return false;
    if (this.jointFilter.has(pairKey(a.id, b.id))) return false;
    return true;
  }

  private updateBroadphase(h: number): void {
    for (const b of this.bodies) {
      if (!this.isActive(b)) continue;
      this.computeBodyBounds(b, h);
      _disp.copy(b.linearVelocity).scale(h);
      this.broadphase.moveProxy(b.proxyId, b.aabb, _disp);
    }
    for (const b of this.movedStatic) {
      if (b.world !== this) continue;
      this.computeBodyBounds(b, h);
      _disp.setZero();
      this.broadphase.moveProxy(b.proxyId, b.aabb, _disp);
      this.broadphase.touchProxy(b.proxyId);
    }
    this.movedStatic.clear();
    this.pendingNewPairs = false;
    this.broadphase.updatePairs((idA, idB) => {
      const key = pairKey(idA, idB);
      if (this.pairMap.has(key)) return;
      let a = this.bodyById.get(idA)!;
      let b = this.bodyById.get(idB)!;
      if (!this.canCollide(a, b)) return;
      if (a.id > b.id) {
        const t = a;
        a = b;
        b = t;
      }
      const pair = new ContactPair(a, b, key);
      this.pairMap.set(key, pair);
      this.pairs.push(pair);
      this.pendingNewPairs = true;
    });
    if (this.pendingNewPairs) this.pairs.sort((p, q) => p.key - q.key);
  }

  private narrowphase(): void {
    const s = this.settings;
    let removed = false;
    for (const pair of this.pairs) {
      const a = pair.bodyA, b = pair.bodyB;
      if (!this.broadphase.testOverlap(a.proxyId, b.proxyId)) {
        if (pair.touching && this.onContactEnd) this.onContactEnd(pair);
        this.pairMap.delete(pair.key);
        removed = true;
        continue;
      }
      if (!this.isActive(a) && !this.isActive(b)) continue;
      if (!a.aabb.overlaps(b.aabb)) {
        if (pair.hasContacts) {
          const was = pair.touching;
          pair.clear();
          if (was && this.onContactEnd) this.onContactEnd(pair);
        }
        continue;
      }
      const margin = Math.min(s.maxSpeculativeDistance, s.speculativeDistance + a.motionBound + b.motionBound);
      this.collector.clear();
      collideShapes(a.shape, a.getTransform(_t1), b.shape, b.getTransform(_t2), margin, this.collector);
      pair.update(
        this.collector.manifolds, this.collector.count,
        mixFriction(a.friction, b.friction), mixRestitution(a.restitution, b.restitution),
        s.warmStarting,
      );
      if (pair.touching && !pair.wasTouching && this.onContactBegin) this.onContactBegin(pair);
      else if (!pair.touching && pair.wasTouching && this.onContactEnd) this.onContactEnd(pair);
    }
    if (removed) this.pairs = this.pairs.filter((p) => this.pairMap.get(p.key) === p);
  }

  private solve(h: number): void {
    const s = this.settings;
    const bodies = this.bodies;
    const n = bodies.length;
    const uf = this.uf;
    uf.reset(n);
    // Kinematic bodies that move wake what they touch.
    for (const pair of this.pairs) {
      if (!pair.hasContacts) continue;
      const a = pair.bodyA, b = pair.bodyB;
      if (a.type === BodyType.Dynamic && b.type === BodyType.Dynamic) uf.union(a.index, b.index);
      else if (a.type === BodyType.Kinematic && b.sleeping && isMoving(a)) b.wakeUp();
      else if (b.type === BodyType.Kinematic && a.sleeping && isMoving(b)) a.wakeUp();
    }
    for (const j of this.joints) {
      if (!j.enabled) continue;
      if (j.bodyA.type === BodyType.Dynamic && j.bodyB.type === BodyType.Dynamic) uf.union(j.bodyA.index, j.bodyB.index);
    }
    // Gather islands in body order.
    let islandCount = 0;
    for (const b of bodies) b.islandRoot = -1;
    const rootToIsland = new Map<number, WorldIsland>();
    for (let i = 0; i < n; i++) {
      const b = bodies[i];
      if (b.type !== BodyType.Dynamic) continue;
      const root = uf.find(i);
      let isl = rootToIsland.get(root);
      if (!isl) {
        isl = this.islandPool[islandCount] ?? (this.islandPool[islandCount] = new Island());
        isl.clear();
        islandCount++;
        rootToIsland.set(root, isl);
      }
      b.islandRoot = root;
      isl.bodies.push(b);
    }
    for (const pair of this.pairs) {
      if (!pair.hasContacts) continue;
      const d = pair.bodyA.type === BodyType.Dynamic ? pair.bodyA : pair.bodyB;
      if (d.type !== BodyType.Dynamic) continue;
      rootToIsland.get(d.islandRoot)!.pairs.push(pair);
    }
    for (const j of this.joints) {
      if (!j.enabled) continue;
      const d = j.bodyA.type === BodyType.Dynamic ? j.bodyA : j.bodyB;
      if (d.type !== BodyType.Dynamic) continue;
      rootToIsland.get(d.islandRoot)!.joints.push(j);
    }
    let awake = 0;
    let points = 0;
    let manifolds = 0;
    for (let k = 0; k < islandCount; k++) {
      const isl = this.islandPool[k];
      let anyAwake = false;
      for (const b of isl.bodies) {
        if (!b.sleeping) {
          anyAwake = true;
          break;
        }
      }
      if (!anyAwake) continue;
      for (const b of isl.bodies) {
        if (b.sleeping) b.wakeUp();
      }
      awake += isl.bodies.length;
      for (const p of isl.pairs) {
        manifolds += p.manifolds.length;
        points += p.pointCount;
      }
      this.solveIsland(isl, h);
      // Sleep check.
      if (s.allowSleep) {
        let minSleep = Infinity;
        for (const b of isl.bodies) {
          if (!b.allowSleep) minSleep = 0;
          else minSleep = Math.min(minSleep, b.sleepTime);
        }
        if (minSleep >= s.timeToSleep) {
          for (const b of isl.bodies) b.sleep();
        }
      }
    }
    // Kinematic bodies move by their velocity.
    for (const b of bodies) {
      if (b.type !== BodyType.Kinematic) continue;
      b.worldCenter.addScaled(b.linearVelocity, h);
      b.rotation.integrate(b.angularVelocity, h);
      b.syncPosition();
    }
    this.islandCount = islandCount;
    const st = this.stats;
    st.bodies = n;
    st.awakeBodies = awake;
    st.pairs = this.pairs.length;
    st.manifolds = manifolds;
    st.contactPoints = points;
    st.islands = islandCount;
  }

  private solveIsland(isl: WorldIsland, h: number): void {
    const s = this.settings;
    const g = this.gravity;
    // Integrate velocities.
    for (const b of isl.bodies) {
      b.updateInertia();
      const v = b.linearVelocity, w = b.angularVelocity;
      v.addScaled(g, b.gravityScale * h).addScaled(b.force, b.invMass * h);
      b.invInertiaWorld.mulVec(b.torque, _v);
      w.addScaled(_v, h);
      if (b.linearDamping > 0) v.scale(1 / (1 + h * b.linearDamping));
      if (b.angularDamping > 0) w.scale(1 / (1 + h * b.angularDamping));
    }
    const solver = this.contactSolver;
    solver.setPairs(isl.pairs);
    solver.prepare(h, s);
    for (const j of isl.joints) j.prepare(h, s);
    if (s.warmStarting) {
      for (const j of isl.joints) j.warmStart();
      solver.warmStart();
    }
    for (let it = 0; it < s.velocityIterations; it++) {
      for (const j of isl.joints) j.solveVelocity();
      solver.solveVelocities((it & 1) === 1);
    }
    solver.applyRestitution(s.restitutionThreshold);
    for (const b of isl.bodies) {
      b.pseudoLinear.setZero();
      b.pseudoAngular.setZero();
    }
    for (let it = 0; it < s.positionIterations; it++) solver.solvePositions();
    // Integrate positions.
    // Limit rotation to a quarter turn per step: the solver works with
    // linearized motion, which is poor beyond that.
    const maxV = s.maxLinearSpeed, maxW = Math.min(s.maxAngularSpeed, (0.25 * Math.PI) / h);
    const linSleep = s.sleepLinearVelocity * s.sleepLinearVelocity;
    const angSleep = s.sleepAngularVelocity * s.sleepAngularVelocity;
    for (const b of isl.bodies) {
      const v = b.linearVelocity, w = b.angularVelocity;
      const vl = v.lengthSq();
      if (vl > maxV * maxV) v.scale(maxV / Math.sqrt(vl));
      const wl = w.lengthSq();
      if (wl > maxW * maxW) w.scale(maxW / Math.sqrt(wl));
      // Real velocity plus the split-impulse correction for this step.
      _v.addVectors(v, b.pseudoLinear);
      b.worldCenter.addScaled(_v, h);
      _v.addVectors(w, b.pseudoAngular);
      b.rotation.integrate(_v, h);
      b.syncPosition();
      b.updateInertia();
      if (v.lengthSq() < linSleep && w.lengthSq() < angSleep) b.sleepTime += h;
      else b.sleepTime = 0;
    }
  }

  // ------------------------------------------------------------------
  // Queries

  /** Closest body hit by the segment from -> to. */
  raycast(from: Vec3, to: Vec3, filter?: QueryFilter): RaycastHit | null {
    return raycastClosest(this, from, to, filter);
  }

  /** All bodies hit by the segment, nearest first. */
  raycastAll(from: Vec3, to: Vec3, filter?: QueryFilter): RaycastHit[] {
    return raycastAll(this, from, to, filter);
  }

  /** First body a convex shape touches when swept from -> to. */
  shapeCast(shape: ConvexShape, rotation: Quat, from: Vec3, to: Vec3, filter?: QueryFilter): ShapeCastHit | null {
    return shapeCast(this, shape, rotation, from, to, filter);
  }

  /** Bodies whose bounds overlap the box (broadphase only). */
  queryAABB(box: AABB, filter?: QueryFilter): Body[] {
    return overlapAABB(this, box, filter);
  }

  /** Bodies that intersect the shape at the given transform. */
  overlap(shape: Shape, transform: Transform, filter?: QueryFilter): Body[] {
    return overlapShape(this, shape, transform, filter);
  }

  // ------------------------------------------------------------------
  // Determinism

  /** Captures the dynamic state (see WorldSnapshot). */
  saveSnapshot(): WorldSnapshot {
    return saveSnapshot(this);
  }

  /** Restores a snapshot taken from a world built the same way. */
  restoreSnapshot(snap: WorldSnapshot): void {
    restoreSnapshot(this, snap);
  }

  /** Hash of all body states; equal hashes mean bit-identical states. */
  stateHash(): string {
    return stateHash(this);
  }

  /** Replaces the contact pairs (used by snapshot restore). */
  replacePairs(pairs: ContactPair[]): void {
    this.pairMap.clear();
    for (const p of pairs) this.pairMap.set(p.key, p);
    this.pairs = [...pairs].sort((a, b) => a.key - b.key);
    this.movedStatic.clear();
  }

  // ------------------------------------------------------------------
  // Inspection

  /** All contact pairs that currently have contact points. */
  getContacts(): ContactPair[] {
    return this.pairs.filter((p) => p.hasContacts);
  }

  getPair(a: Body, b: Body): ContactPair | undefined {
    return this.pairMap.get(pairKey(a.id, b.id));
  }

  /** Bodies that are awake and dynamic. */
  get awakeBodyCount(): number {
    let n = 0;
    for (const b of this.bodies) if (b.type === BodyType.Dynamic && !b.sleeping) n++;
    return n;
  }
}

function isMoving(b: Body): boolean {
  return b.linearVelocity.lengthSq() > 0 || b.angularVelocity.lengthSq() > 0;
}
