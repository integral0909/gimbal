import { Vec3 } from '../math/vec3.js';
import { AABB } from '../math/aabb.js';
import { ContactManifold, ContactPair, ContactPoint, pairKey } from './contact.js';
import type { Body } from './body.js';
import type { World } from './world.js';

type V3 = [number, number, number];

export interface BodySnapshot {
  id: number;
  position: V3;
  /** Center of mass; stored separately because it is the integrated quantity. */
  center: V3;
  rotation: [number, number, number, number];
  linearVelocity: V3;
  angularVelocity: V3;
  sleeping: boolean;
  sleepTime: number;
  motionBound: number;
  /** Tight bounds used by the narrowphase, and the broadphase fat AABB. */
  aabb: [number, number, number, number, number, number];
  fatAabb: [number, number, number, number, number, number];
}

export interface PointSnapshot {
  id: number;
  position: V3;
  localA: V3;
  localB: V3;
  separation: number;
  normalImpulse: number;
  tangentImpulse1: number;
  tangentImpulse2: number;
  persisted: boolean;
}

export interface ManifoldSnapshot {
  subKey: number;
  normal: V3;
  friction: number;
  restitution: number;
  points: PointSnapshot[];
}

export interface PairSnapshot {
  a: number;
  b: number;
  touching: boolean;
  wasTouching: boolean;
  manifolds: ManifoldSnapshot[];
}

/**
 * Dynamic state of a world: poses, velocities, sleep state, broadphase
 * boxes, cached contacts with their impulses, and joint impulses. It does
 * not hold shapes or the list of bodies and joints, so it must be restored
 * into a world built the same way (same bodies in the same order, same
 * joints). All values are plain numbers, so JSON round trips are exact.
 */
export interface WorldSnapshot {
  version: 1;
  time: number;
  stepCount: number;
  bodies: BodySnapshot[];
  pairs: PairSnapshot[];
  joints: number[][];
}

const v3 = (v: Vec3): V3 => [v.x, v.y, v.z];
const box6 = (b: AABB): [number, number, number, number, number, number] => [b.min.x, b.min.y, b.min.z, b.max.x, b.max.y, b.max.z];

export function saveSnapshot(world: World): WorldSnapshot {
  const bodies: BodySnapshot[] = world.bodies.map((b) => ({
    id: b.id,
    position: v3(b.position),
    center: v3(b.worldCenter),
    rotation: [b.rotation.x, b.rotation.y, b.rotation.z, b.rotation.w],
    linearVelocity: v3(b.linearVelocity),
    angularVelocity: v3(b.angularVelocity),
    sleeping: b.sleeping,
    sleepTime: b.sleepTime,
    motionBound: b.motionBound,
    aabb: box6(b.aabb),
    fatAabb: box6(world.broadphase.getFatAABB(b.proxyId)),
  }));
  const pairs: PairSnapshot[] = world.pairs.map((p) => ({
    a: p.bodyA.id,
    b: p.bodyB.id,
    touching: p.touching,
    wasTouching: p.wasTouching,
    manifolds: p.manifolds.map((m) => ({
      subKey: m.subKey,
      normal: v3(m.normal),
      friction: m.friction,
      restitution: m.restitution,
      points: m.points.slice(0, m.count).map((q) => ({
        id: q.id,
        position: v3(q.position),
        localA: v3(q.localA),
        localB: v3(q.localB),
        separation: q.separation,
        normalImpulse: q.normalImpulse,
        tangentImpulse1: q.tangentImpulse1,
        tangentImpulse2: q.tangentImpulse2,
        persisted: q.persisted,
      })),
    })),
  }));
  return {
    version: 1,
    time: world.time,
    stepCount: world.stepCount,
    bodies,
    pairs,
    joints: world.joints.map((j) => j.getImpulses()),
  };
}

export function restoreSnapshot(world: World, snap: WorldSnapshot): void {
  if (snap.version !== 1) throw new Error('unsupported snapshot version');
  if (snap.bodies.length !== world.bodies.length) throw new Error('snapshot body count does not match the world');
  if (snap.joints.length !== world.joints.length) throw new Error('snapshot joint count does not match the world');
  const byId = new Map<number, Body>();
  for (const b of world.bodies) byId.set(b.id, b);
  const bp = world.broadphase;
  // Rebuild the broadphase from the saved fat boxes, in body order.
  for (const b of world.bodies) bp.destroyProxy(b.proxyId);
  const fat = new AABB();
  for (const s of snap.bodies) {
    const b = byId.get(s.id);
    if (!b) throw new Error(`snapshot has unknown body id ${s.id}`);
    b.position.set(s.position[0], s.position[1], s.position[2]);
    b.rotation.set(s.rotation[0], s.rotation[1], s.rotation[2], s.rotation[3]);
    b.linearVelocity.set(s.linearVelocity[0], s.linearVelocity[1], s.linearVelocity[2]);
    b.angularVelocity.set(s.angularVelocity[0], s.angularVelocity[1], s.angularVelocity[2]);
    b.force.setZero();
    b.torque.setZero();
    b.sleeping = s.sleeping;
    b.sleepTime = s.sleepTime;
    b.motionBound = s.motionBound;
    b.aabb.setValues(s.aabb[0], s.aabb[1], s.aabb[2], s.aabb[3], s.aabb[4], s.aabb[5]);
    b.worldCenter.set(s.center[0], s.center[1], s.center[2]);
    b.updateInertia();
    fat.setValues(s.fatAabb[0], s.fatAabb[1], s.fatAabb[2], s.fatAabb[3], s.fatAabb[4], s.fatAabb[5]);
    b.proxyId = bp.createProxyWithFatAABB(fat, b.id);
  }
  // Contacts.
  const pairs: ContactPair[] = [];
  for (const ps of snap.pairs) {
    const a = byId.get(ps.a), b = byId.get(ps.b);
    if (!a || !b) throw new Error('snapshot pair refers to an unknown body');
    const pair = new ContactPair(a, b, pairKey(a.id, b.id));
    pair.touching = ps.touching;
    pair.wasTouching = ps.wasTouching;
    for (const ms of ps.manifolds) {
      const m = new ContactManifold();
      m.subKey = ms.subKey;
      m.normal.set(ms.normal[0], ms.normal[1], ms.normal[2]);
      Vec3.computeBasis(m.normal, m.tangent1, m.tangent2);
      m.friction = ms.friction;
      m.restitution = ms.restitution;
      for (const qs of ms.points) {
        const q = new ContactPoint();
        q.id = qs.id;
        q.position.set(qs.position[0], qs.position[1], qs.position[2]);
        q.localA.set(qs.localA[0], qs.localA[1], qs.localA[2]);
        q.localB.set(qs.localB[0], qs.localB[1], qs.localB[2]);
        q.separation = qs.separation;
        q.normalImpulse = qs.normalImpulse;
        q.tangentImpulse1 = qs.tangentImpulse1;
        q.tangentImpulse2 = qs.tangentImpulse2;
        q.persisted = qs.persisted;
        m.points.push(q);
      }
      m.count = m.points.length;
      pair.manifolds.push(m);
    }
    pairs.push(pair);
  }
  world.replacePairs(pairs);
  world.joints.forEach((j, i) => j.setImpulses(snap.joints[i]));
  world.time = snap.time;
  world.stepCount = snap.stepCount;
}

/**
 * 64-bit FNV-1a hash (as 16 hex digits) over the exact bits of every body's
 * position, rotation, velocities and sleep flag, in body order. Two runs give
 * the same hash only if they are bit-identical.
 */
export function stateHash(world: World): string {
  const buf = new DataView(new ArrayBuffer(8));
  // Two 32-bit lanes with different offsets stand in for one 64-bit state.
  let h1 = 0x811c9dc5 | 0;
  let h2 = 0x050c5d1f | 0;
  const mix = (x: number): void => {
    buf.setFloat64(0, x === 0 ? 0 : x); // fold -0 into 0
    for (let i = 0; i < 8; i++) {
      const byte = buf.getUint8(i);
      h1 = Math.imul(h1 ^ byte, 0x01000193);
      h2 = Math.imul(h2 ^ byte, 0x01000193) ^ (h1 >>> 7);
    }
  };
  for (const b of world.bodies) {
    mix(b.id);
    mix(b.position.x); mix(b.position.y); mix(b.position.z);
    mix(b.worldCenter.x); mix(b.worldCenter.y); mix(b.worldCenter.z);
    mix(b.rotation.x); mix(b.rotation.y); mix(b.rotation.z); mix(b.rotation.w);
    mix(b.linearVelocity.x); mix(b.linearVelocity.y); mix(b.linearVelocity.z);
    mix(b.angularVelocity.x); mix(b.angularVelocity.y); mix(b.angularVelocity.z);
    mix(b.sleeping ? 1 : 0);
  }
  const hex = (n: number): string => (n >>> 0).toString(16).padStart(8, '0');
  return hex(h1) + hex(h2);
}
