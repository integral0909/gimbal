// Demo scenes. This module has no DOM code, so the headless test can build
// and step every scene in Node.

import { Vec3 } from '../../src/math/vec3.js';
import { Quat } from '../../src/math/quat.js';
import { Random } from '../../src/math/random.js';
import { BoxShape } from '../../src/shapes/box.js';
import { SphereShape } from '../../src/shapes/sphere.js';
import { CapsuleShape } from '../../src/shapes/capsule.js';
import { CylinderShape } from '../../src/shapes/cylinder.js';
import { ConvexHullShape } from '../../src/shapes/convex-hull.js';
import { CompoundShape } from '../../src/shapes/compound.js';
import { TriangleMeshShape } from '../../src/shapes/triangle-mesh.js';
import { HeightfieldShape } from '../../src/shapes/heightfield.js';
import type { Shape } from '../../src/shapes/shape.js';
import { Transform } from '../../src/math/transform.js';
import { World } from '../../src/dynamics/world.js';
import { Body, BodyType } from '../../src/dynamics/body.js';
import type { BodyOptions } from '../../src/dynamics/body.js';
import { HingeJoint } from '../../src/joints/hinge.js';
import { ConeTwistJoint } from '../../src/joints/cone-twist.js';
import { BallSocketJoint } from '../../src/joints/ball-socket.js';
import { DistanceJoint } from '../../src/joints/distance.js';

export interface SceneInput {
  /** -1 .. 1, forward/backward (car scene). */
  throttle: number;
  /** -1 .. 1, left/right (car scene). */
  steer: number;
}

export interface CameraHint {
  target: Vec3;
  distance: number;
  yaw: number;
  pitch: number;
}

export interface SceneInstance {
  world: World;
  camera: CameraHint;
  /** Called before every physics step. */
  update?(dt: number, input: SceneInput): void;
  /** Short status text for the overlay. */
  info?(): string;
  /** Body the camera should follow. */
  follow?: Body;
}

export interface SceneDef {
  id: string;
  name: string;
  description: string;
  build(): SceneInstance;
}

export type Color = [number, number, number];

export interface BodyLook {
  color: Color;
}

const PALETTE: Color[] = [
  [0.85, 0.42, 0.3], [0.3, 0.55, 0.8], [0.9, 0.75, 0.3], [0.45, 0.7, 0.45],
  [0.7, 0.45, 0.75], [0.85, 0.6, 0.45], [0.4, 0.75, 0.75], [0.8, 0.8, 0.8],
];
const GROUND: Color = [0.55, 0.57, 0.55];

function look(color: Color): BodyLook {
  return { color };
}

function add(w: World, opts: BodyOptions, color: Color): Body {
  return w.addBody({ ...opts, userData: look(color) });
}

function ground(w: World, size = 60): Body {
  return add(w, { shape: new BoxShape(new Vec3(size, 0.5, size)), type: BodyType.Static, position: new Vec3(0, -0.5, 0), friction: 0.8 }, GROUND);
}

// ---------------------------------------------------------------------------

function pyramidScene(): SceneInstance {
  const w = new World();
  ground(w);
  const layers = 15;
  const h = 0.5;
  const shape = new BoxShape(new Vec3(h, h, h));
  for (let row = 0; row < layers; row++) {
    const count = layers - row;
    for (let i = 0; i < count; i++) {
      const x = (i - (count - 1) / 2) * (2 * h + 0.02);
      add(w, { shape, position: new Vec3(x, h + row * 2 * h, 0) }, PALETTE[row % PALETTE.length]);
    }
  }
  return { world: w, camera: { target: new Vec3(0, 6, 0), distance: 30, yaw: 0.3, pitch: 0.25 } };
}

function stacksScene(): SceneInstance {
  const w = new World();
  ground(w);
  const box = new BoxShape(new Vec3(0.5, 0.5, 0.5));
  for (let i = 0; i < 10; i++) add(w, { shape: box, position: new Vec3(-6, 0.5 + i, 0) }, PALETTE[i % 8]);
  // Alternating long boxes (a "Jenga" style tower).
  const plank = new BoxShape(new Vec3(1.2, 0.2, 0.4));
  for (let i = 0; i < 12; i++) {
    const rot = Quat.fromAxisAngle(new Vec3(0, 1, 0), (i % 2) * Math.PI / 2);
    for (const off of [-0.8, 0, 0.8]) {
      // Even layers run along x (side by side in z), odd layers along z.
      const p = i % 2 ? new Vec3(-2 + off, 0.2 + i * 0.4, 0) : new Vec3(-2, 0.2 + i * 0.4, off);
      add(w, { shape: plank, position: p, rotation: rot }, PALETTE[(i + 3) % 8]);
    }
  }
  const cyl = new CylinderShape(0.5, 0.4);
  for (let i = 0; i < 8; i++) add(w, { shape: cyl, position: new Vec3(2, 0.4 + i * 0.8, 0) }, PALETTE[(i + 1) % 8]);
  const pts: Vec3[] = [];
  for (let k = 0; k < 8; k++) {
    const a = (k / 8) * Math.PI * 2;
    pts.push(new Vec3(Math.cos(a) * 0.6, -0.3, Math.sin(a) * 0.6), new Vec3(Math.cos(a + 0.4) * 0.45, 0.3, Math.sin(a + 0.4) * 0.45));
  }
  const hull = new ConvexHullShape(pts);
  for (let i = 0; i < 8; i++) add(w, { shape: hull, position: new Vec3(5.5, 0.3 + i * 0.6, 0) }, PALETTE[(i + 5) % 8]);
  return { world: w, camera: { target: new Vec3(0, 4, 0), distance: 22, yaw: 0.2, pitch: 0.3 } };
}

function dominoScene(): SceneInstance {
  const w = new World();
  ground(w);
  const domino = new BoxShape(new Vec3(0.08, 0.5, 0.25));
  let first: Body | null = null;
  const n = 90;
  let t = 4;
  for (let i = 0; i < n; i++) {
    // Archimedean spiral r = 0.75 t, with a constant 0.5 m step along the curve.
    if (i > 0) t += 0.5 / (0.75 * Math.sqrt(1 + t * t));
    const r = 0.75 * t;
    const angle = t;
    const x = r * Math.cos(angle), z = r * Math.sin(angle);
    // Face along the tangent.
    const tx = Math.cos(angle) - t * Math.sin(angle), tz = Math.sin(angle) + t * Math.cos(angle);
    const yaw = Math.atan2(-tz, tx);
    const b = add(w, { shape: domino, position: new Vec3(x, 0.5, z), rotation: Quat.fromAxisAngle(new Vec3(0, 1, 0), yaw), friction: 0.6 }, PALETTE[i % 8]);
    if (!first) first = b;
  }
  if (first) {
    // Tip the first domino toward the second.
    const push = first.rotation.rotate(new Vec3(1, 0, 0), new Vec3()).scale(2);
    first.applyImpulse(push.scale(first.mass), first.localToWorld(new Vec3(0, 0.45, 0), new Vec3()));
  }
  return { world: w, camera: { target: new Vec3(0, 0, 0), distance: 26, yaw: 0.4, pitch: 0.9 } };
}

/** Builds a capsule ragdoll standing at `root` (feet at root.y). */
export function buildRagdoll(w: World, root: Vec3, color: Color): Body[] {
  const parts: Body[] = [];
  const at = (x: number, y: number, z: number): Vec3 => new Vec3(root.x + x, root.y + y, root.z + z);
  const horiz = Quat.fromAxisAngle(new Vec3(0, 0, 1), Math.PI / 2);
  const part = (shape: Shape, p: Vec3, rot?: Quat): Body => {
    const b = add(w, { shape, position: p, rotation: rot, density: 1000, angularDamping: 0.2, linearDamping: 0.05 }, color);
    parts.push(b);
    return b;
  };
  const pelvis = part(new CapsuleShape(0.12, 0.08), at(0, 1.0, 0), horiz);
  const torso = part(new CapsuleShape(0.15, 0.17), at(0, 1.38, 0));
  const head = part(new SphereShape(0.12), at(0, 1.84, 0));
  const upperArmR = part(new CapsuleShape(0.055, 0.12), at(0.37, 1.55, 0), horiz);
  const lowerArmR = part(new CapsuleShape(0.05, 0.12), at(0.72, 1.55, 0), horiz);
  const upperArmL = part(new CapsuleShape(0.055, 0.12), at(-0.37, 1.55, 0), horiz);
  const lowerArmL = part(new CapsuleShape(0.05, 0.12), at(-0.72, 1.55, 0), horiz);
  const thighR = part(new CapsuleShape(0.08, 0.16), at(0.13, 0.68, 0));
  const shinR = part(new CapsuleShape(0.065, 0.16), at(0.13, 0.25, 0));
  const thighL = part(new CapsuleShape(0.08, 0.16), at(-0.13, 0.68, 0));
  const shinL = part(new CapsuleShape(0.065, 0.16), at(-0.13, 0.25, 0));
  const up = new Vec3(0, 1, 0), down = new Vec3(0, -1, 0);
  const f = 2; // joint friction (N m)
  w.addJoint(new ConeTwistJoint(pelvis, torso, { anchor: at(0, 1.1, 0), twistAxis: up, swingSpan: 0.4, twistLower: -0.3, twistUpper: 0.3, friction: f }));
  w.addJoint(new ConeTwistJoint(torso, head, { anchor: at(0, 1.7, 0), twistAxis: up, swingSpan: 0.5, twistLower: -0.7, twistUpper: 0.7, friction: f }));
  w.addJoint(new ConeTwistJoint(torso, upperArmR, { anchor: at(0.2, 1.55, 0), twistAxis: new Vec3(1, 0, 0), swingSpan: 1.3, twistLower: -0.6, twistUpper: 0.6, friction: f }));
  w.addJoint(new ConeTwistJoint(torso, upperArmL, { anchor: at(-0.2, 1.55, 0), twistAxis: new Vec3(-1, 0, 0), swingSpan: 1.3, twistLower: -0.6, twistUpper: 0.6, friction: f }));
  w.addJoint(new HingeJoint(upperArmR, lowerArmR, { anchor: at(0.545, 1.55, 0), axis: up, lowerLimit: -2.2, upperLimit: 0 }));
  w.addJoint(new HingeJoint(upperArmL, lowerArmL, { anchor: at(-0.545, 1.55, 0), axis: up, lowerLimit: 0, upperLimit: 2.2 }));
  w.addJoint(new ConeTwistJoint(pelvis, thighR, { anchor: at(0.13, 0.9, 0), twistAxis: down, swingSpan: 0.9, twistLower: -0.3, twistUpper: 0.3, friction: f }));
  w.addJoint(new ConeTwistJoint(pelvis, thighL, { anchor: at(-0.13, 0.9, 0), twistAxis: down, swingSpan: 0.9, twistLower: -0.3, twistUpper: 0.3, friction: f }));
  w.addJoint(new HingeJoint(thighR, shinR, { anchor: at(0.13, 0.465, 0), axis: new Vec3(1, 0, 0), lowerLimit: 0, upperLimit: 2.3 }));
  w.addJoint(new HingeJoint(thighL, shinL, { anchor: at(-0.13, 0.465, 0), axis: new Vec3(1, 0, 0), lowerLimit: 0, upperLimit: 2.3 }));
  return parts;
}

function ragdollScene(): SceneInstance {
  const w = new World();
  ground(w);
  // Stairs.
  const step = new BoxShape(new Vec3(3, 0.25, 0.6));
  for (let i = 0; i < 8; i++) {
    add(w, { shape: step, type: BodyType.Static, position: new Vec3(0, 0.25 + i * 0.5, -i * 1.2) }, [0.6, 0.6, 0.58]);
  }
  const rng = new Random(3);
  for (let i = 0; i < 8; i++) {
    const root = new Vec3(rng.range(-2, 2), 5 + i * 2.2, -6 + rng.range(-1, 1));
    const parts = buildRagdoll(w, root, PALETTE[i % 8]);
    // Give each a little spin so they tumble differently.
    for (const p of parts) p.angularVelocity.set(rng.range(-1, 1), rng.range(-1, 1), rng.range(-1, 1));
  }
  return { world: w, camera: { target: new Vec3(0, 2, -3), distance: 16, yaw: 1.0, pitch: 0.25 } };
}

function bridgeScene(): SceneInstance {
  const w = new World();
  ground(w);
  // Plank anchors along a sagging parabola, each link exactly `link` long,
  // so the bridge hangs with some slack instead of being pulled taut.
  const n = 16, link = 1.05, span = 14, top = 4;
  const anchors = (sag: number): Vec3[] => {
    const pts = [new Vec3(-span / 2, top, 0)];
    const y = (x: number): number => top - sag * (1 - (2 * x / span) ** 2);
    for (let i = 0; i < n; i++) {
      const p = pts[pts.length - 1];
      // Step along x until the chord reaches the link length.
      let lo = p.x, hi = p.x + link;
      for (let k = 0; k < 50; k++) {
        const mid = (lo + hi) / 2;
        if (Math.hypot(mid - p.x, y(mid) - p.y) < link) lo = mid;
        else hi = mid;
      }
      pts.push(new Vec3(lo, y(lo), 0));
    }
    return pts;
  };
  let sLo = 0, sHi = 6;
  for (let k = 0; k < 60; k++) {
    const mid = (sLo + sHi) / 2;
    if (anchors(mid)[n].x > span / 2) sLo = mid;
    else sHi = mid;
  }
  const pts = anchors((sLo + sHi) / 2);
  const post = new BoxShape(new Vec3(0.3, top / 2, 1.2));
  const left = add(w, { shape: post, type: BodyType.Static, position: new Vec3(pts[0].x - 0.3, top / 2, 0) }, [0.5, 0.45, 0.4]);
  const right = add(w, { shape: post, type: BodyType.Static, position: new Vec3(pts[n].x + 0.3, top / 2, 0) }, [0.5, 0.45, 0.4]);
  const plank = new BoxShape(new Vec3(link / 2 - 0.02, 0.08, 1));
  let prev = left;
  for (let i = 0; i < n; i++) {
    const p0 = pts[i], p1 = pts[i + 1];
    const mid = Vec3.lerp(p0, p1, 0.5);
    const angle = Math.atan2(p1.y - p0.y, p1.x - p0.x);
    const b = add(w, { shape: plank, position: mid, rotation: Quat.fromAxisAngle(new Vec3(0, 0, 1), angle) }, PALETTE[(i % 2) + 2]);
    w.addJoint(new HingeJoint(prev, b, { anchor: p0, axis: new Vec3(0, 0, 1) }));
    prev = b;
  }
  w.addJoint(new HingeJoint(prev, right, { anchor: pts[n], axis: new Vec3(0, 0, 1) }));
  // Some loads.
  const box = new BoxShape(new Vec3(0.4, 0.4, 0.4));
  for (let i = 0; i < 6; i++) add(w, { shape: box, position: new Vec3(-4 + i * 1.6, 6 + i, 0) }, PALETTE[i % 8]);
  add(w, { shape: new SphereShape(0.6), position: new Vec3(0, 10, 0), density: 3000 }, PALETTE[6]);
  // A hanging chain of capsules from a beam, and a spring-hung box.
  const beam = add(w, { shape: new BoxShape(new Vec3(3, 0.15, 0.15)), type: BodyType.Static, position: new Vec3(0, 9, -5) }, [0.5, 0.45, 0.4]);
  const linkShape = new CapsuleShape(0.07, 0.18);
  let last: Body = beam;
  for (let i = 0; i < 14; i++) {
    const y = 9 - 0.15 - 0.25 - i * 0.5;
    const b = add(w, { shape: linkShape, position: new Vec3(-2, y, -5) }, PALETTE[i % 8]);
    w.addJoint(new BallSocketJoint(last, b, new Vec3(-2, y + 0.25, -5)));
    last = b;
  }
  last.applyImpulse(new Vec3(last.mass * 4, 0, last.mass * 2));
  const hung = add(w, { shape: new BoxShape(new Vec3(0.4, 0.4, 0.4)), position: new Vec3(2, 6, -5) }, PALETTE[1]);
  w.addJoint(new DistanceJoint(beam, hung, { anchorA: new Vec3(2, 8.85, -5), anchorB: new Vec3(2, 6.4, -5), length: 2.0, frequency: 1.2, dampingRatio: 0.1 }));
  return { world: w, camera: { target: new Vec3(0, 4, -1), distance: 22, yaw: 0.25, pitch: 0.25 } };
}

function carScene(): SceneInstance {
  const w = new World();
  const nx = 64, nz = 64, scale = 1.5;
  const heights: number[] = [];
  for (let j = 0; j < nz; j++) {
    for (let i = 0; i < nx; i++) {
      const x = (i - nx / 2) * scale, z = (j - nz / 2) * scale;
      const r = Math.hypot(x, z);
      const hills = 1.4 * Math.sin(x * 0.12) * Math.cos(z * 0.1) + 0.6 * Math.sin(x * 0.31 + z * 0.17);
      heights.push(r < 10 ? hills * (r / 10) : hills);
    }
  }
  const hf = new HeightfieldShape(heights, nx, nz, scale, scale);
  add(w, { shape: hf, type: BodyType.Static, friction: 0.9 }, [0.45, 0.6, 0.4]);
  const y0 = Math.max(0, hf.heightAt(0, 0)) + 1.2;
  const chassis = add(w, { shape: new BoxShape(new Vec3(1.1, 0.22, 0.55)), position: new Vec3(0, y0, 0), density: 400 }, [0.8, 0.25, 0.2]);
  const wheelShape = new CylinderShape(0.38, 0.14);
  const wheelRot = Quat.fromAxisAngle(new Vec3(1, 0, 0), Math.PI / 2);
  const hinges: Array<{ joint: HingeJoint; left: boolean }> = [];
  for (const [dx, dz] of [[0.8, 0.72], [0.8, -0.72], [-0.8, 0.72], [-0.8, -0.72]]) {
    const p = new Vec3(dx, y0 - 0.25, dz);
    const wheel = add(w, { shape: wheelShape, position: p, rotation: wheelRot, friction: 1.2, density: 500, angularDamping: 0.05 }, [0.15, 0.15, 0.17]);
    const joint = w.addJoint(new HingeJoint(chassis, wheel, { anchor: p, axis: new Vec3(0, 0, 1) }));
    hinges.push({ joint, left: dz < 0 });
  }
  // A few things to drive into.
  const crate = new BoxShape(new Vec3(0.4, 0.4, 0.4));
  for (let i = 0; i < 10; i++) {
    const x = 8 + (i % 3) * 0.85, z = -1 + Math.floor(i / 3) * 0.85;
    add(w, { shape: crate, position: new Vec3(x, Math.max(0, hf.heightAt(x, z)) + 0.5 + Math.floor(i / 9) * 0.8, z), density: 200 }, PALETTE[i % 8]);
  }
  return {
    world: w,
    camera: { target: chassis.position.clone(), distance: 12, yaw: -1.2, pitch: 0.35 },
    follow: chassis,
    update(_dt: number, input: SceneInput): void {
      const speed = -input.throttle * 18;
      for (const h of hinges) {
        const turn = h.left ? 1 - input.steer * 0.8 : 1 + input.steer * 0.8;
        h.joint.setMotor(speed * turn, input.throttle === 0 ? 40 : 900);
      }
    },
    info: () => `speed ${chassis.linearVelocity.length().toFixed(1)} m/s (W/S drive, A/D steer)`,
  };
}

function projectileScene(): SceneInstance {
  const w = new World();
  ground(w);
  const wallX = 6;
  const wallHalf = 0.025;
  add(w, { shape: new BoxShape(new Vec3(wallHalf, 3, 4)), type: BodyType.Static, position: new Vec3(wallX, 3, 0) }, [0.75, 0.75, 0.78]);
  const bullet = new SphereShape(0.05);
  const bullets: Body[] = [];
  const rng = new Random(11);
  let timer = 0;
  let fired = 0;
  let tunnelled = 0;
  const counted = new Set<Body>();
  return {
    world: w,
    camera: { target: new Vec3(3, 2.5, 0), distance: 14, yaw: 1.9, pitch: 0.2 },
    update(dt: number): void {
      timer += dt;
      if (timer >= 0.1) {
        timer = 0;
        const b = add(w, {
          shape: bullet,
          position: new Vec3(-6, rng.range(0.5, 5.5), rng.range(-3, 3)),
          linearVelocity: new Vec3(rng.range(150, 320), rng.range(-5, 5), rng.range(-5, 5)),
          density: 7800,
          restitution: 0.2,
        }, [0.95, 0.85, 0.2]);
        bullets.push(b);
        fired++;
        if (bullets.length > 60) {
          const old = bullets.shift()!;
          counted.delete(old);
          w.removeBody(old);
        }
      }
      // Drop bullets that bounced far away or fell off the ground.
      for (let i = bullets.length - 1; i >= 0; i--) {
        const b = bullets[i];
        if (b.position.y < -2 || Math.abs(b.position.x) > 50 || Math.abs(b.position.z) > 50) {
          bullets.splice(i, 1);
          counted.delete(b);
          w.removeBody(b);
        }
      }
      for (const b of bullets) {
        if (!counted.has(b) && b.position.x > wallX + wallHalf + 0.05 && Math.abs(b.position.z) < 4 && b.position.y < 6) {
          counted.add(b);
          tunnelled++;
        }
      }
    },
    info: () => `fired ${fired}, passed through the wall ${tunnelled}`,
  };
}

function pileScene(): SceneInstance {
  const w = new World();
  // A bowl made of a triangle mesh.
  const n = 24, size = 24;
  const verts: number[] = [];
  const idx: number[] = [];
  for (let j = 0; j <= n; j++) {
    for (let i = 0; i <= n; i++) {
      const x = (i / n - 0.5) * size, z = (j / n - 0.5) * size;
      verts.push(x, 0.035 * (x * x + z * z), z);
    }
  }
  for (let j = 0; j < n; j++) {
    for (let i = 0; i < n; i++) {
      const a = j * (n + 1) + i, b = a + 1, c = a + n + 1, d = c + 1;
      idx.push(a, c, b, b, c, d);
    }
  }
  add(w, { shape: new TriangleMeshShape(verts, idx), type: BodyType.Static, friction: 0.6 }, [0.55, 0.55, 0.6]);
  const rng = new Random(5);
  const hullPts = Array.from({ length: 10 }, () => new Vec3(rng.range(-0.4, 0.4), rng.range(-0.4, 0.4), rng.range(-0.4, 0.4)));
  const table = new CompoundShape([
    { shape: new BoxShape(new Vec3(0.6, 0.06, 0.4)), transform: new Transform(new Vec3(0, 0.3, 0)) },
    { shape: new CylinderShape(0.05, 0.25), transform: new Transform(new Vec3(0.5, 0, 0.3)) },
    { shape: new CylinderShape(0.05, 0.25), transform: new Transform(new Vec3(-0.5, 0, 0.3)) },
    { shape: new CylinderShape(0.05, 0.25), transform: new Transform(new Vec3(0.5, 0, -0.3)) },
    { shape: new CylinderShape(0.05, 0.25), transform: new Transform(new Vec3(-0.5, 0, -0.3)) },
  ]);
  const dumbbell = new CompoundShape([
    { shape: new SphereShape(0.25), transform: new Transform(new Vec3(-0.45, 0, 0)) },
    { shape: new SphereShape(0.25), transform: new Transform(new Vec3(0.45, 0, 0)) },
    { shape: new CapsuleShape(0.08, 0.35), transform: new Transform(new Vec3(), Quat.fromAxisAngle(new Vec3(0, 0, 1), Math.PI / 2)) },
  ]);
  const shapes: Shape[] = [
    new BoxShape(new Vec3(0.35, 0.35, 0.35)), new SphereShape(0.35), new CapsuleShape(0.2, 0.3),
    new CylinderShape(0.3, 0.25), new ConvexHullShape(hullPts), table, dumbbell, new BoxShape(new Vec3(0.6, 0.15, 0.3)),
  ];
  for (let i = 0; i < 160; i++) {
    add(w, {
      shape: shapes[i % shapes.length],
      position: new Vec3(rng.range(-4, 4), 4 + i * 0.25, rng.range(-4, 4)),
      rotation: Quat.fromEuler(rng.range(-3, 3), rng.range(-3, 3), rng.range(-3, 3)),
    }, PALETTE[i % 8]);
  }
  return { world: w, camera: { target: new Vec3(0, 2, 0), distance: 24, yaw: 0.5, pitch: 0.55 } };
}

export const SCENES: SceneDef[] = [
  { id: 'pyramid', name: 'Box pyramid', description: '120 boxes in a 15 layer pyramid.', build: pyramidScene },
  { id: 'stacks', name: 'Stacks', description: 'Towers of boxes, planks, cylinders and hulls.', build: stacksScene },
  { id: 'dominoes', name: 'Dominoes', description: 'A spiral of 90 dominoes.', build: dominoScene },
  { id: 'ragdolls', name: 'Ragdolls', description: 'Capsule ragdolls with cone-twist and hinge joints falling down stairs.', build: ragdollScene },
  { id: 'bridge', name: 'Bridge and chain', description: 'A hinged plank bridge, a ball-socket chain and a spring.', build: bridgeScene },
  { id: 'car', name: 'Car on terrain', description: 'Four motorized hinge wheels on a heightfield.', build: carScene },
  { id: 'projectiles', name: 'Fast projectiles', description: 'Small spheres at 150 to 320 m/s against a 5 cm wall.', build: projectileScene },
  { id: 'pile', name: 'Mixed pile in a bowl', description: 'Primitives, hulls and compounds dropped into a triangle mesh bowl.', build: pileScene },
];
