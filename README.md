# gimbal

gimbal is a 3D rigid-body physics engine written in TypeScript. It has no
runtime dependencies. It runs in Node and in the browser. The repository also
contains a browser demo with its own small WebGL2 renderer.

The engine covers the usual parts of a game-style physics library:
collision shapes, a broadphase, contact generation, a sequential impulse
solver with joints, sleeping, continuous collision for fast bodies, scene
queries, and deterministic stepping with snapshots.

## Example

```ts
import { World, BodyType, BoxShape, SphereShape, HingeJoint, Vec3 } from 'gimbal';

const world = new World({ gravity: new Vec3(0, -9.81, 0) });

// A static floor and a ball dropped from 5 m.
world.addBody({ shape: new BoxShape(new Vec3(20, 0.5, 20)), type: BodyType.Static, position: new Vec3(0, -0.5, 0) });
const ball = world.addBody({ shape: new SphereShape(0.5), position: new Vec3(0, 5, 0), restitution: 0.5 });

// A door on a hinge.
const frame = world.addBody({ shape: new BoxShape(new Vec3(0.1, 1, 0.1)), type: BodyType.Static, position: new Vec3(3, 1, 0) });
const door = world.addBody({ shape: new BoxShape(new Vec3(0.5, 1, 0.05)), position: new Vec3(3.6, 1, 0) });
world.addJoint(new HingeJoint(frame, door, { anchor: new Vec3(3.1, 1, 0), axis: new Vec3(0, 1, 0), lowerLimit: -1.5, upperLimit: 1.5 }));
door.applyImpulse(new Vec3(0, 0, door.mass * 2), new Vec3(4, 1, 0));

for (let i = 0; i < 300; i++) world.step(1 / 60);

console.log(ball.position.y.toFixed(2)); // 0.50
const hit = world.raycast(new Vec3(0, 10, 0), new Vec3(0, -10, 0));
console.log(hit?.body === ball, hit?.point.y.toFixed(3)); // true 1.000
```

Units are meters, kilograms and seconds. The default density is 1000 kg/m³.

## Running the demo

```sh
npm install
npm run demo          # builds demo/dist and serves it on http://localhost:8080/
```

`npm run demo:build` only builds. `node scripts/serve.mjs --port 9000 --timeout 600`
serves on another port and stops after the given number of seconds.

Scenes: box pyramid, stacks, dominoes, ragdolls, a hinge bridge with a chain
and a spring, a car on a heightfield, fast projectiles against a thin wall,
and a mixed pile in a triangle mesh bowl.

Controls: drag a body with the left mouse button to pull it (a drag joint).
Drag elsewhere to orbit, right drag or shift drag to pan, wheel to zoom.
Space throws a ball. In the car scene, W A S D drive. The panel has toggles
for contact points, AABBs, joints, sleep coloring and shadows.

## Features

- **Math**: `Vec3`, `Quat`, `Mat3`, `Mat4`, `Transform`, `AABB`. Instance
  methods mutate and do not allocate; static helpers return new objects.
- **Shapes**: sphere, box, capsule, cylinder, convex hull (built with
  quickhull, coplanar faces merged), compound, static triangle mesh with its
  own BVH, static heightfield. Mass, center of mass and inertia tensor for
  every solid shape.
- **Broadphase**: dynamic AABB tree with fat AABBs, surface area insertion
  and tree rotations; pair management; collision groups and masks.
- **Narrowphase**: special cases for sphere-sphere, sphere-box, sphere-capsule,
  capsule-capsule and box-box (separating axis test). GJK and EPA for all
  other convex pairs. Manifolds come from clipping the touching features of
  both shapes, so a box on a hull gets a full face of points.
- **Contact manifolds**: up to 4 points per manifold, matched across steps by
  feature id for warm starting.
- **Meshes**: triangle mesh and heightfield contacts per triangle, with
  internal-edge handling so bodies slide across triangle seams without bumps.
- **Solver**: semi-implicit Euler, sequential impulses with warm starting,
  two friction directions per point, restitution with a velocity threshold,
  split impulses for contact penetration, optional substeps.
- **Islands and sleeping**: islands from union-find over touching and jointed
  bodies; whole islands fall asleep and wake together.
- **Joints**: ball-socket, hinge (limits, motor), slider (limits, motor),
  fixed, distance (rigid, rope or spring), cone-twist (swing cone, twist
  limits, joint friction) and a drag joint for mouse picking.
- **Continuous collision**: speculative contacts. Bodies get contacts before
  they touch when they could reach each other within the step.
- **Queries**: closest raycast, all hits, convex shape cast, AABB and shape
  overlap.
- **Determinism**: the same inputs give bit-identical results on the same
  platform; `world.stateHash()` and `world.saveSnapshot()` /
  `restoreSnapshot()`.

## Architecture

```
 step(dt) ──► for each substep:
               │
   ┌───────────▼───────────┐   moved proxies    ┌──────────────────────┐
   │ update bounds          │ ─────────────────► │ broadphase (AABB tree)│
   │ (shape AABB + motion)  │                    │ new pairs, filtering  │
   └───────────┬───────────┘                    └──────────┬───────────┘
               │                                           │ pairs (sorted by key)
   ┌───────────▼─────────────────────────────────────────▼─┐
   │ narrowphase: special cases / GJK + EPA / mesh triangles │
   │ ─► feature clipping ─► manifolds ─► match ids, keep     │
   │    impulses for warm starting                           │
   └───────────┬─────────────────────────────────────────────┘
               │
   ┌───────────▼───────────┐
   │ islands (union-find)   │── all asleep? ──► skip
   └───────────┬───────────┘
               │ per awake island
   ┌───────────▼─────────────────────────────────────────────┐
   │ integrate velocities (gravity, forces, damping)          │
   │ prepare contacts and joints, warm start                  │
   │ velocity iterations (joints, then contacts; sweep        │
   │   direction alternates), restitution pass                │
   │ split-impulse position iterations                        │
   │ integrate positions, sleep timers, island sleep check    │
   └─────────────────────────────────────────────────────────┘
```

| Module | Contents |
| --- | --- |
| `src/math` | vectors, quaternions, matrices, transforms, AABB, seeded random |
| `src/shapes` | shape classes, quickhull, mass properties, triangle BVH, heightfield |
| `src/collision/aabb-tree.ts` | dynamic AABB tree |
| `src/collision/broadphase.ts` | move buffer, pair reporting, group/mask filter |
| `src/collision/gjk.ts`, `epa.ts` | distance and penetration for convex shapes |
| `src/collision/collide-convex.ts` | special-case pairs, box-box SAT, generic GJK path |
| `src/collision/clip.ts` | manifold from clipping the facing features |
| `src/collision/collide-mesh.ts` | convex against mesh and heightfield, internal edges |
| `src/collision/narrowphase.ts` | dispatch, compound expansion |
| `src/dynamics/body.ts` | rigid body state and mass |
| `src/dynamics/world.ts` | stepping pipeline, islands, sleeping, queries entry points |
| `src/dynamics/contact.ts` | persistent contact pairs and points |
| `src/dynamics/contact-solver.ts` | sequential impulse contact solver |
| `src/dynamics/snapshot.ts` | snapshots and state hash |
| `src/joints` | constraint rows, 3x3 blocks and the joint types |
| `src/query` | raycasts, shape casts, overlaps |
| `demo/src` | WebGL2 renderer, orbit camera, meshes, scenes, app |
| `bench` | benchmark scenes |

More detail on how the pieces work is in [docs/internals.md](docs/internals.md).

## Tests

```sh
npm test
```

This compiles everything with `tsc` into `build/` and runs the compiled test
files with the built-in `node:test` runner (`scripts/run-tests.mjs` lists the
files, so the command is the same on every OS). `npm test -- gjk` runs only
the test files whose name contains `gjk`.

There are 95 tests. They check:

- math helpers, quaternion and matrix identities, eigen decomposition;
- mass and inertia of every solid shape against closed-form formulas (and
  Monte Carlo integration for the capsule), quickhull on boxes, tetrahedra
  and random point clouds, shape raycasts and bounds;
- the AABB tree and broadphase against brute force on random boxes, including
  random motion over 30 steps;
- GJK distances and EPA depths against analytic values for boxes, spheres,
  capsules, cylinders and random hulls;
- manifolds: point counts, depths and stable feature ids for typical resting
  contacts, and face normals on internal mesh edges;
- dynamics: a resting box with low jitter, a 10-box stack standing for 10 s,
  momentum conservation in free collisions, restitution, friction on slopes,
  sleeping and waking, filtering, kinematic bodies, a box sliding across a
  3200-triangle mesh as smoothly as across a single box;
- joints: pendulum energy and period, hinge and slider limits and motors,
  fixed joint, spring frequency, rope length, cone-twist limits, a 20-link
  chain, the drag joint;
- continuous collision: bullets at 50 to 400 m/s against a 2 cm wall (and a
  check that they do tunnel when the speculative margin is turned off);
- queries against analytic hits and brute force;
- determinism: two runs give the same hash, a snapshot restored (also through
  JSON) continues bit-identically;
- every demo scene runs headless for 300 steps and stays finite and bounded.

The WebGL rendering code is not covered by automated tests. The demo bundle
is built in CI, and the scenes were checked by hand with screenshots from
headless Chrome.

## Performance

`npm run bench` steps each scene after a short warm-up and prints the mean
time per step. Measured on an Apple M1 laptop (16 GB), Node 22.17, macOS 26,
60 Hz steps, 10 velocity iterations, 4 position iterations, 1 substep:

| Scene | Bodies | Contact points per step | Mean ms / step | p95 |
| --- | --- | --- | --- | --- |
| Pyramid, 20 layers, sleeping off | 210 boxes | 2360 | 8.5 | 9.0 |
| Pyramid, 20 layers, sleeping on | 210 boxes | 236 (average) | 0.9 | 8.3 |
| Random pile, sleeping off | 500 mixed | 2079 | 20.8 | 25.4 |
| Random pile, sleeping off | 1000 mixed | 4548 | 58.2 | 76.1 |

The mixed pile contains boxes, spheres, capsules, cylinders and convex hulls;
cylinders and hulls go through GJK and EPA, which is where most of the
narrowphase time goes. With sleeping on, the pyramid settles within a few
seconds and the median step after that is about 0.03 ms. Numbers vary by a few percent from
run to run.

## Status

The engine is usable for small and medium scenes. Known limits:

- Tall stacks sway a little before they fall asleep; the solver is plain
  Gauss-Seidel. Substeps help (`settings.substeps`).
- Joints use Baumgarte correction. A pendulum released from horizontal loses
  about 6% of its energy over 10 s at 60 Hz, about 1.6% with 2 substeps.
- Hinge chains pulled perfectly straight between two fixed points (a taut
  bridge) are unstable; give them some slack.
- Triangle meshes and heightfields are static only; there is no mesh-mesh
  collision.
- There is no gyroscopic torque term and no rolling resistance.
- Speculative contacts can cause small "ghost" hits when a very fast body
  passes close to an edge.
- Shape casts sweep without rotation and treat the other bodies as static.
- Determinism holds on one platform and runtime; `Math.sin` and friends are
  not guaranteed to be identical across JavaScript engines.

## Roadmap

1. A WASM backend with SIMD for the solver and narrowphase hot loops.
2. Solving independent islands on worker threads.
3. Soft bodies (position-based cloth and volumes).
4. A ray-cast vehicle model with suspension and tire friction.
5. A Rust port of the core with the same snapshot format.

## License

MIT, see [LICENSE](LICENSE).
