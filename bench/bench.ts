// Benchmark: steps a few standard scenes and prints milliseconds per step.
// Run with `npm run bench`. Pass a scene name to run only that one.

import { Vec3, Quat, Random } from '../src/math/index.js';
import { BoxShape, SphereShape, CapsuleShape, CylinderShape, ConvexHullShape } from '../src/shapes/index.js';
import { World, BodyType } from '../src/dynamics/index.js';

const DT = 1 / 60;

interface Scene {
  name: string;
  build: () => World;
  steps: number;
}

function ground(w: World): void {
  w.addBody({ shape: new BoxShape(new Vec3(100, 0.5, 100)), type: BodyType.Static, position: new Vec3(0, -0.5, 0) });
}

function pyramid(layers: number, allowSleep: boolean): World {
  const w = new World({ settings: { allowSleep } });
  ground(w);
  const h = 0.5;
  const shape = new BoxShape(new Vec3(h, h, h));
  for (let row = 0; row < layers; row++) {
    const count = layers - row;
    for (let i = 0; i < count; i++) {
      const x = (i - (count - 1) / 2) * (2 * h + 0.01);
      w.addBody({ shape, position: new Vec3(x, h + row * 2 * h, 0) });
    }
  }
  return w;
}

function pile(count: number): World {
  const w = new World({ settings: { allowSleep: false } });
  ground(w);
  // Walls keep the pile together.
  const wall = new BoxShape(new Vec3(6, 4, 0.25));
  w.addBody({ shape: wall, type: BodyType.Static, position: new Vec3(0, 4, 6) });
  w.addBody({ shape: wall, type: BodyType.Static, position: new Vec3(0, 4, -6) });
  w.addBody({ shape: wall, type: BodyType.Static, position: new Vec3(6, 4, 0), rotation: Quat.fromAxisAngle(new Vec3(0, 1, 0), Math.PI / 2) });
  w.addBody({ shape: wall, type: BodyType.Static, position: new Vec3(-6, 4, 0), rotation: Quat.fromAxisAngle(new Vec3(0, 1, 0), Math.PI / 2) });
  const rng = new Random(7);
  const hull = new ConvexHullShape(Array.from({ length: 12 }, () => new Vec3(rng.range(-0.35, 0.35), rng.range(-0.35, 0.35), rng.range(-0.35, 0.35))));
  const shapes = [
    new BoxShape(new Vec3(0.3, 0.3, 0.3)),
    new SphereShape(0.3),
    new CapsuleShape(0.2, 0.25),
    new BoxShape(new Vec3(0.5, 0.15, 0.25)),
    new CylinderShape(0.3, 0.25),
    hull,
  ];
  for (let i = 0; i < count; i++) {
    w.addBody({
      shape: shapes[i % shapes.length],
      position: new Vec3(rng.range(-5, 5), 1 + (i / count) * 25, rng.range(-5, 5)),
      rotation: Quat.fromEuler(rng.range(-3, 3), rng.range(-3, 3), rng.range(-3, 3)),
    });
  }
  return w;
}

const scenes: Scene[] = [
  { name: 'pyramid-20 (210 boxes, no sleep)', build: () => pyramid(20, false), steps: 600 },
  { name: 'pyramid-20 (210 boxes, sleep on)', build: () => pyramid(20, true), steps: 600 },
  { name: 'pile-500 (mixed shapes, no sleep)', build: () => pile(500), steps: 600 },
  { name: 'pile-1000 (mixed shapes, no sleep)', build: () => pile(1000), steps: 400 },
];

function pad(s: string, n: number): string {
  return s.length >= n ? s : s + ' '.repeat(n - s.length);
}

function runScene(sc: Scene): void {
  const w = sc.build();
  w.profile = true;
  // Short warm-up so the JIT has compiled the hot paths.
  for (let i = 0; i < 30; i++) w.step(DT);
  const times: number[] = [];
  let bp = 0, np = 0, sv = 0, pts = 0;
  for (let i = 0; i < sc.steps; i++) {
    const t0 = performance.now();
    w.step(DT);
    times.push(performance.now() - t0);
    bp += w.stats.broadphaseMs;
    np += w.stats.narrowphaseMs;
    sv += w.stats.solverMs;
    pts += w.stats.contactPoints;
  }
  times.sort((a, b) => a - b);
  const mean = times.reduce((a, b) => a + b, 0) / times.length;
  const p50 = times[Math.floor(times.length * 0.5)];
  const p95 = times[Math.floor(times.length * 0.95)];
  const n = sc.steps;
  const dyn = w.bodies.filter((b) => b.type === BodyType.Dynamic).length;
  console.log(
    pad(sc.name, 38) +
      ` mean ${mean.toFixed(2)} ms  p50 ${p50.toFixed(2)}  p95 ${p95.toFixed(2)}` +
      `  | broad ${(bp / n).toFixed(2)} narrow ${(np / n).toFixed(2)} solve ${(sv / n).toFixed(2)}` +
      `  | ${dyn} bodies, ${Math.round(pts / n)} contacts/step, ${w.awakeBodyCount} awake at end`,
  );
}

const only = process.argv[2];
console.log(`gimbal benchmark: ${DT * 1000 | 0} ms steps, 10 velocity iterations, 1 substep`);
for (const sc of scenes) {
  if (only && !sc.name.startsWith(only)) continue;
  runScene(sc);
}
