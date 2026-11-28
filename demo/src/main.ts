// Browser demo: renders the scenes from scenes.ts with the WebGL2 renderer,
// with an orbit camera, mouse dragging and debug drawing.

import { Vec3 } from '../../src/math/vec3.js';
import { Mat4 } from '../../src/math/mat4.js';
import { Transform } from '../../src/math/transform.js';
import { ShapeType } from '../../src/shapes/shape.js';
import type { Shape } from '../../src/shapes/shape.js';
import type { BoxShape } from '../../src/shapes/box.js';
import type { SphereShape } from '../../src/shapes/sphere.js';
import type { CapsuleShape } from '../../src/shapes/capsule.js';
import type { CylinderShape } from '../../src/shapes/cylinder.js';
import type { ConvexHullShape } from '../../src/shapes/convex-hull.js';
import type { CompoundShape } from '../../src/shapes/compound.js';
import type { TriangleMeshShape } from '../../src/shapes/triangle-mesh.js';
import type { HeightfieldShape } from '../../src/shapes/heightfield.js';
import { SphereShape as Sphere } from '../../src/shapes/sphere.js';
import { BodyType } from '../../src/dynamics/body.js';
import type { Body } from '../../src/dynamics/body.js';
import { DragJoint } from '../../src/joints/drag.js';
import { Renderer, GpuMesh } from './renderer.js';
import { OrbitCamera } from './camera.js';
import { boxMesh, sphereMesh, cylinderMesh, hullMesh, triangleMeshMesh, heightfieldMesh } from './meshes.js';
import { SCENES } from './scenes.js';
import type { SceneInstance, SceneInput, BodyLook, Color } from './scenes.js';

const DT = 1 / 60;

const canvas = document.getElementById('view') as HTMLCanvasElement;
const ui = {
  scene: document.getElementById('scene') as HTMLSelectElement,
  description: document.getElementById('description') as HTMLElement,
  stats: document.getElementById('stats') as HTMLElement,
  info: document.getElementById('info') as HTMLElement,
  pause: document.getElementById('pause') as HTMLButtonElement,
  step: document.getElementById('step') as HTMLButtonElement,
  reset: document.getElementById('reset') as HTMLButtonElement,
  contacts: document.getElementById('dbg-contacts') as HTMLInputElement,
  aabbs: document.getElementById('dbg-aabbs') as HTMLInputElement,
  joints: document.getElementById('dbg-joints') as HTMLInputElement,
  sleep: document.getElementById('dbg-sleep') as HTMLInputElement,
  shadows: document.getElementById('shadows') as HTMLInputElement,
  error: document.getElementById('error') as HTMLElement,
};

let renderer: Renderer;
try {
  renderer = new Renderer(canvas);
} catch (e) {
  ui.error.textContent = 'Could not start WebGL2: ' + (e as Error).message;
  ui.error.style.display = 'block';
  throw e;
}

const camera = new OrbitCamera();
const meshes = {
  box: renderer.createMesh(boxMesh()),
  sphere: renderer.createMesh(sphereMesh()),
  cylinder: renderer.createMesh(cylinderMesh()),
  tube: renderer.createMesh(cylinderMesh(24, false)),
};
const shapeMeshes = new Map<number, GpuMesh>();
let activeMeshes: GpuMesh[] = [];

let scene: SceneInstance;
let paused = false;
let stepOnce = false;
let physicsMs = 0;
let drag: DragJoint | null = null;
let dragDepth = 0;
const input: SceneInput = { throttle: 0, steer: 0 };
const keys = new Set<string>();

function loadScene(id: string): void {
  const def = SCENES.find((s) => s.id === id) ?? SCENES[0];
  scene = def.build();
  const c = scene.camera;
  camera.set(c.target, c.distance, c.yaw, c.pitch);
  ui.description.textContent = def.description;
  drag = null;
  shapeMeshes.clear();
  location.hash = def.id;
}

// ---------------------------------------------------------------------------
// Drawing

const _m = new Mat4();
const _scale = new Vec3();
const _p = new Vec3();

function meshFor(shape: Shape): GpuMesh {
  let m = shapeMeshes.get(shape.id);
  if (!m) {
    if (shape.type === ShapeType.ConvexHull) m = renderer.createMesh(hullMesh(shape as ConvexHullShape));
    else if (shape.type === ShapeType.TriangleMesh) m = renderer.createMesh(triangleMeshMesh(shape as TriangleMeshShape));
    else m = renderer.createMesh(heightfieldMesh(shape as HeightfieldShape));
    shapeMeshes.set(shape.id, m);
  }
  return m;
}

function use(m: GpuMesh): GpuMesh {
  if (m.instanceCount === 0 && !activeMeshes.includes(m)) activeMeshes.push(m);
  return m;
}

function drawShape(shape: Shape, t: Transform, color: Color): void {
  const [r, g, b] = color;
  switch (shape.type) {
    case ShapeType.Box: {
      const h = (shape as BoxShape).halfExtents;
      _m.compose(t.position, t.rotation, _scale.set(h.x * 2, h.y * 2, h.z * 2));
      use(meshes.box).add(_m, r, g, b);
      break;
    }
    case ShapeType.Sphere: {
      const rad = (shape as SphereShape).radius;
      _m.compose(t.position, t.rotation, _scale.set(rad, rad, rad));
      use(meshes.sphere).add(_m, r, g, b);
      break;
    }
    case ShapeType.Cylinder: {
      const c = shape as CylinderShape;
      _m.compose(t.position, t.rotation, _scale.set(c.cylinderRadius, c.halfHeight, c.cylinderRadius));
      use(meshes.cylinder).add(_m, r, g, b);
      break;
    }
    case ShapeType.Capsule: {
      const c = shape as CapsuleShape;
      _m.compose(t.position, t.rotation, _scale.set(c.radius, Math.max(c.halfHeight, 1e-4), c.radius));
      use(meshes.tube).add(_m, r, g, b);
      for (const s of [1, -1]) {
        t.applyPoint(_p.set(0, s * c.halfHeight, 0), _p);
        _m.compose(_p, t.rotation, _scale.set(c.radius, c.radius, c.radius));
        use(meshes.sphere).add(_m, r, g, b);
      }
      break;
    }
    case ShapeType.Compound: {
      const comp = shape as CompoundShape;
      for (const ch of comp.children) {
        const ct = new Transform().multiplyTransforms(t, ch.transform);
        drawShape(ch.shape, ct, color);
      }
      break;
    }
    case ShapeType.ConvexHull:
    case ShapeType.TriangleMesh:
    case ShapeType.Heightfield: {
      _m.compose(t.position, t.rotation);
      use(meshFor(shape)).add(_m, r, g, b);
      break;
    }
    default:
      break;
  }
}

function bodyColor(b: Body): Color {
  const lookData = b.userData as BodyLook | undefined;
  let c: Color = lookData?.color ?? [0.7, 0.7, 0.7];
  if (ui.sleep.checked && b.type === BodyType.Dynamic && b.sleeping) c = [c[0] * 0.45, c[1] * 0.45, c[2] * 0.6];
  if (drag && drag.bodyA === b) c = [Math.min(1, c[0] + 0.3), Math.min(1, c[1] + 0.3), Math.min(1, c[2] + 0.3)];
  return c;
}

function drawDebug(): void {
  renderer.beginLines();
  const w = scene.world;
  if (ui.contacts.checked) {
    const tip = new Vec3();
    for (const pair of w.getContacts()) {
      for (const m of pair.manifolds) {
        for (let i = 0; i < m.count; i++) {
          const p = m.points[i];
          const touching = p.separation <= 0;
          tip.copy(p.position).addScaled(m.normal, 0.3);
          renderer.line(p.position, tip, touching ? 1 : 0.4, touching ? 0.2 : 0.8, touching ? 0.2 : 1);
          const s = 0.04;
          renderer.line(_p.copy(p.position).add(m.tangent1.clone().scale(s)), tip.copy(p.position).add(m.tangent1.clone().scale(-s)), 1, 1, 0.2);
          renderer.line(_p.copy(p.position).add(m.tangent2.clone().scale(s)), tip.copy(p.position).add(m.tangent2.clone().scale(-s)), 1, 1, 0.2);
        }
      }
    }
  }
  if (ui.aabbs.checked) {
    const a = new Vec3(), b = new Vec3();
    for (const body of w.bodies) {
      if (body.type === BodyType.Static && body.shape.type >= ShapeType.TriangleMesh) continue;
      const bb = body.aabb;
      const col: Color = body.sleeping ? [0.4, 0.4, 0.9] : [0.2, 0.9, 0.3];
      for (let k = 0; k < 12; k++) {
        // 12 edges: along x, y, z for each of 4 positions.
        const axis = Math.floor(k / 4), e = k % 4;
        const lo = [bb.min.x, bb.min.y, bb.min.z], hi = [bb.max.x, bb.max.y, bb.max.z];
        const o = [0, 1, 2].filter((x) => x !== axis);
        const pa = [0, 0, 0], pb = [0, 0, 0];
        pa[axis] = lo[axis];
        pb[axis] = hi[axis];
        pa[o[0]] = pb[o[0]] = e & 1 ? hi[o[0]] : lo[o[0]];
        pa[o[1]] = pb[o[1]] = e & 2 ? hi[o[1]] : lo[o[1]];
        renderer.line(a.set(pa[0], pa[1], pa[2]), b.set(pb[0], pb[1], pb[2]), col[0], col[1], col[2]);
      }
    }
  }
  if (ui.joints.checked) {
    for (const j of w.joints) {
      if (j instanceof DragJoint) continue;
      renderer.line(j.bodyA.worldCenter, j.bodyB.worldCenter, 0.9, 0.5, 0.1);
    }
  }
  if (drag) {
    const g = drag.getGrabPoint(new Vec3());
    renderer.line(g, drag.target, 1, 1, 1);
  }
}

function render(): void {
  renderer.resize();
  if (scene.follow) camera.target.lerpVectors(camera.target, scene.follow.position, 0.1);
  camera.update(canvas.width / Math.max(1, canvas.height));
  for (const m of activeMeshes) m.begin();
  activeMeshes = [];
  const t = new Transform();
  for (const b of scene.world.bodies) {
    t.position.copy(b.position);
    t.rotation.copy(b.rotation);
    drawShape(b.shape, t, bodyColor(b));
  }
  drawDebug();
  renderer.shadows = ui.shadows.checked;
  renderer.render(activeMeshes, camera.viewProj, camera.position, camera.target, Math.min(60, camera.distance * 1.6 + 10));
}

// ---------------------------------------------------------------------------
// Input

function ndc(e: MouseEvent): [number, number] {
  const r = canvas.getBoundingClientRect();
  return [((e.clientX - r.left) / r.width) * 2 - 1, -(((e.clientY - r.top) / r.height) * 2 - 1)];
}

function forward(): Vec3 {
  return Vec3.sub(camera.target, camera.position).normalize();
}

let dragMode: 'none' | 'orbit' | 'pan' | 'grab' = 'none';
let lastX = 0, lastY = 0;

canvas.addEventListener('contextmenu', (e) => e.preventDefault());
canvas.addEventListener('mousedown', (e) => {
  lastX = e.clientX;
  lastY = e.clientY;
  if (e.button === 2 || (e.button === 0 && e.shiftKey)) {
    dragMode = 'pan';
    return;
  }
  if (e.button !== 0) return;
  const [x, y] = ndc(e);
  const o = new Vec3(), d = new Vec3();
  camera.ray(x, y, o, d);
  const hit = scene.world.raycast(o, o.clone().addScaled(d, 500), { filter: (b) => b.type === BodyType.Dynamic });
  if (hit) {
    drag = scene.world.addJoint(new DragJoint(hit.body, { grabPoint: hit.point, maxForce: 2000 * hit.body.mass, frequency: 4 }));
    dragDepth = Vec3.sub(hit.point, camera.position).dot(forward());
    dragMode = 'grab';
  } else {
    dragMode = 'orbit';
  }
});
window.addEventListener('mousemove', (e) => {
  const dx = e.clientX - lastX, dy = e.clientY - lastY;
  lastX = e.clientX;
  lastY = e.clientY;
  if (dragMode === 'orbit') camera.orbit(dx, dy);
  else if (dragMode === 'pan') camera.pan(dx, dy);
  else if (dragMode === 'grab' && drag) {
    const [x, y] = ndc(e);
    const o = new Vec3(), d = new Vec3();
    camera.ray(x, y, o, d);
    // Keep the target on the plane facing the camera at the grab depth.
    const f = forward();
    const t = (dragDepth - Vec3.sub(o, camera.position).dot(f)) / Math.max(1e-6, d.dot(f));
    drag.setTarget(o.addScaled(d, t));
  }
});
window.addEventListener('mouseup', () => {
  if (drag) scene.world.removeJoint(drag);
  drag = null;
  dragMode = 'none';
});
canvas.addEventListener('wheel', (e) => {
  e.preventDefault();
  camera.zoom(Math.exp(e.deltaY * 0.001));
}, { passive: false });

function shootBall(): void {
  const dir = forward();
  scene.world.addBody({
    shape: new Sphere(0.3),
    position: camera.position.clone().addScaled(dir, 1),
    linearVelocity: dir.clone().scale(35),
    density: 3000,
    userData: { color: [0.95, 0.9, 0.3] } satisfies BodyLook,
  });
}

window.addEventListener('keydown', (e) => {
  if (e.target instanceof HTMLSelectElement) return;
  keys.add(e.key.toLowerCase());
  if (e.key === ' ') {
    e.preventDefault();
    shootBall();
  }
  if (e.key === 'p') togglePause();
  if (e.key === 'n') stepOnce = true;
  if (e.key === 'r') loadScene(ui.scene.value);
});
window.addEventListener('keyup', (e) => keys.delete(e.key.toLowerCase()));

function togglePause(): void {
  paused = !paused;
  ui.pause.textContent = paused ? 'Run' : 'Pause';
}

ui.pause.addEventListener('click', togglePause);
ui.step.addEventListener('click', () => {
  stepOnce = true;
});
ui.reset.addEventListener('click', () => loadScene(ui.scene.value));
ui.scene.addEventListener('change', () => loadScene(ui.scene.value));
for (const def of SCENES) {
  const opt = document.createElement('option');
  opt.value = def.id;
  opt.textContent = def.name;
  ui.scene.appendChild(opt);
}
const initial = location.hash.slice(1);
ui.scene.value = SCENES.some((s) => s.id === initial) ? initial : SCENES[0].id;
loadScene(ui.scene.value);

// ---------------------------------------------------------------------------
// Loop: fixed physics steps, render every frame.

let last = performance.now();
let acc = 0;

function physicsStep(): void {
  input.throttle = (keys.has('w') || keys.has('arrowup') ? 1 : 0) - (keys.has('s') || keys.has('arrowdown') ? 1 : 0);
  input.steer = (keys.has('d') || keys.has('arrowright') ? 1 : 0) - (keys.has('a') || keys.has('arrowleft') ? 1 : 0);
  scene.update?.(DT, input);
  const t0 = performance.now();
  scene.world.step(DT);
  physicsMs = physicsMs * 0.9 + (performance.now() - t0) * 0.1;
}

function frame(now: number): void {
  const elapsed = Math.max(0, Math.min(0.1, (now - last) / 1000));
  last = now;
  if (!paused) {
    acc += elapsed;
    let n = 0;
    while (acc >= DT && n < 4) {
      physicsStep();
      acc -= DT;
      n++;
    }
    if (n === 4) acc = 0;
  } else if (stepOnce) {
    physicsStep();
  }
  stepOnce = false;
  render();
  const w = scene.world;
  ui.stats.textContent =
    `${w.bodies.length} bodies, ${w.awakeBodyCount} awake, ${w.joints.length} joints, ` +
    `${w.stats.contactPoints} contacts, ${w.stats.islands} islands, step ${physicsMs.toFixed(2)} ms`;
  ui.info.textContent = scene.info ? scene.info() : '';
  requestAnimationFrame(frame);
}
requestAnimationFrame(frame);

