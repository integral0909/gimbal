import { Vec3 } from '../math/vec3.js';

/** Output of quickhull: hull vertices and planar polygon faces (counter-clockwise from outside). */
export interface HullData {
  vertices: Vec3[];
  faces: number[][];
}

interface QFace {
  a: number;
  b: number;
  c: number;
  normal: Vec3;
  offset: number;
  outside: number[];
  alive: boolean;
  visited: number;
}

/**
 * Builds the convex hull of a point set with the quickhull algorithm, then
 * merges coplanar triangles into polygons. Throws if the points are
 * degenerate (all on a plane, line or point).
 */
export function quickhull(input: ReadonlyArray<Vec3>): HullData {
  const pts = input.map((p) => p.clone());
  const n = pts.length;
  if (n < 4) throw new Error('quickhull needs at least 4 points');

  let maxAbs = 0;
  for (const p of pts) maxAbs = Math.max(maxAbs, Math.abs(p.x), Math.abs(p.y), Math.abs(p.z));
  const tol = Math.max(1e-12, maxAbs * 1e-9);

  // --- initial tetrahedron ---
  const extremes: number[] = [0, 0, 0, 0, 0, 0];
  for (let i = 1; i < n; i++) {
    const p = pts[i];
    for (let a = 0; a < 3; a++) {
      if (p.get(a) < pts[extremes[a * 2]].get(a)) extremes[a * 2] = i;
      if (p.get(a) > pts[extremes[a * 2 + 1]].get(a)) extremes[a * 2 + 1] = i;
    }
  }
  let i0 = 0, i1 = 0, best = -1;
  for (let a = 0; a < 6; a++) {
    for (let b = a + 1; b < 6; b++) {
      const d = pts[extremes[a]].distanceSqTo(pts[extremes[b]]);
      if (d > best) {
        best = d;
        i0 = extremes[a];
        i1 = extremes[b];
      }
    }
  }
  if (best <= tol * tol) throw new Error('quickhull: points are coincident');
  const lineDir = Vec3.sub(pts[i1], pts[i0]).normalize();
  let i2 = -1;
  best = tol;
  const tmp = new Vec3();
  for (let i = 0; i < n; i++) {
    tmp.subVectors(pts[i], pts[i0]);
    const d = tmp.crossVectors(tmp, lineDir).length();
    if (d > best) {
      best = d;
      i2 = i;
    }
  }
  if (i2 < 0) throw new Error('quickhull: points are collinear');
  const planeN = Vec3.cross(Vec3.sub(pts[i1], pts[i0]), Vec3.sub(pts[i2], pts[i0])).normalize();
  let i3 = -1;
  best = tol;
  for (let i = 0; i < n; i++) {
    const d = Math.abs(tmp.subVectors(pts[i], pts[i0]).dot(planeN));
    if (d > best) {
      best = d;
      i3 = i;
    }
  }
  if (i3 < 0) throw new Error('quickhull: points are coplanar');

  const faces: QFace[] = [];
  const edgeMap = new Map<number, QFace>();
  const key = (a: number, b: number): number => a * n + b;

  const makeFace = (a: number, b: number, c: number): QFace => {
    const normal = Vec3.cross(Vec3.sub(pts[b], pts[a]), Vec3.sub(pts[c], pts[a])).normalize();
    const f: QFace = { a, b, c, normal, offset: normal.dot(pts[a]), outside: [], alive: true, visited: 0 };
    faces.push(f);
    edgeMap.set(key(a, b), f);
    edgeMap.set(key(b, c), f);
    edgeMap.set(key(c, a), f);
    return f;
  };
  const dist = (f: QFace, p: Vec3): number => f.normal.dot(p) - f.offset;

  // Orient the tetrahedron so its faces point outward.
  const above = tmp.subVectors(pts[i3], pts[i0]).dot(planeN) > 0;
  const initial: QFace[] = [];
  if (above) {
    initial.push(makeFace(i0, i2, i1), makeFace(i0, i1, i3), makeFace(i1, i2, i3), makeFace(i2, i0, i3));
  } else {
    initial.push(makeFace(i0, i1, i2), makeFace(i0, i3, i1), makeFace(i1, i3, i2), makeFace(i2, i3, i0));
  }
  const used = new Set([i0, i1, i2, i3]);
  for (let i = 0; i < n; i++) {
    if (used.has(i)) continue;
    let bestF: QFace | null = null;
    let bestD = tol;
    for (const f of initial) {
      const d = dist(f, pts[i]);
      if (d > bestD) {
        bestD = d;
        bestF = f;
      }
    }
    if (bestF) bestF.outside.push(i);
  }

  // --- main loop ---
  let visitMark = 0;
  for (let iter = 0; iter < 100000; iter++) {
    let face: QFace | null = null;
    for (const f of faces) {
      if (f.alive && f.outside.length > 0) {
        face = f;
        break;
      }
    }
    if (!face) break;
    // Farthest outside point.
    let eye = face.outside[0];
    let eyeD = dist(face, pts[eye]);
    for (const i of face.outside) {
      const d = dist(face, pts[i]);
      if (d > eyeD) {
        eyeD = d;
        eye = i;
      }
    }
    const eyeP = pts[eye];
    // Visible faces by flood fill.
    visitMark++;
    const visible: QFace[] = [];
    const stack: QFace[] = [face];
    face.visited = visitMark;
    while (stack.length > 0) {
      const f = stack.pop()!;
      visible.push(f);
      for (const [u, v] of [[f.a, f.b], [f.b, f.c], [f.c, f.a]]) {
        const nb = edgeMap.get(key(v, u));
        if (!nb || !nb.alive || nb.visited === visitMark) continue;
        if (dist(nb, eyeP) > tol) {
          nb.visited = visitMark;
          stack.push(nb);
        }
      }
    }
    // Horizon edges: edges of visible faces whose neighbor is not visible.
    const horizon: Array<[number, number]> = [];
    for (const f of visible) {
      for (const [u, v] of [[f.a, f.b], [f.b, f.c], [f.c, f.a]]) {
        const nb = edgeMap.get(key(v, u));
        if (!nb || nb.visited !== visitMark) horizon.push([u, v]);
      }
    }
    const orphans: number[] = [];
    for (const f of visible) {
      f.alive = false;
      for (const i of f.outside) if (i !== eye) orphans.push(i);
      f.outside = [];
      for (const [u, v] of [[f.a, f.b], [f.b, f.c], [f.c, f.a]]) {
        if (edgeMap.get(key(u, v)) === f) edgeMap.delete(key(u, v));
      }
    }
    const created: QFace[] = [];
    for (const [u, v] of horizon) created.push(makeFace(u, v, eye));
    for (const i of orphans) {
      let bestF: QFace | null = null;
      let bestD = tol;
      for (const f of created) {
        const d = dist(f, pts[i]);
        if (d > bestD) {
          bestD = d;
          bestF = f;
        }
      }
      if (bestF) bestF.outside.push(i);
    }
    // Compact the face list now and then.
    if (faces.length > 4 * n + 64) {
      const alive = faces.filter((f) => f.alive);
      faces.length = 0;
      faces.push(...alive);
    }
  }

  const tris = faces.filter((f) => f.alive);
  return mergeCoplanar(pts, tris, tol);
}

function mergeCoplanar(pts: Vec3[], tris: QFace[], tol: number): HullData {
  const m = tris.length;
  const n = pts.length;
  const parent = tris.map((_, i) => i);
  const find = (i: number): number => {
    while (parent[i] !== i) {
      parent[i] = parent[parent[i]];
      i = parent[i];
    }
    return i;
  };
  const edgeOwner = new Map<number, number>();
  tris.forEach((t, i) => {
    edgeOwner.set(t.a * n + t.b, i);
    edgeOwner.set(t.b * n + t.c, i);
    edgeOwner.set(t.c * n + t.a, i);
  });
  const coplanar = (i: number, j: number): boolean => {
    const a = tris[i], b = tris[j];
    if (a.normal.dot(b.normal) < 1 - 1e-6) return false;
    for (const v of [b.a, b.b, b.c]) {
      if (Math.abs(a.normal.dot(pts[v]) - a.offset) > tol * 10) return false;
    }
    return true;
  };
  for (let i = 0; i < m; i++) {
    const t = tris[i];
    for (const [u, v] of [[t.a, t.b], [t.b, t.c], [t.c, t.a]]) {
      const j = edgeOwner.get(v * n + u);
      if (j === undefined) continue;
      if (find(i) !== find(j) && coplanar(i, j)) parent[find(i)] = find(j);
    }
  }
  // Boundary edges per group.
  const groups = new Map<number, Map<number, number>>();
  for (let i = 0; i < m; i++) {
    const g = find(i);
    let next = groups.get(g);
    if (!next) {
      next = new Map();
      groups.set(g, next);
    }
    const t = tris[i];
    for (const [u, v] of [[t.a, t.b], [t.b, t.c], [t.c, t.a]]) {
      const j = edgeOwner.get(v * n + u);
      if (j !== undefined && find(j) === g) continue;
      next.set(u, v);
    }
  }
  const remap = new Map<number, number>();
  const vertices: Vec3[] = [];
  const faces: number[][] = [];
  const groupKeys = [...groups.keys()].sort((a, b) => a - b);
  for (const g of groupKeys) {
    const next = groups.get(g)!;
    const start = Math.min(...next.keys());
    const loop: number[] = [start];
    let cur = next.get(start)!;
    let guard = 0;
    while (cur !== start && guard++ < next.size + 2) {
      loop.push(cur);
      const nx = next.get(cur);
      if (nx === undefined) break;
      cur = nx;
    }
    // Remove collinear points.
    const clean: number[] = [];
    for (let k = 0; k < loop.length; k++) {
      const p0 = pts[loop[(k + loop.length - 1) % loop.length]];
      const p1 = pts[loop[k]];
      const p2 = pts[loop[(k + 1) % loop.length]];
      const e1 = Vec3.sub(p1, p0);
      const e2 = Vec3.sub(p2, p1);
      const c = Vec3.cross(e1, e2).length();
      if (c > tol * (e1.length() + e2.length())) clean.push(loop[k]);
    }
    const poly = clean.length >= 3 ? clean : loop;
    if (poly.length < 3) continue;
    faces.push(
      poly.map((v) => {
        let r = remap.get(v);
        if (r === undefined) {
          r = vertices.length;
          remap.set(v, r);
          vertices.push(pts[v].clone());
        }
        return r;
      }),
    );
  }
  return { vertices, faces };
}
