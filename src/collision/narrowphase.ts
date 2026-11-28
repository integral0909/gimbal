import { Transform } from '../math/transform.js';
import { Shape, ShapeType, ConvexShape } from '../shapes/shape.js';
import type { CompoundShape } from '../shapes/compound.js';
import type { TriangleSource } from '../shapes/triangle.js';
import { ManifoldCollector } from './manifold.js';
import { collideConvex } from './collide-convex.js';
import { collideConvexTriangles } from './collide-mesh.js';

function isTriangleSource(s: Shape): boolean {
  return s.type === ShapeType.TriangleMesh || s.type === ShapeType.Heightfield;
}

const transformPool: Transform[] = [];
let poolTop = 0;

function borrowTransform(): Transform {
  if (poolTop === transformPool.length) transformPool.push(new Transform());
  return transformPool[poolTop++];
}

/**
 * Generates contact manifolds between two shapes placed in the world.
 * Results go into `out` in (A, B) order with normals from A to B.
 * Compound shapes are expanded child by child; meshes and heightfields are
 * handled triangle by triangle. Mesh against mesh is not supported (both are
 * static-only).
 */
export function collideShapes(
  A: Shape, tA: Transform, B: Shape, tB: Transform,
  margin: number, out: ManifoldCollector,
): void {
  if (A.type === ShapeType.Compound) {
    const comp = A as CompoundShape;
    const prefix = out.subKeyPrefix;
    const mark = poolTop;
    const ct = borrowTransform();
    for (let i = 0; i < comp.children.length; i++) {
      const c = comp.children[i];
      ct.multiplyTransforms(tA, c.transform);
      out.subKeyPrefix = prefix * 1024 + i + 1;
      collideShapes(c.shape, ct, B, tB, margin, out);
    }
    out.subKeyPrefix = prefix;
    poolTop = mark;
    return;
  }
  if (B.type === ShapeType.Compound) {
    const comp = B as CompoundShape;
    const prefix = out.subKeyPrefix;
    const mark = poolTop;
    const ct = borrowTransform();
    for (let i = 0; i < comp.children.length; i++) {
      const c = comp.children[i];
      ct.multiplyTransforms(tB, c.transform);
      out.subKeyPrefix = prefix * 1024 + i + 1;
      collideShapes(A, tA, c.shape, ct, margin, out);
    }
    out.subKeyPrefix = prefix;
    poolTop = mark;
    return;
  }
  if (A.isConvex && B.isConvex) {
    collideConvex(A as ConvexShape, tA, B as ConvexShape, tB, margin, out, 0);
    return;
  }
  if (A.isConvex && isTriangleSource(B)) {
    collideConvexTriangles(A as ConvexShape, tA, B as unknown as TriangleSource, tB, margin, out);
    return;
  }
  if (isTriangleSource(A) && B.isConvex) {
    const f = out.flipped;
    out.flipped = !f;
    collideConvexTriangles(B as ConvexShape, tB, A as unknown as TriangleSource, tA, margin, out);
    out.flipped = f;
  }
}
