import assert from 'node:assert/strict';
import { Vec3 } from '../src/math/vec3.js';

export function near(actual: number, expected: number, eps: number, msg = ''): void {
  assert.ok(
    Math.abs(actual - expected) <= eps,
    `${msg} expected ${expected} got ${actual} (eps ${eps})`,
  );
}

export function nearVec(actual: Vec3, expected: Vec3, eps: number, msg = ''): void {
  assert.ok(actual.equals(expected, eps), `${msg} expected ${expected} got ${actual} (eps ${eps})`);
}
