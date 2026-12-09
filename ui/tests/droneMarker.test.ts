import assert from 'node:assert/strict';
import test from 'node:test';

import { markerHeights } from '../src/lib/components/map3d/droneMarker.ts';

test('a ground robot stands on the ground', () => {
  assert.deepEqual(markerHeights(3.0, 0.5, false), { bodyZ: 0.5, shadowBottom: null });
});

test('a flying drone is drawn at its height with a line to the ground', () => {
  assert.deepEqual(markerHeights(2.2, 0.4, true), { bodyZ: 2.2, shadowBottom: 0.4 });
});

test('a landed drone needs no line, and a drone without height stands on the ground', () => {
  assert.deepEqual(markerHeights(0.5, 0.4, true), { bodyZ: 0.5, shadowBottom: null });
  assert.deepEqual(markerHeights(undefined, 0.4, true), { bodyZ: 0.4, shadowBottom: null });
  assert.deepEqual(markerHeights(Number.NaN, 0.4, true), { bodyZ: 0.4, shadowBottom: null });
});
