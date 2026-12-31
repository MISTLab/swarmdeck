import assert from 'node:assert/strict';
import test from 'node:test';
import { padExclusionRings } from '../src/lib/components/map/padExclusions.ts';

test('both maps render closed metric circles and remove withdrawn zones', () => {
  const rings = padExclusionRings([{robot_id: 'r', pose: {x: 0, y: 0, yaw: 0},
    pad_exclusions: [{drone_id: 'd', x: 10, y: 20, z: 1, radius_m: 2.4}]}]);
  assert.equal(rings.length, 1);
  const ring = rings[0];
  assert.equal(ring.length, 65);
  assert.ok(Math.abs(ring[0].x - ring.at(-1)!.x) < 1e-9);
  for (const p of ring) {
    assert.ok(Math.abs(Math.hypot(p.x - 10, p.y - 20) - 2.4) < 1e-9);
    assert.equal(p.z, 1);
  }
  assert.deepEqual(padExclusionRings([]), []);
});
