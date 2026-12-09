import assert from 'node:assert/strict';
import test from 'node:test';
import {
  closureEndpoints,
  closureLabel,
  latestClosures
} from '../src/lib/components/slam/closureStatus.ts';
import type { ClosureRecord } from '../src/lib/types/protocol.ts';

const record = (changes: Partial<ClosureRecord> = {}): ClosureRecord => ({
  id: 'a'.repeat(20),
  from: [0, 152],
  to: [3, 144],
  solution_order: [27, 0],
  gate_decision: 'admitted',
  gnc_weight: 1,
  trusted_weight: null,
  status: 'accepted',
  adoption_status: 'adopted',
  first_link: false,
  sim_s: 12.5,
  ...changes
});

test('labels follow the raw final GNC weight at 0, 0.5 and 1', () => {
  assert.equal(closureLabel(record({ gnc_weight: 0, status: 'rejected_gnc' })), 'rejected by GNC');
  assert.equal(closureLabel(record({ gnc_weight: 0.5 })), 'accepted');
  assert.equal(closureLabel(record({ gnc_weight: 1 })), 'accepted');
});

test('a gate rejection is not presented as a GNC decision', () => {
  assert.equal(
    closureLabel(record({ gate_decision: 'refused', gnc_weight: null, status: 'rejected_gate' })),
    'rejected by gate — not evaluated by GNC'
  );
});

test('missing weights and inconsistent records show unavailable', () => {
  assert.equal(closureLabel(record({ gnc_weight: null, status: 'unknown' })), 'unavailable');
  assert.equal(closureLabel(record({ gnc_weight: 0, status: 'rejected_gate' })), 'unavailable');
  assert.equal(closureLabel(record({ gate_decision: 'refused', gnc_weight: 0.9 })), 'unavailable');
  assert.equal(
    closureLabel(record({ gate_decision: 'refused', gnc_weight: null, status: 'unknown' })),
    'unavailable'
  );
  assert.equal(closureLabel(undefined), 'unavailable');
});

test('adoption does not change the closure label', () => {
  assert.equal(closureLabel(record({ gnc_weight: 0.9, adoption_status: 'rejected' })), 'accepted');
});

test('an old peer_slam shows unavailable', () => {
  const old = { robot_id: 'r0', mission_id: 'm', keyframes: 1, verified: 0, rejected: 0, by_peer: {} };
  assert.equal(latestClosures(old), null);
  assert.equal(latestClosures(null), null);
  assert.equal(closureLabel(latestClosures(old)?.[0]), 'unavailable');
});

test('latest closures are newest first and bounded for display', () => {
  const closures = Array.from({ length: 8 }, (_, i) => record({ id: `r${i}` }));
  const status = { robot_id: 'r0', mission_id: 'm', keyframes: 1, verified: 0, rejected: 0,
    by_peer: {}, closures, closure_total: 120 };
  assert.deepEqual(latestClosures(status, 3)?.map((r) => r.id), ['r7', 'r6', 'r5']);
  assert.deepEqual(latestClosures({ ...status, closures: [] }), []);
  assert.equal(closureEndpoints(record()), 'R0:152 ↔ R3:144');
});
