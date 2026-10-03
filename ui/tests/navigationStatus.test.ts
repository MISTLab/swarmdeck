import assert from 'node:assert/strict';
import test from 'node:test';

import { explorationLabel, navigationFailureTooltip } from '../src/lib/components/fleet/navigationStatus.ts';

test('native navigation failure reason is exposed as a Fleet tooltip', () => {
  assert.equal(
    navigationFailureTooltip(
      'failed',
      '  no mapped ground support at (0.01, 0.00, -0.00)  '
    ),
    'Navigation failed: no mapped ground support at (0.01, 0.00, -0.00)'
  );
});

test('missing navigation failure reason keeps the generic status badge', () => {
  assert.equal(navigationFailureTooltip('failed', null), null);
  assert.equal(navigationFailureTooltip('failed', '   '), null);
});

test('stale reasons stay hidden outside the failed navigation state', () => {
  assert.equal(navigationFailureTooltip('active', 'old planner rejection'), null);
  assert.equal(navigationFailureTooltip('idle', 'old planner rejection'), null);
  assert.equal(navigationFailureTooltip('cancelled', 'old planner rejection'), null);
  assert.equal(
    navigationFailureTooltip('failed', 'current planner rejection'),
    'Navigation failed: current planner rejection'
  );
});

test('exploration without an executable route is visibly waiting', () => {
  assert.equal(explorationLabel('starting'), 'EXPLORE STARTING');
  assert.equal(explorationLabel('waiting'), 'EXPLORE WAITING');
  assert.equal(explorationLabel('exploring'), 'EXPLORING');
});

import { robotExplorationControl } from '../src/lib/components/fleet/navigationStatus.ts';

test('a blocked robot can resume exploring on its own', () => {
  const control = robotExplorationControl({ online: true, mode: 'idle', exploration_status: 'blocked' });
  assert.deepEqual([control.label, control.start, control.disabled], ['Resume exploring', true, false]);
});

test('an exploring robot offers to stop only itself', () => {
  const control = robotExplorationControl({ online: true, mode: 'explore', exploration_status: 'exploring' });
  assert.deepEqual([control.label, control.start, control.disabled], ['Stop exploring', false, false]);
});

test('an idle robot offers Explore, disabled when offline or e-stopped', () => {
  assert.equal(robotExplorationControl({ online: true, mode: 'idle' }).label, 'Explore');
  assert.equal(robotExplorationControl({ online: false, mode: 'idle' }).disabled, true);
  assert.equal(robotExplorationControl({ online: true, mode: 'estop' }).disabled, true);
});

test('teleop pause is explicit in the exploration badge', () => {
  assert.equal(explorationLabel('paused_teleop'), 'EXPLORATION PAUSED (TELEOP)');
});

test('a paused exploration still offers Stop, not a second session', () => {
  const control = robotExplorationControl({ online: true, mode: 'teleop', exploration_status: 'paused_teleop' });
  assert.deepEqual([control.label, control.start, control.disabled], ['Stop exploring', false, false]);
});
