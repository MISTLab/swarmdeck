import assert from 'node:assert/strict';
import test from 'node:test';

import {
  expandedVideoEscape,
  expandedVideoTogglesGoal,
  isGoalShortcut
} from '../src/lib/components/controls/shortcuts.ts';

test('g arms the goal, with or without shift or another layout', () => {
  assert.equal(isGoalShortcut({ key: 'g', code: 'KeyG' }), true);
  assert.equal(isGoalShortcut({ key: 'G', code: 'KeyG' }), true);
  assert.equal(isGoalShortcut({ key: 'x', code: 'KeyG' }), true);
});

test('browser and OS combinations and key repeat do not arm it', () => {
  assert.equal(isGoalShortcut({ key: 'g', ctrlKey: true }), false);
  assert.equal(isGoalShortcut({ key: 'g', metaKey: true }), false);
  assert.equal(isGoalShortcut({ key: 'g', altKey: true }), false);
  assert.equal(isGoalShortcut({ key: 'g', repeat: true }), false);
  assert.equal(isGoalShortcut({ key: 'w', code: 'KeyW' }), false);
});

test('in the expanded video, Esc ends goal mode before it collapses the view', () => {
  assert.equal(expandedVideoEscape(true), 'cancel_goal');
  assert.equal(expandedVideoEscape(false), 'collapse_video');
});

test('in the expanded video, G arms only for a camera-goal robot but always disarms', () => {
  assert.equal(expandedVideoTogglesGoal(false, true), true);
  assert.equal(expandedVideoTogglesGoal(false, false), false);
  assert.equal(expandedVideoTogglesGoal(true, false), true);
});
