import assert from 'node:assert/strict';
import test from 'node:test';

import { isGoalShortcut } from '../src/lib/components/controls/shortcuts.ts';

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
