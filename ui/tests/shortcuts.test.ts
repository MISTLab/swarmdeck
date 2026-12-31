import assert from 'node:assert/strict';
import test from 'node:test';

import {
  expandedVideoEscape,
  expandedVideoTogglesGoal,
  isGoalShortcut,
  verticalKey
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

test('R and Page Up move a drone up, F and Page Down move it down', () => {
  assert.equal(verticalKey({ key: 'r', code: 'KeyR' }), 'rise');
  assert.equal(verticalKey({ key: 'R', code: 'KeyR' }), 'rise');
  assert.equal(verticalKey({ key: 'PageUp', code: 'PageUp' }), 'rise');
  assert.equal(verticalKey({ key: 'f', code: 'KeyF' }), 'descend');
  assert.equal(verticalKey({ key: 'PageDown', code: 'PageDown' }), 'descend');
});

test('drive keys and browser combinations are not vertical keys', () => {
  assert.equal(verticalKey({ key: 'w', code: 'KeyW' }), null);
  assert.equal(verticalKey({ key: 'ArrowUp', code: 'ArrowUp' }), null);
  assert.equal(verticalKey({ key: 'r', code: 'KeyR', ctrlKey: true }), null);
  assert.equal(verticalKey({ key: 'f', code: 'KeyF', metaKey: true }), null);
});
