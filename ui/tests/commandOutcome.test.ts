import assert from 'node:assert/strict';
import test from 'node:test';
import { commandOutcomeAlert } from '../src/lib/api/commandOutcome.ts';

test('each outcome is visible with its reason and correlation, not inferred from movement', () => {
  for (const outcome of ['accepted', 'refused', 'not_delivered'] as const) {
    const alert = commandOutcomeAlert({ type: 'command_result', robot_id: 'drone',
      command_id: 'click-7', command: 'explore', outcome, reason: 'plain reason' }, 12);
    assert.match(alert.message, /plain reason/);
    assert.ok(alert.message.includes(outcome.replace('_', ' ')));
    assert.equal(alert.detail, 'Command click-7');
    assert.equal(alert.level, outcome === 'accepted' ? 'info' : 'warn');
  }
});

test('success replaces a refusal on the same control without filling the alert list', () => {
  const base = { type: 'command_result' as const, robot_id: 'drone', command: 'drive', reason: '' };
  assert.equal(
    commandOutcomeAlert({ ...base, command_id: 'a', outcome: 'refused' }).id,
    commandOutcomeAlert({ ...base, command_id: 'b', outcome: 'accepted' }).id
  );
});
