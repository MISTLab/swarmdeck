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

test('start Explore and its adapter response replace the same toast', () => {
  const base = { type: 'command_result' as const, robot_id: 'drone', command_id: 'click', reason: '' };
  assert.equal(commandOutcomeAlert({ ...base, command: 'start_explore', outcome: 'not_delivered' }).id,
    commandOutcomeAlert({ ...base, command: 'explore', outcome: 'accepted' }).id);
});

test('command success cannot displace live safety alerts', async () => {
  const { prioritizeAlerts } = await import('../src/lib/api/commandOutcome.ts');
  const base = { type: 'command_result' as const, robot_id: 'drone', command_id: 'click', reason: '' };
  const alerts = ['explore', 'drive', 'goal', 'flight'].map(command => commandOutcomeAlert({ ...base, command, outcome: 'accepted' }));
  const critical = { ...alerts[0], id: 'battery', level: 'critical' as const };
  assert.equal(prioritizeAlerts([...alerts, critical])[0].id, 'battery');
});

test('a successful command raises no toast and clears an earlier refusal on the same control', async () => {
  const { applyCommandOutcome } = await import('../src/lib/api/commandOutcome.ts');
  const shown: string[] = [];
  const cleared: string[] = [];
  const sink = { addAlert: (a: { id: string }) => shown.push(a.id), clearAlert: (id: string) => cleared.push(id) };
  const base = { type: 'command_result' as const, robot_id: 'drone', command: 'drive', reason: '' };
  applyCommandOutcome(sink, { ...base, command_id: 'a', outcome: 'refused' });
  applyCommandOutcome(sink, { ...base, command_id: 'b', outcome: 'accepted' });
  applyCommandOutcome(sink, { ...base, command_id: 'c', outcome: 'sent' });
  assert.deepEqual(shown, ['command_drone_drive']);
  assert.deepEqual(cleared, ['command_drone_drive', 'command_drone_drive']);
});
