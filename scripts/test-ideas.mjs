import test from 'node:test';
import assert from 'node:assert/strict';
import { startTrial, selection, record, stopTrial, pack } from '../ui/src/lib/stores/ideas.ts';
import { verify } from './ideas-review.mjs';

test('distinct focus changes, multi-selection and separate goal actions', async () => {
  record('ignored');
  assert.throws(() => startTrial(''));
  startTrial('P01');
  assert.throws(() => startTrial('P02'));
  selection([], ['a']);
  selection(['a'], ['a']);
  selection(['a'], ['b']);
  selection(['b'], ['b','c']);
  record('goal_toggle', { entering: true, robots: ['b','c'] });
  record('goal_request_2d', {id:'b', x:1, y:2});
  record('marker');
  const first = stopTrial();
  const raw = await pack(first);
  assert.deepEqual(verify(raw).events.map(e=>e.kind),
    ['start','selection','robot_switch','selection','goal_toggle','goal_request_2d','marker','stop']);
  assert.throws(() => verify(raw.replace('P01','P02')));
  assert.throws(() => verify(raw.slice(0,-4)));
  startTrial('P01');
  const second = stopTrial();
  assert.notEqual(first.id, second.id);
  assert.equal(second.events.length, 2);
});

test('reject incomplete or reordered logs even with a fresh digest', async () => {
  startTrial('P03');
  record('marker');
  const trial = stopTrial();
  trial.events[1].seq = 5;
  let raw = await pack(trial);
  assert.throws(() => verify(raw));
  trial.events.pop();
  raw = await pack(trial);
  assert.throws(() => verify(raw));
});
