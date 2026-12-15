import { goalPolicy, setCondition, trialSummary } from '../ui/src/lib/stores/station.ts';
import test from 'node:test';
import assert from 'node:assert/strict';

test('restrictions apply only during paired trials, including outages and dead battery', () => {
  assert.equal(goalPolicy('robot_0').blocked, false);
  setCondition({phase:'ready'});
  assert.equal(goalPolicy('robot_0').blocked, true);
  setCondition({phase:'running',mode:'known',charge:25,fault:'robot_1'});
  assert.deepEqual(goalPolicy('robot_0'), {blocked:false,knownOnly:true});
  assert.equal(goalPolicy('robot_1').blocked, true);
  setCondition({phase:'running',charge:0});
  assert.equal(goalPolicy('robot_0').blocked, true);
  setCondition({phase:'running',mode:'disabled'});
  assert.equal(goalPolicy('robot_0').blocked, true);
  setCondition({phase:'running',mode:'inherit',charge:null});
  assert.deepEqual(goalPolicy('robot_0'), {blocked:false,knownOnly:false});
  for(const phase of ['ended','offline']){
    setCondition({phase});
    assert.equal(goalPolicy('robot_0').blocked, true);
  }
  setCondition();
  assert.equal(goalPolicy('robot_0').blocked, false);
});

test('scoreboard distinguishes disabled scoring from zero points', () => {
  const summary = score => trialSummary({phase:'ended', remaining:0, scoreboard:{confirmed:2,score}});
  assert.doesNotMatch(summary(null), /Points/);
  assert.match(summary(0), /Points 0/);
  assert.match(summary(10), /Confirmed targets 2 .*Points 10/);
});
