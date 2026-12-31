import { goalPolicy, participantCommandAllowed, setCondition, trialSummary, trialPerimeter } from '../ui/src/lib/stores/station.ts';
import test from 'node:test';
import assert from 'node:assert/strict';

test('the initial perimeter uses only the current unreset raster frame', () => {
  const perimeter = {mission_id:'trial',width:24,depth:26,
    starts:{robot_0:{x:0,y:-9,yaw:Math.PI/2}}};
  const frame = {x:1,y:2,yaw:0};
  setCondition({phase:'running',perimeter});
  const pts = trialPerimeter('trial','robot_0',0,frame);
  assert.deepEqual(pts.map(p=>[Math.round(p.x),Math.round(p.y)]),[[-3,14],[-3,-10],[23,-10],[23,14]]);
  assert.equal(trialPerimeter('other','robot_0',0,frame),undefined);
  assert.equal(trialPerimeter('trial','robot_0',1,frame),undefined);
  assert.equal(trialPerimeter('trial','robot_1',0,frame),undefined);
  assert.equal(trialPerimeter('trial','robot_0',0,undefined),undefined);
  setCondition({phase:'ended',perimeter});
  assert.equal(trialPerimeter('trial','robot_0',0,frame),undefined);
  setCondition();
});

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

test('participant commands require a running trial and cannot reconfigure the simulation', () => {
  const drive = {type:'drive',robot_id:'robot_0',payload:{linear:0.1, angular:0}};
  for (const phase of ['ready', 'offline', 'ended']) {
    setCondition({phase});
    assert.equal(participantCommandAllowed(drive), false);
    assert.equal(participantCommandAllowed({...drive,payload:{linear:0, angular:0}}), true);
    assert.equal(participantCommandAllowed({type:'start_explore'}), false);
  }
  setCondition({phase:'running'});
  assert.equal(participantCommandAllowed(drive), true);
  for (const type of ['start_explore','stop_explore','cancel_goal','return_home',
                      'switch_camera','arm_camera_goal','select_robots']) {
    assert.equal(participantCommandAllowed({type}), true);
  }
  for (const type of ['stop_all','discard_robot','reset_sim','detection_forget_all',
                      'body_command','flight_command','report_target','unexpected']) {
    assert.equal(participantCommandAllowed({type}), false);
  }
  setCondition();
});

test('mission amounts distinguish missing deadline observations from zero losses', () => {
  const mission = {found:2, decoys:1, gain_cents:150, loss_cents:null, net_cents:null,
    observed_robots:3, missing_robots:['robot_1'], exited:['robot_2']};
  const summary = trialSummary({phase:'running', remaining:12, mission});
  assert.match(summary, /Found 2 .*Decoys 1 .*Gain 1.50/);
  assert.match(summary, /Missing robot_1/);
  assert.doesNotMatch(summary, /Loss|Net/);
  assert.match(trialSummary({phase:'ended',remaining:0,mission:{...mission,
    loss_cents:0,net_cents:150}}), /Loss 0.00 .*Net 1.50/);
});
