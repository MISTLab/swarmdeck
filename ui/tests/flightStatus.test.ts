import assert from 'node:assert/strict';
import test from 'node:test';

import {
  DRONE_GOAL_ABOVE_SURFACE_M,
  DRONE_VERTICAL_MPS,
  droneGoal,
  droneGoalRefusal,
  exploreHereStillValid,
  flightStateLabel,
  mapClickGoal,
  formatDuration,
  heightLabel,
  landControl,
  marginTone,
  rechargeLabel,
  takeoffControl,
  verticalVelocity
} from '../src/lib/components/fleet/flightStatus.ts';
import type { FlightTelemetry } from '../src/lib/types/protocol.ts';

function flight(overrides: Partial<FlightTelemetry> = {}): FlightTelemetry {
  return {
    state: 'landed',
    battery_pct: 90,
    remaining_s: 900,
    needed_home_s: 130,
    margin_s: 770,
    margin_warning: false,
    recharge_remaining_s: null,
    auto_relaunch: false,
    operator_task: null,
    height_m: null,
    alerts: [],
    ...overrides
  };
}

test('flight states read as the operator says them', () => {
  assert.equal(flightStateLabel(flight({ state: 'taking_off' })), 'TAKING OFF');
  assert.equal(flightStateLabel(flight({ state: 'emergency_landing' })), 'EMERGENCY LANDING');
  assert.equal(
    flightStateLabel(flight({ state: 'flying', operator_task: 'explore_region' })),
    'EXPLORING REGION'
  );
});

test('durations are minutes and seconds', () => {
  assert.equal(formatDuration(725), '12:05');
  assert.equal(formatDuration(59.6), '1:00');
  assert.equal(formatDuration(null), '—');
  assert.equal(formatDuration(Number.NaN), '—');
  assert.equal(heightLabel(1.23), '1.2 m');
  assert.equal(heightLabel(null), null);
  assert.equal(heightLabel(-0.01), '0.0 m');
  assert.equal(heightLabel(-0.04), '0.0 m');
  assert.equal(heightLabel(0.0), '0.0 m');
  assert.equal(heightLabel(-3.2), '-3.2 m');
});

test('the margin colour warns before the drone must turn back', () => {
  assert.equal(marginTone(flight()), 'ok');
  assert.equal(marginTone(flight({ margin_warning: true, margin_s: 90 })), 'warn');
  assert.equal(marginTone(flight({ margin_warning: true, margin_s: -5 })), 'danger');
  assert.equal(marginTone(flight({ margin_s: null, margin_warning: false })), 'ok');
  assert.equal(marginTone(flight({ margin_s: null, margin_warning: true })), 'warn');
});

test('take-off only from the ground, online and charged', () => {
  assert.equal(takeoffControl({ online: true, flight: flight() }).enabled, true);
  assert.equal(takeoffControl({ online: false, flight: flight() }).enabled, false);
  assert.equal(takeoffControl({ online: false, flight: flight() }).title, 'Drone offline');
  const takingOff = takeoffControl({ online: true, flight: flight({ state: 'taking_off' }) });
  assert.deepEqual([takingOff.enabled, takingOff.title], [false, 'Taking off']);
  const flying = takeoffControl({ online: true, flight: flight({ state: 'flying' }) });
  assert.deepEqual([flying.enabled, flying.title], [false, 'Already flying']);
  const returning = takeoffControl({ online: true, flight: flight({ state: 'returning' }) });
  assert.deepEqual([returning.enabled, returning.title], [false, 'Already flying']);
  const landing = takeoffControl({ online: true, flight: flight({ state: 'landing' }) });
  assert.deepEqual([landing.enabled, landing.title], [false, 'Landing']);
  const emergencyLanding = takeoffControl({
    online: true,
    flight: flight({ state: 'emergency_landing' })
  });
  assert.deepEqual([emergencyLanding.enabled, emergencyLanding.title], [false, 'Landing']);
  const charging = takeoffControl({
    online: true,
    flight: flight({ recharge_remaining_s: 125 })
  });
  assert.equal(charging.enabled, false);
  assert.match(charging.title, /2:05/);
  const notReady = takeoffControl({
    online: true,
    flight: flight({
      state: 'landed',
      takeoff_ready: false,
      takeoff_reason: 'battery 20% is below the 30% take-off minimum'
    })
  });
  assert.deepEqual([notReady.enabled, notReady.title], [
    false,
    'battery 20% is below the 30% take-off minimum'
  ]);
});

test('land only while in the air and not already landing', () => {
  assert.equal(landControl({ online: true, flight: flight() }).enabled, false);
  assert.equal(landControl({ online: false, flight: flight() }).enabled, false);
  assert.equal(landControl({ online: false, flight: flight() }).title, 'Drone offline');
  for (const state of ['taking_off', 'flying', 'returning'] as const) {
    assert.equal(landControl({ online: true, flight: flight({ state }) }).enabled, true);
  }
  assert.equal(landControl({ online: true, flight: flight({ state: 'landing' }) }).enabled, false);
  assert.equal(landControl({ online: true, flight: flight({ state: 'landing' }) }).title, 'Already landing');
  assert.equal(
    landControl({ online: true, flight: flight({ state: 'emergency_landing' }) }).enabled,
    false
  );
  assert.equal(
    landControl({ online: true, flight: flight({ state: 'emergency_landing' }) }).title,
    'Already landing'
  );
});

test('the recharge countdown shows only while recharging', () => {
  assert.equal(rechargeLabel(flight({ recharge_remaining_s: 61 })), 'Recharging 1:01');
  assert.equal(rechargeLabel(flight()), null);
});

test('Move up and Move down give a vertical speed; both at once cancel', () => {
  assert.equal(verticalVelocity(true, false), DRONE_VERTICAL_MPS);
  assert.equal(verticalVelocity(false, true), -DRONE_VERTICAL_MPS);
  assert.equal(verticalVelocity(true, true), 0);
  assert.equal(verticalVelocity(false, false), 0);
});

test('a goal for a drone that is not flying asks for a take-off first', () => {
  assert.equal(droneGoalRefusal({ online: true, flight: flight() }), 'Landed: take off first');
  assert.equal(
    droneGoalRefusal({ online: true, flight: flight({ state: 'taking_off' }) }),
    'Taking off: send the goal once it flies'
  );
  assert.equal(droneGoalRefusal({ online: true, flight: flight({ state: 'landing' }) }), 'Landing');
  assert.equal(droneGoalRefusal({ online: true, flight: flight({ state: 'emergency_landing' }) }), 'Landing');
  assert.equal(droneGoalRefusal({ online: true, flight: flight({ state: 'flying' }) }), null);
  assert.equal(droneGoalRefusal({ online: true, flight: flight({ state: 'returning' }) }), null);
  assert.equal(droneGoalRefusal({ online: true }), null);
  assert.equal(droneGoalRefusal(undefined), null);
});

test('a drone goal flies above the clicked surface; other robots go to it', () => {
  const clicked = { x: 1, y: 2, z: -6, yaw: 0 };
  assert.deepEqual(droneGoal(clicked, { online: true, flight: flight({ state: 'flying' }) }), {
    x: 1,
    y: 2,
    z: -6 + DRONE_GOAL_ABOVE_SURFACE_M,
    yaw: 0
  });
  assert.deepEqual(droneGoal(clicked, { online: true }), clicked);
  assert.deepEqual(droneGoal(clicked, undefined), clicked);
});

test('a 3D map click sends a drone 1 m above the surface it hit, at the hit', () => {
  const ground = { x: 5.28, y: 0, z: 0.1, yaw: 0 };
  const ledge = { x: 3, y: 0, z: 2.2 };
  const flying = { online: true, flight: flight({ state: 'flying' }) };
  assert.deepEqual(mapClickGoal(ground, ledge, flying), { x: 3, y: 0, z: 3.2, yaw: 0 });
  // No displayed surface under the click: no drone goal without fallbackZ,
  // or level flight at fallbackZ when explore-if-unknown supplies drone height.
  assert.equal(mapClickGoal(ground, null, flying), null);
  assert.deepEqual(mapClickGoal(ground, null, flying, 8.9), { x: 5.28, y: 0, z: 8.9, yaw: 0 });
  // Ground robots keep the ground pick.
  assert.deepEqual(mapClickGoal(ground, ledge, { online: true }), ground);
  assert.deepEqual(mapClickGoal(ground, null, undefined), ground);
});

test('an armed Explore here holds only while its drone stays selected, reachable and free to go', () => {
  const flying = { online: true, flight: flight({ state: 'flying' }) };
  const valid = (overrides: Partial<Parameters<typeof exploreHereStillValid>[0]> = {}) =>
    exploreHereStillValid({ robotId: 'd', selected: ['d'], connection: 'live', robot: flying, ...overrides });
  assert.equal(valid(), true);
  assert.equal(valid({ connection: 'mock' }), true);
  assert.equal(valid({ selected: ['g'] }), false);
  assert.equal(valid({ selected: ['d', 'g'] }), false);
  assert.equal(valid({ selected: [] }), false);
  assert.equal(valid({ connection: 'lost' }), false);
  assert.equal(valid({ connection: 'connecting' }), false);
  assert.equal(valid({ robot: undefined }), false);
  assert.equal(valid({ robot: { ...flying, online: false } }), false);
  for (const state of ['landed', 'taking_off', 'returning', 'landing', 'emergency_landing'] as const) {
    assert.equal(valid({ robot: { online: true, flight: flight({ state }) } }), false, state);
  }
  assert.equal(valid({ robot: { online: true, flight: flight({ state: 'flying', operator_task: 'explore_region' }) } }), false);
});
