import assert from 'node:assert/strict';
import test from 'node:test';

import {
  DRONE_VERTICAL_MPS,
  flightStateLabel,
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
});

test('the margin colour warns before the drone must turn back', () => {
  assert.equal(marginTone(flight()), 'ok');
  assert.equal(marginTone(flight({ margin_warning: true, margin_s: 90 })), 'warn');
  assert.equal(marginTone(flight({ margin_warning: true, margin_s: -5 })), 'danger');
});

test('take-off only from the ground, online and charged', () => {
  assert.equal(takeoffControl({ online: true, flight: flight() }).enabled, true);
  assert.equal(takeoffControl({ online: false, flight: flight() }).enabled, false);
  const flying = takeoffControl({ online: true, flight: flight({ state: 'flying' }) });
  assert.deepEqual([flying.enabled, flying.title], [false, 'Already flying']);
  const charging = takeoffControl({
    online: true,
    flight: flight({ recharge_remaining_s: 125 })
  });
  assert.equal(charging.enabled, false);
  assert.match(charging.title, /2:05/);
});

test('land only while in the air and not already landing', () => {
  assert.equal(landControl({ online: true, flight: flight() }).enabled, false);
  for (const state of ['taking_off', 'flying', 'returning'] as const) {
    assert.equal(landControl({ online: true, flight: flight({ state }) }).enabled, true);
  }
  assert.equal(landControl({ online: true, flight: flight({ state: 'landing' }) }).enabled, false);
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
