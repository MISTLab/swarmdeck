import type { FlightState, FlightTelemetry } from '../../types/protocol.ts';

const LABELS: Record<FlightState, string> = {
  landed: 'LANDED',
  taking_off: 'TAKING OFF',
  flying: 'FLYING',
  returning: 'RETURNING',
  landing: 'LANDING',
  emergency_landing: 'EMERGENCY LANDING'
};

export function flightStateLabel(flight: Pick<FlightTelemetry, 'state' | 'operator_task'>): string {
  if (flight.state === 'flying' && flight.operator_task === 'explore_region') return 'EXPLORING REGION';
  return LABELS[flight.state] ?? String(flight.state).toUpperCase();
}

export function formatDuration(seconds: number | null | undefined): string {
  if (seconds === null || seconds === undefined || !Number.isFinite(seconds)) return '—';
  const total = Math.max(0, Math.round(seconds));
  return `${Math.floor(total / 60)}:${String(total % 60).padStart(2, '0')}`;
}

export function heightLabel(height: number | null | undefined): string | null {
  if (height === null || height === undefined || !Number.isFinite(height)) {
    return null;
  }
  const formatted = height.toFixed(1);
  return `${formatted === '-0.0' ? '0.0' : formatted} m`;
}

export type MarginTone = 'ok' | 'warn' | 'danger';

/** Red once the flight left no longer covers the trip home, amber as it nears it. */
export function marginTone(flight: Pick<FlightTelemetry, 'margin_s' | 'margin_warning'>): MarginTone {
  if (flight.margin_s !== null && flight.margin_s <= 0) return 'danger';
  return flight.margin_warning ? 'warn' : 'ok';
}

export interface FlightControl {
  enabled: boolean;
  title: string;
}

type FlightRobot = { online: boolean; flight?: FlightTelemetry | null };

export function takeoffControl(robot: FlightRobot): FlightControl {
  const flight = robot.flight;
  if (!robot.online || !flight) return { enabled: false, title: 'Drone offline' };
  if (flight.state !== 'landed') {
    if (flight.state === 'taking_off') return { enabled: false, title: 'Taking off' };
    if (flight.state === 'landing' || flight.state === 'emergency_landing') {
      return { enabled: false, title: 'Landing' };
    }
    return { enabled: false, title: 'Already flying' };
  }
  if (flight.recharge_remaining_s !== null && flight.recharge_remaining_s > 0) {
    return {
      enabled: false,
      title: `Recharging: ${formatDuration(flight.recharge_remaining_s)} left`
    };
  }
  if (flight.takeoff_ready === false) {
    return { enabled: false, title: flight.takeoff_reason ?? '' };
  }
  return { enabled: true, title: 'Arm and climb to the take-off height' };
}

export function landControl(robot: FlightRobot): FlightControl {
  const flight = robot.flight;
  if (!robot.online || !flight) return { enabled: false, title: 'Drone offline' };
  if (!['taking_off', 'flying', 'returning'].includes(flight.state)) {
    return { enabled: false, title: flight.state === 'landed' ? 'Already landed' : 'Already landing' };
  }
  return { enabled: true, title: 'Land here, on observed flat ground (or the nearest such spot)' };
}

export function rechargeLabel(flight: Pick<FlightTelemetry, 'recharge_remaining_s'>): string | null {
  const left = flight.recharge_remaining_s;
  return left !== null && left > 0 ? `Recharging ${formatDuration(left)}` : null;
}

/** Move up / Move down speed, m/s; the drone's adapter narrows it to its limits. */
export const DRONE_VERTICAL_MPS = 0.5;

export function verticalVelocity(rise: boolean, descend: boolean): number {
  if (rise === descend) return 0;
  return rise ? DRONE_VERTICAL_MPS : -DRONE_VERTICAL_MPS;
}

/** Why a goal cannot be sent to this drone now; null for any other robot. */
export function droneGoalRefusal(robot: FlightRobot | undefined): string | null {
  const state = robot?.flight?.state;
  if (!state) return null;
  if (state === 'landed') return 'Landed: take off first';
  if (state === 'taking_off') return 'Taking off: send the goal once it flies';
  if (state === 'landing' || state === 'emergency_landing') return 'Landing';
  return null;
}

/**
 * A drone flies this far above the surface a 3D goal click lands on (a floor,
 * a pit's bottom, a ledge): the height its adapter gives a camera goal on a
 * surface (drone_bridge.DRONE_GOAL_ABOVE_SURFACE_M).
 */
export const DRONE_GOAL_ABOVE_SURFACE_M = 1.0;

/** The goal click for this robot: a drone flies above the clicked surface. */
export function droneGoal<T extends { z: number }>(goal: T, robot: FlightRobot | undefined): T {
  return robot?.flight ? { ...goal, z: goal.z + DRONE_GOAL_ABOVE_SURFACE_M } : goal;
}

/**
 * A 3D map click as a goal for this robot. A drone flies
 * DRONE_GOAL_ABOVE_SURFACE_M above the displayed surface the click hit, at
 * the hit; when the click lands in unknown space (no surface) and a finite
 * `fallbackZ` is supplied (explore-if-unknown mode), the drone flies level at
 * `fallbackZ` toward the ground pick; otherwise null. Any other robot goes to
 * the ground pick.
 */
export function mapClickGoal<T extends { x: number; y: number; z: number; yaw: number }>(
  ground: T,
  surface: { x: number; y: number; z: number } | null,
  robot: FlightRobot | undefined,
  fallbackZ?: number
): T | { x: number; y: number; z: number; yaw: number } | null {
  if (!robot?.flight) return ground;
  if (!surface) {
    if (fallbackZ !== undefined && Number.isFinite(fallbackZ)) {
      return { x: ground.x, y: ground.y, z: fallbackZ, yaw: ground.yaw };
    }
    return null;
  }
  return droneGoal({ x: surface.x, y: surface.y, z: surface.z, yaw: ground.yaw }, robot);
}

/**
 * Whether an armed "Explore here" still stands: its drone is the whole
 * selection, the link is up, and the drone is online, flying and free of an
 * operator task. Anything else drops the armed intent.
 */
export function exploreHereStillValid(armed: {
  robotId: string;
  selected: readonly string[];
  connection: string;
  robot: FlightRobot | undefined;
}): boolean {
  const { robotId, selected, connection, robot } = armed;
  return (
    selected.length === 1 &&
    selected[0] === robotId &&
    (connection === 'live' || connection === 'mock') &&
    Boolean(robot?.online) &&
    robot?.flight?.state === 'flying' &&
    !robot.flight.operator_task
  );
}
