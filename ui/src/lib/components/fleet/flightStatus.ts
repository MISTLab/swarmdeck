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
