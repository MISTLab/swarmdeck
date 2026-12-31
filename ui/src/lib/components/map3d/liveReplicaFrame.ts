import type { ReplicaTacticalSelection } from './replicaTactical.ts';
import { sameDrawnValue } from '../../stores/sameFieldValue.ts';

export const LIVE_REPLICA_FRESHNESS_BUDGET_S = 3;

export interface LiveReplicaPoint {
  x: number;
  y: number;
  z: number;
}

export interface LiveReplicaPose extends LiveReplicaPoint {
  yaw: number;
}

export interface LiveReplicaFreshness {
  pose_s: number;
  goal_s: number | null;
  path_s: number | null;
}

export interface LiveReplicaRobot {
  robot_id: string;
  mission_id: string;
  component_id: string;
  navigation_frame: string;
  T_component_navigation: number[][];
  pose: LiveReplicaPose;
  goal: (LiveReplicaPoint & { yaw: number }) | null;
  planned_path: LiveReplicaPoint[];
  global_planned_path: LiveReplicaPoint[];
  local_planned_path: LiveReplicaPoint[];
  freshness: LiveReplicaFreshness;
  /** The run of the robot's map epoch the telemetry was fenced with. */
  run_id?: string;
  /** The frame revision of the robot's own authority. */
  solution_order?: [number, number];
  /** A deployment composite member's own component and frame revision. */
  member?: { component_id: string; solution_order: [number, number] };
  robot_type?: string;
  nav_status?: string;
  mode?: string;
}

export interface LiveReplicaFrame {
  version: 1;
  mission_id: string;
  session_id: string;
  component_id: string;
  frame_id: string;
  solution_order: [number, number];
  robots: LiveReplicaRobot[];
}

export interface LiveReplicaSelection {
  frame: LiveReplicaFrame;
  receivedAt: number;
}

export function liveReplicaMatchesSelection(
  live: LiveReplicaSelection | null,
  selection: ReplicaTacticalSelection,
  displayedSolutionOrder: unknown
): boolean {
  let displayed: [number, number];
  try {
    displayed = solutionOrder(displayedSolutionOrder, true);
  } catch {
    return false;
  }
  return Boolean(
    live &&
    live.frame.mission_id === selection.sessionId &&
    live.frame.session_id === selection.sessionId &&
    live.frame.component_id === selection.componentId &&
    live.frame.solution_order[0] === displayed[0] &&
    live.frame.solution_order[1] === displayed[1]
  );
}

export class LiveReplicaHttpError extends Error {
  readonly status: number;

  constructor(status: number) {
    super(`Live replica telemetry unavailable (${status})`);
    this.name = 'LiveReplicaHttpError';
    this.status = status;
  }
}

function invalid(message: string): never {
  throw new Error(`Invalid live replica telemetry: ${message}`);
}

function text(value: unknown, field: string): string {
  if (typeof value !== 'string' || value.length === 0) invalid(`${field} is invalid`);
  return value;
}

function number(value: unknown, field: string): number {
  if (typeof value !== 'number' || !Number.isFinite(value)) invalid(`${field} is invalid`);
  return value;
}

function nonnegative(value: unknown, field: string): number {
  const result = number(value, field);
  if (result < 0) invalid(`${field} is invalid`);
  return result;
}

function solutionOrder(value: unknown, allowNullSentinel = false): [number, number] {
  if (allowNullSentinel && value === null) return [0, -1];
  if (!Array.isArray(value) || value.length !== 2 ||
      !Number.isSafeInteger(value[0]) || !Number.isSafeInteger(value[1])) {
    invalid('solution_order is invalid');
  }
  const result: [number, number] = [value[0] as number, value[1] as number];
  if (result[0] < 0 || result[1] < -1 || (result[1] === -1 && result[0] !== 0)) {
    invalid('solution_order is invalid');
  }
  return result;
}

function point(value: unknown, field: string): LiveReplicaPoint {
  if (!value || typeof value !== 'object') invalid(`${field} is invalid`);
  const item = value as Record<string, unknown>;
  return Object.freeze({
    x: number(item.x, `${field}.x`),
    y: number(item.y, `${field}.y`),
    z: item.z === undefined ? 0 : number(item.z, `${field}.z`)
  });
}

function pose(value: unknown, field: string): LiveReplicaPose {
  const item = point(value, field);
  const source = value as Record<string, unknown>;
  return Object.freeze({ ...item, yaw: number(source.yaw, `${field}.yaw`) });
}

function path(value: unknown, field: string): LiveReplicaPoint[] {
  if (!Array.isArray(value)) invalid(`${field} is invalid`);
  return Object.freeze(value.map((item, index) => point(item, `${field}[${index}]`))) as unknown as LiveReplicaPoint[];
}

function matrix(value: unknown): number[][] {
  if (!Array.isArray(value) || value.length !== 4 || value.some((row) => !Array.isArray(row) || row.length !== 4)) {
    invalid('T_component_navigation is invalid');
  }
  const rows = value as unknown[][];
  const result = rows.map((row) => row.map((entry: unknown) => number(entry, 'T_component_navigation')));
  const bottom = result[3];
  if (Math.abs(bottom[0]) > 1e-5 || Math.abs(bottom[1]) > 1e-5 ||
      Math.abs(bottom[2]) > 1e-5 || Math.abs(bottom[3] - 1) > 1e-5) {
    invalid('T_component_navigation is not homogeneous');
  }
  const r = result.slice(0, 3).map((row) => row.slice(0, 3));
  const rowNorms = r.map((row) => Math.hypot(...row));
  const dot = (a: number[], b: number[]) => a.reduce((sum, value, index) => sum + value * b[index], 0);
  if (rowNorms.some((norm) => Math.abs(norm - 1) > 1e-4) ||
      Math.abs(dot(r[0], r[1])) > 1e-4 || Math.abs(dot(r[0], r[2])) > 1e-4 ||
      Math.abs(dot(r[1], r[2])) > 1e-4) {
    invalid('T_component_navigation rotation is invalid');
  }
  const determinant =
    r[0][0] * (r[1][1] * r[2][2] - r[1][2] * r[2][1]) -
    r[0][1] * (r[1][0] * r[2][2] - r[1][2] * r[2][0]) +
    r[0][2] * (r[1][0] * r[2][1] - r[1][1] * r[2][0]);
  if (Math.abs(determinant - 1) > 1e-4) invalid('T_component_navigation rotation is invalid');
  return Object.freeze(result.map((row) => Object.freeze(row))) as unknown as number[][];
}

function freshness(value: unknown): LiveReplicaFreshness {
  if (!value || typeof value !== 'object') invalid('freshness is invalid');
  const item = value as Record<string, unknown>;
  const optionalAge = (entry: unknown, field: string) =>
    entry === null ? null : nonnegative(entry, field);
  return {
    pose_s: nonnegative(item.pose_s, 'freshness.pose_s'),
    goal_s: optionalAge(item.goal_s, 'freshness.goal_s'),
    path_s: optionalAge(item.path_s, 'freshness.path_s')
  };
}

function member(value: unknown): { component_id: string; solution_order: [number, number] } {
  if (!value || typeof value !== 'object') invalid('robot.member is invalid');
  const item = value as Record<string, unknown>;
  return Object.freeze({
    component_id: text(item.component_id, 'robot.member.component_id'),
    solution_order: solutionOrder(item.solution_order)
  });
}

function robot(value: unknown, frame: { mission_id: string; component_id: string }): LiveReplicaRobot {
  if (!value || typeof value !== 'object') invalid('robot is invalid');
  const item = value as Record<string, unknown>;
  const missionId = text(item.mission_id, 'robot.mission_id');
  const componentId = text(item.component_id, 'robot.component_id');
  if (missionId !== frame.mission_id || componentId !== frame.component_id) {
    invalid('robot frame identity does not match response');
  }
  const goal = item.goal === null ? null : pose(item.goal, 'robot.goal');
  return {
    robot_id: text(item.robot_id, 'robot.robot_id'),
    mission_id: missionId,
    component_id: componentId,
    navigation_frame: text(item.navigation_frame, 'robot.navigation_frame'),
    T_component_navigation: matrix(item.T_component_navigation),
    pose: pose(item.pose, 'robot.pose'),
    goal,
    planned_path: path(item.planned_path, 'robot.planned_path'),
    global_planned_path: path(item.global_planned_path ?? [], 'robot.global_planned_path'),
    local_planned_path: path(item.local_planned_path ?? [], 'robot.local_planned_path'),
    freshness: freshness(item.freshness),
    ...(item.run_id === undefined ? {} : { run_id: text(item.run_id, 'robot.run_id') }),
    ...(item.solution_order === undefined ? {} : { solution_order: solutionOrder(item.solution_order) }),
    ...(item.member === undefined ? {} : { member: member(item.member) }),
    robot_type: typeof item.robot_type === 'string' ? item.robot_type : undefined,
    nav_status: typeof item.nav_status === 'string' ? item.nav_status : undefined,
    mode: typeof item.mode === 'string' ? item.mode : undefined
  };
}

export function parseLiveReplicaFrame(value: unknown): LiveReplicaFrame {
  if (!value || typeof value !== 'object') invalid('response is not an object');
  const item = value as Record<string, unknown>;
  if (item.version !== 1 || !Array.isArray(item.robots)) invalid('response envelope is invalid');
  const missionId = text(item.mission_id ?? item.session_id, 'mission_id');
  const sessionId = text(item.session_id ?? item.mission_id, 'session_id');
  return {
    version: 1,
    mission_id: missionId,
    session_id: sessionId,
    component_id: text(item.component_id, 'component_id'),
    frame_id: text(item.frame_id, 'frame_id'),
    solution_order: solutionOrder(item.solution_order),
    robots: item.robots.map((entry) => robot(entry, {
      mission_id: missionId,
      component_id: text(item.component_id, 'component_id')
    }))
  };
}

export function liveReplicaUrl(selection: ReplicaTacticalSelection): string {
  return `/api/autonomy/replicas/components/live/${encodeURIComponent(selection.sessionId)}?component_id=${encodeURIComponent(selection.componentId)}`;
}

export async function fetchLiveReplicaFrame(
  selection: ReplicaTacticalSelection,
  signal?: AbortSignal
): Promise<LiveReplicaFrame | null> {
  const response = await fetch(liveReplicaUrl(selection), { cache: 'no-store', signal });
  if (response.status === 404 || response.status === 409) return null;
  if (!response.ok) throw new LiveReplicaHttpError(response.status);
  const frame = parseLiveReplicaFrame(await response.json());
  if (frame.session_id !== selection.sessionId || frame.component_id !== selection.componentId) {
    invalid('response selection does not match request');
  }
  return frame;
}

/**
 * Whether replacing the live frame `previous` with `next` changes a robot's
 * registration: the frame's identity, or a robot's mission, component, run,
 * navigation frame, frame revision or placement.
 *
 * The frame is polled once a second and carries new poses and freshness ages
 * every time, but the maps draw poses and routes from each robot's own
 * robot_state; the frame only registers them. Coordinates are compared to a
 * micrometre (`sameDrawnValue`).
 */
export function liveRegistrationChanged(
  previous: LiveReplicaSelection | null,
  next: LiveReplicaSelection | null
): boolean {
  if (!previous || !next) return previous !== next;
  const registration = (frame: LiveReplicaFrame) => ({
    ...frame,
    robots: frame.robots.map((robot) => [
      robot.robot_id, robot.mission_id, robot.component_id, robot.navigation_frame,
      robot.run_id ?? null, robot.solution_order ?? null, robot.member ?? null,
      robot.T_component_navigation
    ])
  });
  return !sameDrawnValue(registration(previous.frame), registration(next.frame));
}

export async function postLiveReplicaGoal(
  selection: ReplicaTacticalSelection,
  robotId: string,
  displayedSolutionOrder: [number, number] | null,
  goal: { x: number; y: number; z: number; yaw: number },
  signal?: AbortSignal,
  exploreIfUnknown = false,
  exploreHere = false
): Promise<void> {
  const response = await fetch(`/api/autonomy/replicas/components/live/${encodeURIComponent(selection.sessionId)}/goal`, {
    method: 'POST',
    cache: 'no-store',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({
      robot_id: robotId,
      component_id: selection.componentId,
      solution_order: solutionOrder(displayedSolutionOrder, true),
      goal,
      explore_if_unknown: exploreIfUnknown,
      // A drone's "Explore here"; ordinary goals keep their exact body.
      ...(exploreHere ? { explore_here: true } : {})
    }),
    signal
  });
  if (!response.ok) {
    const body = await response.json().catch(() => null) as { detail?: unknown; error?: unknown } | null;
    const reason = body?.detail ?? body?.error;
    if (typeof reason === 'string') throw new Error(reason);
    throw new LiveReplicaHttpError(response.status);
  }
  const result = await response.json().catch(() => null) as { ok?: unknown } | null;
  if (!result || result.ok !== true) throw new Error('Live replica goal was not accepted');
}
