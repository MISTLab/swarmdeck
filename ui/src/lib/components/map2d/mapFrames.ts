import type { Point, RobotState } from '../../types/protocol.ts';
import {
  applyPlanarTransform,
  type FrameTransforms,
  type PlanarTransform
} from '../map/overlayFrame.ts';

export type { FrameTransforms };

export function hasQualifiedRasterFrame(
  robot: Pick<RobotState, 'robot_id' | 'navigation_transform'>,
  frames: FrameTransforms
): boolean {
  return !robot.navigation_transform || Boolean(frames?.[robot.robot_id]);
}

/**
 * Map members the displayed raster has no transform for. The 3D scene draws
 * them but the canvas cannot, so it names them rather than dropping them
 * silently.
 */
export function membersRasterCannotPlace(
  members: readonly Pick<RobotState, 'robot_id' | 'navigation_transform'>[],
  frames: FrameTransforms
): string[] {
  return members.filter((robot) => !hasQualifiedRasterFrame(robot, frames)).map((robot) => robot.robot_id);
}

/**
 * The correction between the transform a robot's telemetry was published with
 * and the one baked into the displayed raster. `undefined` when the robot
 * needs none, `null` when the raster cannot place it.
 */
export function rasterProjection(
  robot: Pick<RobotState, 'robot_id' | 'navigation_transform'>,
  frames: FrameTransforms
): PlanarTransform | null | undefined {
  const source = robot.navigation_transform;
  if (!source) return undefined;
  const target = frames?.[robot.robot_id];
  if (!target) return null;
  const yaw = target.yaw - source.yaw;
  const c = Math.cos(yaw), s = Math.sin(yaw);
  return {
    x: target.x - source.x * c + source.y * s,
    y: target.y - source.x * s - source.y * c,
    yaw,
    c,
    s
  };
}

/** Place recorded world-frame trail points on the displayed raster. */
export function projectTrailToRaster(
  points: readonly { x: number; y: number }[],
  projection: PlanarTransform | null | undefined
): { x: number; y: number }[] {
  if (projection === undefined) return points as { x: number; y: number }[];
  if (projection === null) return [];
  return points.map((point) => applyPlanarTransform(projection, point));
}

/** Re-express one coherent telemetry packet in the transform baked into the raster. */
export function projectRobotToRaster(robot: RobotState, frames: FrameTransforms): RobotState | null {
  const projection = rasterProjection(robot, frames);
  if (projection === undefined) return robot;
  if (projection === null) return null;
  // Compose once per packet; every path vertex shares this rigid transform.
  const point = <T extends Point & { yaw?: number }>(value: T): T => ({
    ...value,
    ...applyPlanarTransform(projection, value),
    ...(value.yaw === undefined ? {} : { yaw: value.yaw + projection.yaw })
  });
  return {
    ...robot,
    pose: point(robot.pose),
    pad_exclusions: robot.pad_exclusions?.map(point),
    goal: robot.goal ? point(robot.goal) : null,
    planned_path: robot.planned_path.map(point),
    global_planned_path: robot.global_planned_path?.map(point),
    local_planned_path: robot.local_planned_path?.map(point)
  };
}

export class RasterRobotProjectionCache {
  private entries = new WeakMap<RobotState, { key: string; value: RobotState | null }>();

  project(robot: RobotState, frames: FrameTransforms): RobotState | null {
    const key = JSON.stringify([robot.navigation_transform, frames?.[robot.robot_id]]);
    const cached = this.entries.get(robot);
    if (cached?.key === key) return cached.value;
    const value = projectRobotToRaster(robot, frames);
    this.entries.set(robot, { key, value });
    return value;
  }
}

/**
 * The same correction for a robot's trail. Recomputed only when the trail
 * gained a point or the raster changed the transform it was published with: a
 * trail is six hundred points and the canvas redraws for many other reasons.
 */
export class RasterTrailProjectionCache {
  private entries = new Map<
    string,
    { key: string; length: number; last: unknown; value: { x: number; y: number }[] }
  >();

  project(
    robot: Pick<RobotState, 'robot_id' | 'navigation_transform'>,
    points: readonly { x: number; y: number }[],
    frames: FrameTransforms
  ): { x: number; y: number }[] {
    const key = JSON.stringify([robot.navigation_transform, frames?.[robot.robot_id]]);
    const last = points[points.length - 1] ?? null;
    const cached = this.entries.get(robot.robot_id);
    if (cached && cached.key === key && cached.length === points.length && cached.last === last) {
      return cached.value;
    }
    const value = projectTrailToRaster(points, rasterProjection(robot, frames));
    this.entries.set(robot.robot_id, { key, length: points.length, last, value });
    return value;
  }

  clear() {
    this.entries.clear();
  }
}
