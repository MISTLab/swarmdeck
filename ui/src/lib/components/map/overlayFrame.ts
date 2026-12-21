import type { Pose } from '../../types/protocol.ts';

/** The per-robot transforms the displayed raster's response carried. */
export type FrameTransforms = Record<string, Pose> | undefined;

/** A rigid planar transform with its rotation precomputed. */
export interface PlanarTransform {
  x: number;
  y: number;
  yaw: number;
  c: number;
  s: number;
}

export function planarTransform(pose: { x: number; y: number; yaw: number }): PlanarTransform {
  return { x: pose.x, y: pose.y, yaw: pose.yaw, c: Math.cos(pose.yaw), s: Math.sin(pose.yaw) };
}

export function applyPlanarTransform(
  transform: PlanarTransform,
  point: { x: number; y: number }
): { x: number; y: number } {
  const { x, y, c, s } = transform;
  return { x: x + point.x * c - point.y * s, y: y + point.x * s + point.y * c };
}

/**
 * The rigid transform that places a robot-local overlay (its network heatmap)
 * on the displayed raster, in 2D and 3D alike. Transform provenance is
 * accepted only from that raster response.
 */
export function overlayFrameOnGlobalGrid(
  robotId: string,
  rasterFrames: FrameTransforms
): Pose | undefined {
  return rasterFrames?.[robotId];
}

/** Extract the planar SE(2) placement (plus Z) from a 4x4 SE(3) T_component_navigation matrix. */
export function planarTransformFromMatrix(matrix: readonly (readonly number[])[]): Pose {
  return {
    x: matrix[0][3],
    y: matrix[1][3],
    z: matrix[2][3],
    yaw: Math.atan2(matrix[1][0], matrix[0][0])
  };
}

/**
 * Resolve the transform placing a robot-local network heatmap onto the
 * displayed map frame. When explicit frame transforms are provided (optimized
 * 2D rasters with X-Map-Transforms or 3D replicas with T_component_navigation),
 * provenance is strict in both local and global modes: only robots present in
 * `frameTransforms` are placed. Legacy/mock views without explicit frame
 * transforms fall back to `fallbackTransform` in global mode and identity in
 * local mode.
 */
export function resolveNetworkOverlayFrame(
  robotId: string,
  frameTransforms: FrameTransforms,
  fallbackTransform: Pose | undefined,
  isLocal: boolean
): { placed: boolean; transform: Pose | undefined } {
  if (frameTransforms !== undefined) {
    const transform = overlayFrameOnGlobalGrid(robotId, frameTransforms);
    return transform ? { placed: true, transform } : { placed: false, transform: undefined };
  }
  return { placed: true, transform: isLocal ? undefined : fallbackTransform };
}

export interface DetectionPositionSource {
  position: { x: number; y: number };
  robot_ids: readonly string[];
  robot_positions?: Record<string, { x: number; y: number; count: number }>;
}

/**
 * Place a reviewed detection (entity or proposal) in the frame of the currently
 * displayed 2D raster or 3D replica.
 *
 * When the object carries per-robot local navigation-frame centroids
 * (`robot_positions`), each contributing robot present in `frames` is projected
 * by its exact frame transform and combined by observation count. When
 * `robot_positions` is absent (older server or legacy persisted record),
 * single-robot objects still reproject via `robotNavigationTransform`, while
 * legacy/mock views with `frames === undefined` pass `object.position` through.
 * Returns `null` when `frames` is explicit and none of the detecting robots
 * belong to the displayed frame.
 */
export function detectionPositionInFrame(
  object: DetectionPositionSource,
  frames: FrameTransforms,
  robotNavigationTransform?: (robotId: string) => Pose | undefined
): { x: number; y: number } | null {
  if (frames === undefined) return object.position;

  const localEntries = object.robot_positions ? Object.entries(object.robot_positions) : [];
  if (localEntries.length > 0) {
    let sumX = 0;
    let sumY = 0;
    let total = 0;
    for (const [robotId, local] of localEntries) {
      const target = frames[robotId];
      if (!target || !(local.count > 0)) continue;
      const placed = applyPlanarTransform(planarTransform(target), local);
      sumX += placed.x * local.count;
      sumY += placed.y * local.count;
      total += local.count;
    }
    return total > 0 ? { x: sumX / total, y: sumY / total } : null;
  }

  if (object.robot_ids.length === 0) return object.position;
  const placedIds = object.robot_ids.filter((id) => Boolean(frames[id]));
  if (placedIds.length === 0) return null;

  if (object.robot_ids.length === 1 && robotNavigationTransform) {
    const rid = object.robot_ids[0];
    const source = robotNavigationTransform(rid);
    const target = frames[rid];
    if (source && target) {
      const yaw = target.yaw - source.yaw;
      const c = Math.cos(yaw);
      const s = Math.sin(yaw);
      return applyPlanarTransform(
        {
          x: target.x - source.x * c + source.y * s,
          y: target.y - source.x * s - source.y * c,
          yaw,
          c,
          s
        },
        object.position
      );
    }
  }

  return object.position;
}
