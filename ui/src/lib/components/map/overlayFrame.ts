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
