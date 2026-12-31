export interface MarkerHeights {
  /** Height of the marker's base. */
  bodyZ: number;
  /** Ground height a line is drawn down to under a flying drone, or null. */
  shadowBottom: number | null;
}

/** Below this above the ground a drone is drawn without a line. */
const LINE_MIN_HEIGHT_M = 0.2;

/**
 * Where a robot's marker stands in 3D. Every robot with a finite 3D pose Z is
 * drawn at its own height (matching `mapFrameZ` for routes and goals), falling
 * back to `groundZ` only for legacy 2D-only telemetry without Z. A flying drone
 * also gets a line down to the ground beneath it when terrain is sampled there
 * (drone scout design §5).
 */
export function markerHeights(
  poseZ: number | undefined,
  groundZ: number | undefined,
  flying: boolean
): MarkerHeights {
  const validGround = groundZ !== undefined && Number.isFinite(groundZ) ? groundZ : undefined;
  if (poseZ !== undefined && Number.isFinite(poseZ)) {
    const shadowBottom =
      flying && validGround !== undefined && poseZ - validGround > LINE_MIN_HEIGHT_M
        ? validGround
        : null;
    return { bodyZ: poseZ, shadowBottom };
  }
  return { bodyZ: validGround ?? 0, shadowBottom: null };
}
