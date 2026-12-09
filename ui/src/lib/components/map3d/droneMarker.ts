export interface MarkerHeights {
  /** Height of the marker's base. */
  bodyZ: number;
  /** Ground height a line is drawn down to under a flying drone, or null. */
  shadowBottom: number | null;
}

/** Below this above the ground a drone is drawn without a line. */
const LINE_MIN_HEIGHT_M = 0.2;

/**
 * Where a robot's marker stands in 3D. A ground robot stands on the ground
 * under it; a drone is drawn at its own height, with a line down to the
 * ground so its height reads at a glance (drone scout design §5).
 */
export function markerHeights(poseZ: number | undefined, groundZ: number, flying: boolean): MarkerHeights {
  if (!flying || poseZ === undefined || !Number.isFinite(poseZ)) {
    return { bodyZ: groundZ, shadowBottom: null };
  }
  return { bodyZ: poseZ, shadowBottom: poseZ - groundZ > LINE_MIN_HEIGHT_M ? groundZ : null };
}
