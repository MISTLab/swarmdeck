/** Wrap an angle in radians to (-pi, pi]. */
export function wrapAngle(angle: number): number {
  while (angle > Math.PI) angle -= Math.PI * 2;
  while (angle < -Math.PI) angle += Math.PI * 2;
  return angle;
}

/**
 * Convert 3D orbit camera yaw (where -pi/2 looks +Y North) to 2D canvas
 * rotation (where 0 puts +Y North at the top of the screen).
 */
export function rotation2DFromYaw3D(yaw3D: number): number {
  return wrapAngle(yaw3D + Math.PI / 2);
}

/**
 * Convert 2D canvas rotation (where 0 puts +Y North at the top of the screen)
 * to 3D orbit camera yaw (where -pi/2 looks +Y North).
 */
export function yaw3DFromRotation2D(rotation2D: number): number {
  return wrapAngle(rotation2D - Math.PI / 2);
}

export const NORTH_ROTATION_STORAGE_KEY = 'swarmdeck.map.northRotation';

export function loadNorthRotation(storage?: Pick<Storage, 'getItem'> | null): number {
  try {
    const raw = storage?.getItem(NORTH_ROTATION_STORAGE_KEY);
    if (raw === null || raw === undefined) return 0;
    const parsed = Number(raw);
    return Number.isFinite(parsed) ? wrapAngle(parsed) : 0;
  } catch {
    return 0;
  }
}

export function saveNorthRotation(
  rotation: number,
  storage?: Pick<Storage, 'setItem'> | null
): number {
  const wrapped = Number.isFinite(rotation) ? wrapAngle(rotation) : 0;
  try {
    storage?.setItem(NORTH_ROTATION_STORAGE_KEY, String(wrapped));
  } catch {}
  return wrapped;
}
