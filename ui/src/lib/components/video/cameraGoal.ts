type XY = { x: number; y: number };

/** Where `object-contain` draws the video inside its element, in element px. */
export interface VideoFrameRect {
  left: number;
  top: number;
  width: number;
  height: number;
}

/** A click as fractions of the video frame's width and height (0..1). */
export interface VideoFramePoint {
  u: number;
  v: number;
}

/**
 * The letterboxed rectangle a `vw` x `vh` video occupies in a `cw` x `ch`
 * element, or null while either size is unknown.
 */
export function videoFrameRect(cw: number, ch: number, vw: number, vh: number): VideoFrameRect | null {
  if (cw <= 0 || ch <= 0 || vw <= 0 || vh <= 0) return null;
  const videoAspect = vw / vh;
  if (cw / ch > videoAspect) {
    const width = ch * videoAspect;
    return { left: (cw - width) / 2, top: 0, width, height: ch };
  }
  const height = cw / videoAspect;
  return { left: 0, top: (ch - height) / 2, width: cw, height };
}

/** A click in element px as a point of the video frame, or null in the letterbox. */
export function videoFramePoint(click: XY, frame: VideoFrameRect): VideoFramePoint | null {
  const u = (click.x - frame.left) / frame.width;
  const v = (click.y - frame.top) / frame.height;
  if (!(u >= 0 && u <= 1 && v >= 0 && v <= 1)) return null;
  return { u, v };
}

/** What a camera goal click reads and changes, injected by CameraPanel. */
export interface CameraGoalHost {
  goalMode(): boolean;
  /** The robot whose camera is shown; the only robot a click can send. */
  robotId(): string | null;
  canCameraGoal(robotId: string): boolean;
  sendGoal(robotId: string, point: VideoFramePoint): Promise<void>;
  goalRefused(robotId: string, reason: unknown): void;
  cancelGoalMode(): void;
}

/**
 * A click on the camera view in goal mode sends the shown robot to the ground
 * under it and ends goal mode, as a click on the map does. A click in the
 * letterbox, or on a robot that cannot project clicks, does nothing.
 * Returns whether the click was taken as a goal.
 */
export function cameraGoalClick(host: CameraGoalHost, point: VideoFramePoint | null): boolean {
  if (!host.goalMode() || !point) return false;
  const robotId = host.robotId();
  if (!robotId || !host.canCameraGoal(robotId)) return false;
  void host.sendGoal(robotId, point).catch((reason) => host.goalRefused(robotId, reason));
  host.cancelGoalMode();
  return true;
}

/** Ask the backend to send `robotId` to the ground under a camera click. */
export async function postCameraGoal(
  robotId: string,
  point: VideoFramePoint,
  exploreIfUnknown = false,
  fetchImpl: typeof fetch = fetch
): Promise<void> {
  const response = await fetchImpl(`/api/robot/${encodeURIComponent(robotId)}/camera_goal`, {
    method: 'POST',
    cache: 'no-store',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ u: point.u, v: point.v, explore_if_unknown: exploreIfUnknown })
  });
  if (response.ok) return;
  const body = (await response.json().catch(() => null)) as { error?: unknown; reason?: unknown } | null;
  throw new CameraGoalRefusal(
    typeof body?.error === 'string' ? body.error : `camera goal ${response.status}`,
    typeof body?.reason === 'string' ? body.reason : null
  );
}

/** A camera goal the backend refused: its message, and the reason code when given. */
export class CameraGoalRefusal extends Error {
  readonly reason: string | null;

  constructor(message: string, reason: string | null) {
    super(message);
    this.name = 'CameraGoalRefusal';
    this.reason = reason;
  }
}

/** A drone refused a camera goal because it is landed: offer to launch it. */
export function offersTakeoff(refusal: unknown): boolean {
  return refusal instanceof CameraGoalRefusal && refusal.reason === 'not_flying';
}

/**
 * Whether a click on the camera view can be a goal. An armed "Explore here"
 * waits for a click on the 2D or 3D map: the camera goal has no explore-here.
 */
export function cameraTakesGoalClicks(goalMode: boolean, exploreHereRobot: string | null): boolean {
  return goalMode && exploreHereRobot === null;
}
