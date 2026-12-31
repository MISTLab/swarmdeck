export type CameraTransport = 'webrtc' | 'hls';

export type CameraStreamAttempt = Readonly<{
  generation: number;
  robotId: string;
  transport: CameraTransport;
}>;

/** Fence callbacks from a previous robot or transport attempt. */
export class CameraStreamGate {
  #generation = 0;

  begin(robotId: string, transport: CameraTransport): CameraStreamAttempt {
    this.#generation += 1;
    return { generation: this.#generation, robotId, transport };
  }

  invalidate(): void {
    this.#generation += 1;
  }

  isCurrent(attempt: CameraStreamAttempt, robotId: string | null): boolean {
    return attempt.generation === this.#generation && attempt.robotId === robotId;
  }
}

export function hlsCameraUrl(robotId: string): string {
  return `/hls/${encodeURIComponent(robotId)}/index.m3u8`;
}

/** A forwarded simulator dashboard can reach the HTTP proxy while its ICE
 * media port stays on the remote network. Leave direct LAN and robot
 * connections on low-latency WebRTC. */
export function initialCameraTransport(hostname: string, adapter?: string): CameraTransport {
  const loopback = hostname === 'localhost' || hostname === '127.0.0.1' || hostname === '[::1]';
  return loopback && adapter?.startsWith('adapter_sim/') ? 'hls' : 'webrtc';
}

export function cameraRetryDelayMs(failures: number): number {
  const boundedFailures = Math.max(1, Math.min(5, Math.trunc(failures)));
  return Math.min(30_000, 2_000 * 2 ** (boundedFailures - 1));
}

export function decodedFrameIsStalled(
  lastFrameAt: number,
  now: number,
  timeoutMs: number
): boolean {
  return lastFrameAt > 0 && now - lastFrameAt > timeoutMs;
}
