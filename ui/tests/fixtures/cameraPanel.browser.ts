import { mount, tick, unmount } from 'svelte';
import CameraPanel from '../../src/lib/components/video/CameraPanel.svelte';
import { actions } from '../../src/lib/api/connection';
import { fleet } from '../../src/lib/stores/fleet.svelte';
import type { RobotState } from '../../src/lib/types/protocol';

// Keep the real decoder, player, timers and selection logic. No websocket is
// started and the only requests reaching the simulator are HLS reads.
actions.switchCamera = () => {};
let peerAttempts = 0;
class UnreachablePeer {
  constructor() { peerAttempts++; }
  addTransceiver() { return { receiver: {} }; }
  async createOffer() { return new Promise(() => {}); }
  close() {}
}
Object.defineProperty(window, 'RTCPeerConnection', { value: UnreachablePeer });
const root = document.querySelector('main')!;
const ids = ['robot_0', 'robot_1', 'robot_2', 'robot_3'];
for (const id of ids) {
  const robot: RobotState = {
    type: 'robot_state', robot_id: id, robot_type: 'agilex_bunker', adapter: 'adapter_sim/0.1.0',
    t_wall: 0, t_mono: 0, t_sess: 0, pose: { x: 0, y: 0, yaw: 0 },
    battery: 1, mode: 'idle', nav_status: 'idle', goal: null,
    planned_path: [], capabilities: ['camera'], unattended_s: 0, online: true
  };
  fleet.apply(robot);
}
const mounted = mount(CameraPanel, { target: root });
try {
  for (const id of ids) {
    const start = performance.now();
    fleet.focus(id);
    await tick();
    const video = root.querySelector('video')!;
    let frames = 0;
    let timeToFrameMs = 0;
    await new Promise<void>((resolve, reject) => {
      const timer = setTimeout(() => reject(new Error(id + ' no playback: ' + root.innerText)), 52_000);
      function decoded() {
        if (!frames) timeToFrameMs = Math.round(performance.now() - start);
        frames++;
        if (frames >= 3 && video.videoWidth > 0 && root.innerText.includes('FPS')) {
          clearTimeout(timer);
          resolve();
        } else {
          video.requestVideoFrameCallback(decoded);
        }
      }
      video.requestVideoFrameCallback(decoded);
    });
    await fetch('/__observations', {
      method: 'POST',
      body: JSON.stringify({ id, timeToFrameMs, frames, width: video.videoWidth, peerAttempts })
    });
  }
} catch (error) {
  await fetch('/__observations', { method: 'POST', body: JSON.stringify({ error: String(error) }) });
} finally {
  await unmount(mounted);
}
