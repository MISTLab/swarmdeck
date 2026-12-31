import type { ClientMessage } from '../types/protocol';

export const participantMode = typeof location !== 'undefined'
  && new URLSearchParams(location.search).get('ideas') === '1';

type Status = {id: string; phase: string; remaining: number; event_count?: number;
  mode?: 'inherit' | 'known' | 'disabled'; charge?: number | null; fault?: string | null;
  scoreboard?: {confirmed: number; score: number | null};
  mirror_available?: boolean;
  perimeter?: {
    mission_id: string;
    width: number;
    depth: number;
    starts: Record<string, { x: number; y: number; yaw: number }>;
  };
  mission?: {
    interrupted?: boolean;
    found: number; decoys: number; gain_cents: number; loss_cents: number | null;
    net_cents: number | null; observed_robots: number; missing_robots: string[]; exited: string[];
  }
};

let current: Status | undefined;
export function setCondition(value?: Status) {
  current = value;
}

// The exterior is known at setup. No interior geometry or package labels
// cross the participant boundary. Use the current raster's own transform.
export function trialPerimeter(mission: string, robot: string, epoch: number,
  frame: {x: number; y: number; yaw: number} | undefined) {
  const outline = current?.perimeter;
  if (current?.phase !== 'running' || !outline || outline.mission_id !== mission ||
      epoch !== 0 || !frame || !Object.hasOwn(outline.starts, robot)) return;
  const home = outline.starts[robot];
  const angle = frame.yaw - home.yaw;
  const c = Math.cos(angle), s = Math.sin(angle);
  const w = outline.width / 2, h = outline.depth / 2;
  return [[-w,-h],[w,-h],[w,h],[-w,h]].map(([x,y]) => ({
    x: frame.x + c*(x-home.x) - s*(y-home.y),
    y: frame.y + s*(x-home.x) + c*(y-home.y)
  }));
}

export function participantCommandAllowed(msg: ClientMessage) {
  // Releasing a held drive control on unmount must still stop that command.
  if (msg.type === 'drive' && msg.payload.linear === 0 && msg.payload.angular === 0 &&
    (msg.payload.vertical ?? 0) === 0) return true;
  if (current?.phase !== 'running') return false;
  switch (msg.type) {
    case 'start_explore':
    case 'stop_explore':
    case 'cancel_goal':
    case 'return_home':
    case 'drive':
    case 'switch_camera':
    case 'arm_camera_goal':
    case 'select_robots':
      return true;
    default:
      return false;
  }
}

export function goalPolicy(id: string) {
  const live = current?.phase === 'running' ? current : undefined;
  return {
    blocked: !!current && (!live || live.mode === 'disabled' || live.fault === id || live.charge === 0),
    knownOnly: live?.mode === 'known'
  };
}

export function trialSummary(s: Status) {
  const parts = [s.phase, s.remaining + ' s'];
  if (s.charge != null) parts.push('Simulated battery ' + Math.ceil(s.charge) + '%');
  if (s.fault) parts.push(s.fault + ' goals unavailable');
  if (s.mission) {
    const m = s.mission;
    const amount = (n: number) => (n / 100).toFixed(2);
    parts.push('Found ' + m.found, 'Decoys ' + m.decoys, 'Gain ' + amount(m.gain_cents));
    if (m.loss_cents != null) parts.push('Loss ' + amount(m.loss_cents));
    if (m.net_cents != null) parts.push('Net ' + amount(m.net_cents));
    parts.push('Observed ' + m.observed_robots, 'Exited ' + m.exited.length);
    if (m.missing_robots.length) parts.push('Missing ' + m.missing_robots.join(', '));
    if (m.interrupted) parts.push('Simulator feed interrupted. Score incomplete.');
  }
  if (s.scoreboard) {
    parts.push('Confirmed targets ' + s.scoreboard.confirmed);
    if (s.scoreboard.score != null) parts.push('Points ' + s.scoreboard.score);
  }
  return parts.join(' | ');
}
// A cancelled or replaced code cannot recover by polling the same station.
export class PairingExpired extends Error {}
class EventRejected extends Error {}

export function connect(code: string, report: (message: string) => void) {
  const match = /^([1-9]\d{0,4})\.([A-Za-z0-9_-]{43})$/.exec(code.trim());
  if (!match || Number(match[1]) > 65535) throw Error('Invalid pairing code');
  const [, port, token] = match;
  let running = false;
  let mirrorAvailable = false;
  let seq = 0;
  let acknowledged = 0;
  let trialId: string | undefined;
  let observedRun = false;
  let finalized = false;
  let gap = false;
  let draining = false;
  let rejected = false;
  let queue = Promise.resolve();
  const pending: Array<{ seq: number; kind: string; data: unknown; utc: number; ms: number }> = [];
  async function send(path: string, data: unknown) {
    // Retry only initial verification when the gateway signals a temporary
    // telemetry gap. Never replay a command or replace a rejected pairing.
    const retries = path === '/status' && !trialId ? 2 : 0;
    for (let attempt = 0; ; attempt++) {
      const response = await fetch('http://127.0.0.1:' + port + path, {
        method: 'POST', redirect: 'error', credentials: 'same-origin', signal: AbortSignal.timeout(4000),
        headers: { Authorization: 'Bearer ' + token, 'Content-Type': 'application/json' },
        body: JSON.stringify(data)
      });
      if (response.ok) return response.json();
      if (response.status === 403) throw new PairingExpired();
      if (response.status === 400) throw new EventRejected();
      if (attempt >= retries || response.status !== 503 || response.headers.get('Retry-After') !== '1') {
        throw Error('Station rejected request');
      }
      await new Promise(resolve => setTimeout(resolve, 1000));
    }
  }
  // A lost response may follow a committed write. Retry the original event
  // unchanged, in order, and retain it until a later poll can confirm the ack.
  async function drain() {
    while (pending.length) {
      const item = pending[0];
      try {
        const receipt = await send('/event', item).catch(error => {
          if (error instanceof EventRejected || error instanceof PairingExpired) throw error;
          return send('/event', item);
        });
        if (receipt.ack !== item.seq) throw new EventRejected();
        acknowledged++;
        pending.shift();
      } catch (error) {
        rejected = error instanceof EventRejected || error instanceof PairingExpired;
        report(rejected ? 'Incomplete recording. Notify the experimenter.'
          : 'Event delivery delayed. Keep this tab open and notify the experimenter.');
        return;
      }
    }
  }
  function scheduleDrain() {
    if (draining || rejected || finalized || !pending.length) return;
    draining = true;
    queue = queue.then(drain).finally(() => draining = false);
  }
  return {
    async mirror(frame: Blob, signal: AbortSignal) {
      if (!running || !mirrorAvailable || signal.aborted || frame.type !== 'image/jpeg' ||
          frame.size === 0 || frame.size > 250_000) return;
      const response = await fetch('http://127.0.0.1:' + port + '/mirror', {
        method: 'POST', redirect: 'error', credentials: 'same-origin',
        signal: AbortSignal.any([signal, AbortSignal.timeout(4000)]),
        headers: { Authorization: 'Bearer ' + token, 'Content-Type': 'image/jpeg' },
        body: frame
      });
      if (!response.ok) throw Error('Preview unavailable');
    },
    async status(): Promise<Status> {
      try {
        const status: Status = await send('/status', {receipt_version: 1});
        if (!status.id || (trialId && trialId !== status.id)) throw new PairingExpired();
        if (!['ready', 'running', 'ended'].includes(status.phase)) throw Error('Station unavailable');
        if (!trialId && status.phase !== 'ended') {
          // After a page reload the station already owns the previous events.
          // Never resubmit seq 0 or certify the disconnected interval as complete.
          const count = status.event_count ?? 0;
          if (!Number.isSafeInteger(count) || count < 0) throw Error('Invalid event count');
          trialId = status.id;
          seq = acknowledged = count;
          if (status.phase === 'running') {
            gap = true;
            report('Joined after the clock started. Recording may be incomplete.');
          }
        }
        running = status.phase === 'running';
        mirrorAvailable = status.mirror_available === true;
        if (running) observedRun = true;
        scheduleDrain();
        if (trialId && status.phase === 'ended' && !finalized) {
          finalized = true;
          queue = queue.then(async () => {
            const data = {id: status.id, queued: seq, acknowledged, failed: pending.length > 0 || gap || !observedRun};
            const receipt = await send('/receipt', data).catch(() => send('/receipt', data));
            if (receipt.matched !== true) throw Error('Incomplete delivery');
          }).catch(() => report('Event delivery unverified. Notify the experimenter.'));
        }
        return status;
      } catch (error) {
        if (trialId) gap = true;
        running = false;
        throw error;
      }
    },
    record(kind: string, data: unknown) {
      if (!running) return;
      if (!rejected) pending.push({ seq, kind, data, utc: Date.now(), ms: performance.now() });
      seq++;
      scheduleDrain();
    },
    flush: () => queue
  };
}
