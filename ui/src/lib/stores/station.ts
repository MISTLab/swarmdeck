type Status = {id: string; phase: string; remaining: number;
  mode?: 'inherit' | 'known' | 'disabled'; charge?: number | null; fault?: string | null;
  scoreboard?: {confirmed: number; score: number | null}
};

let current: Status | undefined;
export function setCondition(value?: Status) {
  current = value;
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
  if (s.scoreboard) {
    parts.push('Confirmed targets ' + s.scoreboard.confirmed);
    if (s.scoreboard.score != null) parts.push('Points ' + s.scoreboard.score);
  }
  return parts.join(' | ');
}
export function connect(code: string, report: (message: string) => void) {
  const match = /^(\d{1,5})\.([A-Za-z0-9_-]{43})$/.exec(code);
  if (!match || Number(match[1]) > 65535) throw Error('Invalid pairing code');
  const [, port, token] = match;
  let running = false;
  let seq = 0;
  let acknowledged = 0;
  let paired = false;
  let observedRun = false;
  let finalized = false;
  let gap = false;
  let failed = false;
  let queue = Promise.resolve();
  async function send(path: string, data: unknown) {
    const response = await fetch('http://127.0.0.1:' + port + path, {
      method: 'POST', redirect: 'error', credentials: 'omit', signal: AbortSignal.timeout(4000),
      headers: { Authorization: 'Bearer ' + token, 'Content-Type': 'application/json' },
      body: JSON.stringify(data)
    });
    if (!response.ok) throw Error('Station rejected request');
    return response.json();
  }
  return {
    async status(): Promise<Status> {
      try {
        const status = await send('/status', {receipt_version: 1});
        running = status.phase === 'running';
        if (running) observedRun = true;
        if (running || status.phase === 'ready') paired = true;
        if (paired && status.phase === 'ended' && !finalized) {
          finalized = true;
          queue = queue.then(async () => {
            const data = {id: status.id, queued: seq, acknowledged, failed: failed || gap || !observedRun};
            const receipt = await send('/receipt', data).catch(() => send('/receipt', data));
            if (receipt.matched !== true) throw Error('Incomplete delivery');
          }).catch(() => report('Event delivery unverified. Notify the experimenter.'));
        }
        return status;
      } catch (error) {
        if (paired) gap = true;
        running = false;
        throw error;
      }
    },
    record(kind: string, data: unknown) {
      if (!running) return;
      const item = { seq: seq++, kind, data, utc: Date.now(), ms: performance.now() };
      queue = queue.then(async () => {
        if (failed) return;
        const receipt = await send('/event', item).catch(() => send('/event', item));
        if (receipt.ack !== item.seq) throw Error('Missing receipt');
        acknowledged++;
      }).catch(() => {
        failed = true;
        report('Incomplete recording. Notify the experimenter.');
      });
    },
    flush: () => queue
  };
}
