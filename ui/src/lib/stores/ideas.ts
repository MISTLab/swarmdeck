// Optional loopback pretest transport. Never sends robot commands.
let sink: ((kind: string, data: unknown) => void) | undefined;
export function setRecorder(fn: typeof sink) {
  sink = fn;
}
type Entry = { seq: number; ms: number; utc: number; kind: string; data: unknown };
type Trial = { participant: string; id: string; start: number; events: Entry[] };
let active: Trial | undefined;

export function startTrial(participant: string) {
  if (active || !/^[A-Za-z0-9_-]{1,48}$/.test(participant)) throw Error('Invalid code or active trial');
  active = { participant, id: crypto.randomUUID(), start: performance.now(), events: [] };
  record('start');
}

export function record(kind: string, data: unknown = null) {
  sink?.(kind, data);
  if (!active) return;
  const { events, start } = active;
  events.push({ seq: events.length, ms: performance.now() - start, utc: Date.now(), kind, data });
}

export function selection(before: string[], after: string[]) {
  if ((!active && !sink) || (before.length === after.length && before.every((v,i) => after[i] === v))) return;
  const switched = before.length === 1 && after.length === 1;
  record(switched ? 'robot_switch' : 'selection', { before: [...before], after: [...after] });
}

export function stopTrial() {
  if (!active) throw Error('No trial');
  record('stop');
  const { participant, id, events } = active;
  active = undefined;
  return { participant, id, events };
}

export async function pack(trial: ReturnType<typeof stopTrial>) {
  const body = JSON.stringify(trial);
  const hash = await crypto.subtle.digest('SHA-256', new TextEncoder().encode(body));
  const sha256 = Array.from(new Uint8Array(hash), b => b.toString(16).padStart(2, '0')).join('');
  return JSON.stringify({ body, sha256 });
}
