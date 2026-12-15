import { createHash } from 'node:crypto';
import { readFileSync } from 'node:fs';
import { pathToFileURL } from 'node:url';
import { setTimeout as wait } from 'node:timers/promises';

export function verify(raw) {
  const { body, sha256 } = JSON.parse(raw);
  if (createHash('sha256').update(body).digest('hex') !== sha256) throw Error('Checksum mismatch');
  const trial = JSON.parse(body);
  const { participant, id, events } = trial;
  if (typeof participant !== 'string' || !/^[A-Za-z0-9_-]{1,48}$/.test(participant)
      || typeof id !== 'string' || !id || !Array.isArray(events)
      || events[0]?.kind !== 'start' || events.at(-1)?.kind !== 'stop') throw Error('Incomplete session');
  let previous = 0, clientSeq = 0;
  for (const [i, e] of events.entries()) {
    if (e.seq !== i || !Number.isFinite(e.ms) || e.ms < previous || !Number.isSafeInteger(e.utc)
        || typeof e.kind !== 'string' || !e.kind || (i && e.kind === 'start')
        || (i < events.length - 1 && e.kind === 'stop')) throw Error('Invalid event ' + i);
    const client = e.data;
    if (client?.seq !== undefined && (client.seq !== clientSeq++ || client.kind !== e.kind
        || !Number.isSafeInteger(client.utc) || !Number.isFinite(client.ms) || client.ms < 0)) {
      throw Error('Invalid client event ' + i);
    }
    previous = e.ms;
  }
  return trial;
}

if (process.argv[1] && import.meta.url === pathToFileURL(process.argv[1]).href) {
  const trial = verify(readFileSync(process.argv[2], 'utf8'));
  let previous = 0;
  for (const e of trial.events) {
    if (process.argv.includes('--replay')) await wait(e.ms - previous);
    previous = e.ms;
    console.log(JSON.stringify({ participant: trial.participant, id: trial.id, ...e }));
  }
}
