import { createHash } from 'node:crypto';
import { readFileSync, writeFileSync } from 'node:fs';
import { basename, join, resolve } from 'node:path';
import { pathToFileURL } from 'node:url';
import { setTimeout as wait } from 'node:timers/promises';

export function verify(raw, { allowSnapshot = false } = {}) {
  const { body, sha256 } = JSON.parse(raw);
  if (createHash('sha256').update(body).digest('hex') !== sha256) throw Error('Checksum mismatch');
  const trial = JSON.parse(body);
  const { participant, id, events } = trial;
  if (typeof participant !== 'string' || !/^[A-Za-z0-9_-]{1,48}$/.test(participant)
      || typeof id !== 'string' || !id || !Array.isArray(events)
      || events[0]?.kind !== 'start') throw Error('Incomplete session');
  if (trial.snapshot === true ? !allowSnapshot : events.at(-1)?.kind !== 'stop') {
    throw Error('Incomplete session');
  }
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

// Read a stopped trial directory or a copy. Never synthesize a stop, score, or timestamp.
export function recover(directory) {
  const read = name => readFileSync(join(directory, name));
  const meta = JSON.parse(read('metadata.json').toString('utf8'));
  if (meta.id !== basename(resolve(directory)) ||
      meta.config_sha256 !== createHash('sha256').update(read('session.yaml')).digest('hex')) {
    throw Error('Session or configuration mismatch');
  }
  const journal = read('events.jsonl');
  const end = journal.lastIndexOf(10) + 1;
  if (!end) throw Error('No complete events');
  const records = new TextDecoder('utf-8', { fatal: true }).decode(journal.subarray(0, end - 1));
  const events = records.split('\n').map(line => JSON.parse(line));
  const body = JSON.stringify({ ...meta, events, snapshot: true, discardedBytes: journal.length - end });
  const raw = JSON.stringify({ body, sha256: createHash('sha256').update(body).digest('hex') });
  verify(raw, { allowSnapshot: true });
  return raw;
}

if (process.argv[1] && import.meta.url === pathToFileURL(process.argv[1]).href) {
  const recovering = process.argv[2] === '--recover';
  const raw = recovering ? recover(process.argv[3]) : readFileSync(process.argv[2], 'utf8');
  const trial = verify(raw, { allowSnapshot: recovering });
  if (recovering) {
    const output = process.argv[4];
    if (!output?.endsWith('.snapshot.json')) throw Error('Choose a new .snapshot.json file');
    writeFileSync(output, raw, { flag: 'wx', mode: 0o600 });
    console.error('Journal snapshot only. Discarded trailing bytes:', trial.discardedBytes);
  } else {
    let previous = 0;
    for (const e of trial.events) {
      if (process.argv.includes('--replay')) await wait(e.ms - previous);
      previous = e.ms;
      console.log(JSON.stringify({ participant: trial.participant, id: trial.id, ...e }));
    }
  }
}
