// Read-only, one JSON report per poll. Use the dashboard's catalogue contract.
import { pathToFileURL } from 'node:url';
import { setTimeout as sleep } from 'node:timers/promises';
import { parseReplicaCatalogue, isDeploymentComposite } from '../ui/src/lib/components/replicas/replicaCatalogue.ts';
import { peerMergeComponent } from '../ui/src/lib/components/slam/peerStatus.ts';
import { REPLICA_CATALOGUE_POLL_MS } from '../ui/src/lib/components/replicas/replicaCataloguePoll.ts';

export function mapAudit(raw, expected) {
  const catalogue = parseReplicaCatalogue(raw);
  const session = catalogue.active_session_id;
  if (!session) throw Error('No active mission');
  const components = catalogue.components.filter(c => c.session_id === session);
  const candidates = components.filter(c => !c.composite && !isDeploymentComposite(c.component_id));
  const ready = candidates.filter(c => c.status === 'ready' && c.available);
  const maps = ready.filter(c => c.submap_count > 0 && c.point_count > 0);
  const members = new Set(maps.flatMap(c => c.robot_ids));
  const distinct = maps.filter(c => new Set(c.robot_ids).size === c.robot_ids.length);
  const merge = peerMergeComponent({
    catalogue: {...catalogue, components: distinct}, refreshFailed: false
  });
  return {
    session,
    missingMaps: expected.filter(id => !members.has(id)),
    largestMergedGroup: merge?.robot_ids ?? [],
    fleetTogether: distinct.some(c => c.robot_ids.length >= 2 &&
      expected.every(id => c.robot_ids.includes(id))),
    excludedComposites: components.length - candidates.length,
    components: candidates.map(c => ({
      id: c.component_id, robots: c.robot_ids, status: c.status, available: c.available,
      points: c.point_count, submaps: c.submap_count, detail: c.detail,
      revisions: c.sources.map(s => [s.robot_id, s.revision])
    }))
  };
}

export async function sample(base, expected) {
  const response = await fetch(new URL('/api/autonomy/replicas/components', base),
    { signal: AbortSignal.timeout(REPLICA_CATALOGUE_POLL_MS), redirect: 'error', cache: 'no-store' });
  if (!response.ok) throw Error('Catalogue HTTP ' + response.status);
  return mapAudit(await response.json(), expected);
}

if (process.argv[1] && import.meta.url === pathToFileURL(process.argv[1]).href) {
  const [, , base, count, ...ids] = process.argv;
  if (!Number.isSafeInteger(+count) || +count < 1 || ids.length < 2 || new Set(ids).size !== ids.length)
    throw Error('Usage: node scripts/ideas-map-audit.mjs BASE_URL POLLS ROBOT_ID ROBOT_ID ...');
  let session, last;
  for (let i = 0; i < +count; i++) {
    if (i) await sleep(REPLICA_CATALOGUE_POLL_MS);
    try {
      last = await sample(base, ids);
      session ??= last.session;
      if (last.session !== session) throw Error('Mission changed during audit');
      console.log(JSON.stringify({utc: Date.now(), ...last}));
    } catch (error) {
      console.log(JSON.stringify({utc: Date.now(), error: error.message}));
      process.exitCode = 1;
      last = undefined;
    }
  }
  if (!last?.fleetTogether) process.exitCode = 1;
}
