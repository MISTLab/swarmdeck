import { untrack } from 'svelte';
import { fleet } from './fleet.svelte';
import { mapStore } from './mapstore.svelte';
import { replicaCatalogue } from './replicaCatalogue.svelte';
import { replicaTactical } from './replicaTactical.svelte';
import { LiveReplicaPoll } from '$lib/components/map3d/liveReplicaPoll';
import { liveTelemetryDeadline, type LiveTelemetrySample } from '$lib/components/map3d/liveTelemetry';
import { DeadlineWakeup } from '$lib/components/map3d/renderScheduler';
import { replicaSelectionKey } from '$lib/components/map3d/replicaTactical';
import { localRobotOf, qualifiedMapRobotIds, type MapReplicaRegistration } from '$lib/components/map/mapMembership';

let revision = $state(0);
let freshnessRevision = $state(0);
let cloudRequired = $state(false);
let cloud = $state<{ key: string; registration: MapReplicaRegistration | null } | null>(null);
const changed = () => { revision = untrack(() => revision) + 1; };
const poll = new LiveReplicaPoll({
  onRegistrationChange: changed,
  stillWanted: () => replicaTactical.preference === 'auto' && Boolean(replicaTactical.selection)
});
const telemetry = (robotId: string): LiveTelemetrySample => ({
  state: fleet.get(robotId),
  seenAt: fleet.liveMappingSeenAt(robotId)
});
// Wakes the maps when a drawn robot's own telemetry goes stale, since nothing
// else changes then: its robot_state simply stops arriving.
const expiry = new DeadlineWakeup(
  (now) => liveTelemetryDeadline(poll.current?.frame ?? null, telemetry, now),
  () => {
    freshnessRevision = untrack(() => freshnessRevision) + 1;
    changed();
  }
);
let previousIds: string[] = [];

const ids = $derived.by(() => {
  void revision;
  // Every robot_state, including a keep-alive with a new authority reading,
  // can make a robot current or stale.
  void fleet.revision;
  const selection = replicaTactical.selection;
  const entry = replicaCatalogue.catalogue?.components.find((entry) =>
    entry.session_id === selection?.sessionId && entry.component_id === selection?.componentId);
  // When 3D is visible, its actually committed geometry is the registration
  // authority for BOTH views. A 2D-only session uses the verified catalogue.
  const registration = cloudRequired
    ? (selection && cloud?.key === replicaSelectionKey(selection) ? cloud.registration : null)
    : entry ? { frameId: entry.frame_id, solutionOrder: entry.solution_order } : null;
  const next = qualifiedMapRobotIds(fleet.robotIds.map((robot_id) => ({ robot_id })), {
    localRobot: localRobotOf(mapStore.viewMode, mapStore.viewRobot),
    members: mapStore.globalMapMembers,
    isEnabled: (id) => fleet.isEnabled(id),
    selection,
    readOnly: replicaTactical.preference === 'component',
    live: poll.current,
    registration,
    telemetry,
    now: performance.now()
  });
  // Arming a timer writes no state; the deadline moves with every reading.
  untrack(() => expiry.arm());
  // The same list keeps its reference, so telemetry that changes nobody's
  // membership does not redraw either map.
  if (next.length === previousIds.length && next.every((id, i) => id === previousIds[i])) return previousIds;
  return (previousIds = next);
});

/** MapView owns this poll's lifecycle; dimension switches never stop telemetry. */
export const mapRobots = {
  get ids() { return ids; },
  get revision() { return revision; },
  get freshnessRevision() { return freshnessRevision; },
  get live() { return poll.current; },
  telemetry,
  select() {
    const selection = replicaTactical.selection;
    poll.select(replicaTactical.preference === 'auto' && selection ? replicaSelectionKey(selection) : '');
  },
  refresh() {
    const selection = replicaTactical.selection;
    if (replicaTactical.preference === 'auto' && selection) void poll.refresh(selection);
  },
  setCloud(required: boolean, key: string, registration: MapReplicaRegistration | null) {
    cloudRequired = required;
    cloud = { key, registration };
  },
  /** A robot map epoch reset: forget the registration and any request for it. */
  clear() { poll.reset(); },
  dispose() { poll.select(''); poll.dispose(); expiry.cancel(); }
};
