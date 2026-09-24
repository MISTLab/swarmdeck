import {
  fetchLiveReplicaFrame,
  liveRegistrationChanged,
  type LiveReplicaFrame,
  type LiveReplicaSelection
} from './liveReplicaFrame.ts';
import { replicaSelectionKey, type ReplicaTacticalSelection } from './replicaTactical.ts';

/** How long one live telemetry request may take before it is abandoned. */
export const LIVE_REPLICA_TIMEOUT_MS = 1500;

export interface LiveReplicaPollHooks {
  /** A robot's registration in the live frame changed (`liveRegistrationChanged`). */
  onRegistrationChange(): void;
  /** Whether a response is still wanted: live mode on and a replica selected. */
  stillWanted(): boolean;
}

export interface LiveReplicaPollDeps {
  fetchFrame: (selection: ReplicaTacticalSelection, signal: AbortSignal) => Promise<LiveReplicaFrame | null>;
  clock: () => number;
  setTimeout: (run: () => void, ms: number) => unknown;
  clearTimeout: (handle: unknown) => void;
}

const browserDeps: LiveReplicaPollDeps = {
  fetchFrame: fetchLiveReplicaFrame,
  clock: () => performance.now(),
  setTimeout: (run, ms) => globalThis.setTimeout(run, ms),
  clearTimeout: (handle) => globalThis.clearTimeout(handle as ReturnType<typeof setTimeout>)
};

/**
 * The live frame that registers robots over a replica, apart from the Svelte
 * view.
 *
 * It holds the latest verified frame for the selected replica, polls for the
 * next one without overlapping requests, and drops everything when the
 * selection changes. A slow or failed poll keeps the last verified frame: the
 * maps draw each robot from its own robot_state and hide it when that goes
 * stale (`liveTelemetry.ts`), not when this frame is old. The frame is not
 * reactive: every poll carries new poses and ages, so the view is told only
 * when a registration changed (`liveRegistrationChanged`).
 */
export class LiveReplicaPoll {
  private live: LiveReplicaSelection | null = null;
  private key = '';
  /** Advanced by every reset; a response asked for before one is dropped. */
  private generation = 0;
  private pending: AbortController | null = null;
  private readonly hooks: LiveReplicaPollHooks;
  private readonly deps: LiveReplicaPollDeps;

  constructor(hooks: LiveReplicaPollHooks, deps: Partial<LiveReplicaPollDeps> = {}) {
    this.hooks = hooks;
    this.deps = { ...browserDeps, ...deps };
  }

  /** The latest verified frame and when its response arrived. */
  get current(): LiveReplicaSelection | null {
    return this.live;
  }

  /** Replace the frame; null forgets it. */
  set(next: LiveReplicaSelection | null) {
    const changed = liveRegistrationChanged(this.live, next);
    this.live = next;
    if (changed) this.hooks.onRegistrationChange();
  }

  /**
   * Follow the selection whose telemetry is wanted, '' for none. A different
   * selection abandons the request in flight and forgets the frame.
   */
  select(key: string) {
    if (key === this.key) return;
    this.key = key;
    this.reset();
  }

  /**
   * Forget the frame, as a robot map epoch reset must: abandon the request in
   * flight and drop any response asked for before now, which would otherwise
   * restore the registration the reset retired.
   */
  reset() {
    this.generation++;
    this.pending?.abort();
    this.pending = null;
    this.set(null);
  }

  /** Ask for the selection's next frame unless a request is in flight. */
  async refresh(selection: ReplicaTacticalSelection): Promise<void> {
    if (this.pending) return;
    const key = replicaSelectionKey(selection);
    const generation = this.generation;
    const controller = new AbortController();
    const timeout = this.deps.setTimeout(() => controller.abort(), LIVE_REPLICA_TIMEOUT_MS);
    this.pending = controller;
    try {
      const frame = await this.deps.fetchFrame(selection, controller.signal);
      if (generation !== this.generation || key !== this.key || !this.hooks.stillWanted()) return;
      if (frame) this.set({ frame, receivedAt: this.deps.clock() });
      // A 404/409, a failure or an abandoned request keeps the last verified
      // registration; each robot's own telemetry decides whether it is drawn.
    } catch {
      // Keep the last verified registration through a failure or an abort.
    } finally {
      this.deps.clearTimeout(timeout);
      if (this.pending === controller) this.pending = null;
    }
  }

  dispose() {
    this.pending?.abort();
  }
}
