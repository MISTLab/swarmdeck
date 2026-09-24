import type { ChunkRef } from '../replicas/replicaPreview.ts';

export type ReplicaSelectionScope = 'robot' | 'fleet';

export interface ReplicaTacticalSelection {
  robotId: string;
  sessionId: string;
  componentId: string;
  /** Legacy inspector selections default to one robot; the catalogue uses fleet. */
  scope?: ReplicaSelectionScope;
}

export interface ReplicaSubmap {
  submap_id: string;
  geometry_revision?: number;
  pose_revision?: unknown;
  T_component_submap: number[][];
  chunks: ChunkRef[];
}

export interface ReplicaComponent {
  component_id: string;
  frame_id: string;
  graph_revision?: { component_id?: string; epoch?: number; revision?: number } | null;
  geometry_revision?: unknown;
  submaps: ReplicaSubmap[];
}

export interface ReplicaView {
  robot_id: string;
  session_id: string;
  /** Aggregate fleet views have no authoritative per-robot revision. */
  revision: number | null;
  snapshot_id?: string;
  component_id: string | null;
  components: ReplicaComponent[];
  selected: ReplicaComponent | null;
  chunks: ChunkRef[];
  source_age_s: number | null;
  solution_order?: [number, number] | null;
  solution_order_known: boolean;
  scope?: ReplicaSelectionScope;
  sources?: ReplicaViewSource[];
  reconstruction?: { state?: string; artifact?: string } | null;
}

export interface ReplicaViewSource {
  robot_id: string;
  session_id: string;
  revision: number;
  snapshot_id: string;
}

export function replicaSelectionKey(selection: ReplicaTacticalSelection): string {
  return `${selection.scope ?? 'robot'}\u0000${selection.robotId}\u0000${selection.sessionId}\u0000${selection.componentId}`;
}

export function replicaSelectionScope(selection: ReplicaTacticalSelection): ReplicaSelectionScope {
  return selection.scope ?? 'robot';
}

export function acceptsReplicaResult(
  requestedSource: string,
  currentSelection: ReplicaTacticalSelection | null,
  requestGeneration: number,
  currentGeneration: number
): boolean {
  return requestGeneration === currentGeneration
    && currentSelection !== null
    && requestedSource === replicaSelectionKey(currentSelection);
}

