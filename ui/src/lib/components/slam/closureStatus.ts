import type { ClosureRecord, RobotState } from '../../types/protocol';

/** Final GNC weights at or above this display as accepted; display only. */
export const CLOSURE_ACCEPTED_WEIGHT = 0.5;

export type ClosureLabel =
  | 'accepted'
  | 'rejected by GNC'
  | 'rejected by gate — not evaluated by GNC'
  | 'unavailable';

/**
 * How the Peer SLAM panel names one closure decision. A gate rejection never
 * reached the final GNC solve and must not read as a GNC verdict; adoption of
 * the solution is a separate fact and does not change the label.
 */
export function closureLabel(r: ClosureRecord | null | undefined): ClosureLabel {
  if (!r) return 'unavailable';
  if (r.status === 'rejected_gate' || r.gate_decision === 'refused') {
    // Only a consistent gate rejection names the gate; never a GNC verdict.
    return r.status === 'rejected_gate' && r.gate_decision === 'refused' && r.gnc_weight === null
      ? 'rejected by gate — not evaluated by GNC'
      : 'unavailable';
  }
  if (r.status === 'unknown' || typeof r.gnc_weight !== 'number' || !Number.isFinite(r.gnc_weight)) {
    return 'unavailable';
  }
  return r.gnc_weight >= CLOSURE_ACCEPTED_WEIGHT ? 'accepted' : 'rejected by GNC';
}

/** Newest first; null when the peer predates closure records (unavailable). */
export function latestClosures(
  status: RobotState['peer_slam'] | undefined,
  limit = 5
): ClosureRecord[] | null {
  if (!status || !Array.isArray(status.closures)) return null;
  return status.closures.slice(-limit).reverse();
}

export function closureEndpoints(r: ClosureRecord): string {
  return `R${r.from[0]}:${r.from[1]} ↔ R${r.to[0]}:${r.to[1]}`;
}
