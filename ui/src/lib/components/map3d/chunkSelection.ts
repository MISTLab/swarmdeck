export const MAX_TACTICAL_CACHE_BYTES = 256 * 1024 * 1024;
export interface SelectedChunk { slot: number; sha256: string; size_bytes: number; point_count: number }
export const chunkKey = (slot: number, sha256: string) => `${slot}:${sha256}`;
/** Hash threshold only decreases, so growth cannot reshuffle held chunks. */
export class ChunkSelection {
  readonly selected = new Map<string, SelectedChunk>();
  private readonly bySlot = new Map<number, Set<string>>();
  threshold = 2 ** 32;
  stride = 1;
  bytes = 0;
  points = 0;
  private maxBytes: number;
  private maxPoints: number;
  constructor(maxBytes = MAX_TACTICAL_CACHE_BYTES, maxPoints = 1_200_000) { this.maxBytes = maxBytes; this.maxPoints = maxPoints; }
  get partial() { return this.threshold < 2 ** 32 || this.stride > 1; }
  update(chunks: SelectedChunk[], removedSlots: number[], removedChunks: string[] = []) {
    const added: SelectedChunk[] = [], removed: string[] = [];
    const drop = (key: string) => {
      const c = this.selected.get(key); if (!c) return;
      this.selected.delete(key); this.bySlot.get(c.slot)?.delete(key);
      this.bytes -= c.size_bytes; this.points -= c.point_count; removed.push(key);
    };
    for (const slot of removedSlots) { for (const key of this.bySlot.get(slot) ?? []) drop(key); this.bySlot.delete(slot); }
    removedChunks.forEach(drop);
    for (const c of chunks) {
      const key = chunkKey(c.slot, c.sha256);
      if (this.selected.has(key) || parseInt(c.sha256.slice(0,8),16) >= this.threshold) continue;
      this.selected.set(key, c); this.bytes += c.size_bytes; this.points += c.point_count;
      let keys = this.bySlot.get(c.slot); if (!keys) this.bySlot.set(c.slot, keys = new Set()); keys.add(key);
      added.push(c);
    }
    while (this.bytes > this.maxBytes) {
      this.threshold = Math.floor(this.threshold * 0.75);
      for (const [key, c] of this.selected) if (parseInt(c.sha256.slice(0,8),16) >= this.threshold) drop(key);
    }
    // ceil per chunk is needed: even a very short chunk contributes one point.
    while (this.points / this.stride > this.maxPoints) this.stride *= 2;
    return {added: added.filter(c => this.selected.has(chunkKey(c.slot,c.sha256))), removed};
  }
}
