export const MAX_TACTICAL_CACHE_BYTES = 256 * 1024 * 1024;
export interface SelectedChunk {
    slot: number;
    sha256: string;
    size_bytes: number;
    point_count: number;
}
export const chunkKey = (slot: number, sha256: string) => `${slot}:${sha256}`;
/** Hash threshold only decreases, so growth cannot reshuffle held chunks. */
export class ChunkSelection {
    readonly selected = new Map<string, SelectedChunk>();
    private readonly bySlot = new Map<number, Set<string>>();
    threshold = 2 ** 32;
    stride = 1;
    bytes = 0;
    points = 0;
    drawnPoints = 0;
    private nonempty = 0;
    private maxBytes: number;
    private maxPoints: number;
    constructor(maxBytes = MAX_TACTICAL_CACHE_BYTES, maxPoints = 1200000) { this.maxBytes = maxBytes; this.maxPoints = maxPoints; }
    get partial() { return this.threshold < 2 ** 32 || this.stride > 1 || this.drawnPoints > this.maxPoints; }
    setPointBudget(maxPoints: number) {
        // Only an upgrade may request points already discarded by the old stride.
        if (maxPoints > this.maxPoints) this.stride = 1;
        this.maxPoints = maxPoints;
        this.drawnPoints = 0;
        for (const c of this.selected.values()) this.drawnPoints += Math.ceil(c.point_count / this.stride);
        this.fitStride();
    }
    update(chunks: SelectedChunk[], removedSlots: number[], removedChunks: string[] = []) {
        const added: SelectedChunk[] = [], removed: string[] = [];
        const drop = (key: string) => {
            const c = this.selected.get(key);
            if (!c)
                return;
            this.selected.delete(key);
            this.bySlot.get(c.slot)?.delete(key);
            this.bytes -= c.size_bytes;
            this.points -= c.point_count;
            this.drawnPoints -= Math.ceil(c.point_count / this.stride);
            if (c.point_count)
                this.nonempty--;
            removed.push(key);
        };
        for (const slot of removedSlots) {
            for (const key of this.bySlot.get(slot) ?? [])
                drop(key);
            this.bySlot.delete(slot);
        }
        removedChunks.forEach(drop);
        for (const c of chunks) {
            const key = chunkKey(c.slot, c.sha256);
            if (this.selected.has(key) || parseInt(c.sha256.slice(0, 8), 16) >= this.threshold)
                continue;
            this.selected.set(key, c);
            this.bytes += c.size_bytes;
            this.points += c.point_count;
            this.drawnPoints += Math.ceil(c.point_count / this.stride);
            if (c.point_count)
                this.nonempty++;
            let keys = this.bySlot.get(c.slot);
            if (!keys)
                this.bySlot.set(c.slot, keys = new Set());
            keys.add(key);
            added.push(c);
        }
        while (this.bytes > this.maxBytes) {
            this.threshold = Math.floor(this.threshold * 0.75);
            for (const [key, c] of this.selected)
                if (parseInt(c.sha256.slice(0, 8), 16) >= this.threshold)
                    drop(key);
        }
        this.fitStride();
        return { added: added.filter(c => this.selected.has(chunkKey(c.slot, c.sha256))), removed };
    }
    private fitStride() {
        // Recount only at a stride change, when the point layer also compacts.
        // Index zero survives every stride, so one point per nonempty chunk is the floor.
        while (this.drawnPoints > this.maxPoints && this.drawnPoints > this.nonempty) {
            this.stride *= 2;
            this.drawnPoints = 0;
            for (const c of this.selected.values())
                this.drawnPoints += Math.ceil(c.point_count / this.stride);
        }
    }
}
