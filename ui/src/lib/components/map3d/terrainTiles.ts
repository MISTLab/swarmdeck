import { QUALITY, type Quality } from './terrainData.ts';
import { compose } from './replicaSubmapModel.ts';
import { chunkKey, MAX_TACTICAL_CACHE_BYTES } from './chunkSelection.ts';
export type TerrainMessage = {
    op: 'reset' | 'quality';
    quality: Quality;
} | {
    op: 'addChunk';
    slot: number;
    sha256: string;
    owner: string;
    local: Float32Array;
    rgba?: Uint8Array;
} | {
    op: 'removeChunk';
    slot: number;
    sha256: string;
} | {
    op: 'slot';
    slot: number;
    placement: number;
    Tcs: Float64Array;
} | {
    op: 'placement';
    index: number;
    world: Float64Array;
} | {
    op: 'removeSlot';
    slot: number;
} | {
    op: 'flush';
};
interface Centroid {
    xyz: number[];
    rgb: number[];
    count: number;
}
interface Chunk {
    local: Float32Array;
    rgba?: Uint8Array;
    centroids: Centroid[];
    keys: string[];
    owner: string;
    heights: [
        string,
        number,
        number
    ][];
}
interface Slot {
    placement: number;
    Tcs: Float64Array;
    source: Float64Array;
    built: Float64Array | null;
    radius: number;
    chunks: Map<string, Chunk>;
}
export interface TerrainCell {
    x: number;
    y: number;
    z: number;
    count: number;
    rgb: number[];
    owner: string;
}
export interface TerrainTile {
    key: string;
    voxels: {
        centers: Float32Array;
        colors: Float32Array;
        owners: string[];
    };
    mesh: {
        positions: Float32Array;
        normals: Float32Array;
        colors: Float32Array;
        owners: string[];
    };
    ground: [
        string,
        number
    ][];
    heights: [
        number,
        number
    ][];
}
export interface TerrainUpdate {
    evictedChunks?: {slot: number; sha256: string}[];
    tiles: TerrainTile[];
    removedTiles: string[];
    voxelSize: number;
}
const identity = () => Float64Array.from([1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]);
export class TerrainTiles {
    readonly slots = new Map<number, Slot>();
    private placements = new Map<number, Float64Array>();
    private members = new Map<number, Set<number>>();
    private tiles = new Map<string, Map<string, TerrainCell>>();
    private dirty = new Set<string>();
    private heights = new Map<string, Map<number, number>>();
    voxelSize: number;
    private budget: number;
    private count = 0;
    retainedChunkBytes = 0;
    private maxChunkBytes: number;
    private rawOrder = new Map<string, {slot: number; sha256: string}>();
    private evictedChunks: {slot: number; sha256: string}[] = [];
    constructor(quality: Quality = 'balanced', budget = QUALITY[quality].voxels, maxChunkBytes = MAX_TACTICAL_CACHE_BYTES) {
        this.voxelSize = { low: 0.3, balanced: 0.2, high: 0.15 }[quality];
        this.budget = budget;
        this.maxChunkBytes = maxChunkBytes;
    }
    message(m: TerrainMessage): TerrainUpdate | undefined {
        if (m.op === 'flush')
            return this.flush();
        if (m.op === 'reset') {
            for (const k of this.tiles.keys())
                this.dirty.add(k);
            this.tiles.clear();
            this.heights.clear();
            this.slots.clear();
            this.rawOrder.clear();
            this.evictedChunks = [];
            this.retainedChunkBytes = 0;
            this.placements.clear();
            this.members.clear();
            this.count = 0;
            this.voxelSize = { low: 0.3, balanced: 0.2, high: 0.15 }[m.quality];
            this.budget = QUALITY[m.quality].voxels;
        }
        if (m.op === 'quality') {
            for (const key of this.tiles.keys()) this.dirty.add(key);
            this.tiles.clear();
            this.heights.clear();
            this.count = 0;
            this.voxelSize = { low: 0.3, balanced: 0.2, high: 0.15 }[m.quality];
            this.budget = QUALITY[m.quality].voxels;
            for (const slot of this.slots.values()) {
                slot.built = slot.source.slice();
                slot.radius = 0;
                for (const chunk of slot.chunks.values()) {
                    chunk.centroids = this.downsample(slot, chunk.local, chunk.rgba);
                    chunk.keys = [];
                    chunk.heights = [];
                    this.contribute(slot, chunk, 1);
                }
            }
        }
        if (m.op === 'placement') {
            this.placements.set(m.index, m.world);
            for (const id of this.members.get(m.index) ?? [])
                this.move(this.slots.get(id)!);
        }
        if (m.op === 'slot') {
            let s = this.slots.get(m.slot);
            if (!s) {
                s = { placement: m.placement, Tcs: m.Tcs, source: identity(), built: null, radius: 0, chunks: new Map() };
                this.slots.set(m.slot, s);
            }
            this.members.get(s.placement)?.delete(m.slot);
            s.placement = m.placement;
            s.Tcs = m.Tcs;
            let ids = this.members.get(m.placement);
            if (!ids)
                this.members.set(m.placement, ids = new Set());
            ids.add(m.slot);
            this.move(s);
        }
        if (m.op === 'addChunk') {
            const s = this.slots.get(m.slot);
            if (!s || s.chunks.has(m.sha256))
                return;
            const bytes = m.local.byteLength + (m.rgba?.byteLength ?? 0);
            if (!this.reserve(m.slot, m.sha256, bytes)) return;
            const c: Chunk = { owner: m.owner, local: m.local, rgba: m.rgba, keys: [], heights: [], centroids: this.downsample(s, m.local, m.rgba) };
            this.retainedChunkBytes += bytes;
            this.rawOrder.set(chunkKey(m.slot, m.sha256), {slot: m.slot, sha256: m.sha256});
            this.move(s);
            s.chunks.set(m.sha256, c);
            if (!s.built)
                s.built = s.source.slice();
            this.contribute(s, c, 1);
        }
        if (m.op === 'removeChunk') this.dropChunk(m.slot, m.sha256);
        if (m.op === 'removeSlot') {
            const s = this.slots.get(m.slot);
            if (s) {
                for (const sha256 of s.chunks.keys()) this.dropChunk(m.slot, sha256);
                this.slots.delete(m.slot);
                this.members.get(s.placement)?.delete(m.slot);
            }
        }
    }
    private downsample(slot: Slot, local: Float32Array, rgba?: Uint8Array): Centroid[] {
        const bins = new Map<string, {sum: number[]; rgb: number[]; count: number}>();
        const step = this.voxelSize / 2;
        for (let i = 0; i < local.length; i += 3) {
            const xyz = Array.from(local.subarray(i, i + 3));
            slot.radius = Math.max(slot.radius, Math.hypot(...xyz));
            const key = xyz.map(n => Math.floor(n / step)).join(',');
            let bin = bins.get(key);
            if (!bin) bins.set(key, bin = {sum: [0, 0, 0], rgb: [0, 0, 0], count: 0});
            bin.count++;
            for (let j = 0; j < 3; j++) {
                bin.sum[j] += xyz[j];
                bin.rgb[j] += rgba && rgba[i / 3 * 4 + 3] ? rgba[i / 3 * 4 + j] / 255 : 0.58;
            }
        }
        return [...bins.values()].map(b => ({xyz: b.sum.map(n => n / b.count), rgb: b.rgb.map(n => n / b.count), count: b.count}));
    }
    private dropChunk(slot: number, sha256: string) {
        const held = this.slots.get(slot), chunk = held?.chunks.get(sha256);
        if (!held || !chunk) return;
        this.contribute(held, chunk, -1);
        held.chunks.delete(sha256);
        this.rawOrder.delete(chunkKey(slot, sha256));
        this.retainedChunkBytes -= chunk.local.byteLength + (chunk.rgba?.byteLength ?? 0);
    }
    private reserve(slot: number, sha256: string, bytes: number): boolean {
        if (bytes > this.maxChunkBytes) {
            this.evictedChunks.push({slot, sha256});
            return false;
        }
        while (this.retainedChunkBytes + bytes > this.maxChunkBytes) {
            const oldest = this.rawOrder.values().next().value!;
            this.dropChunk(oldest.slot, oldest.sha256);
            this.evictedChunks.push(oldest);
        }
        return true;
    }
    private tileKey(x: number, y: number) { return `${Math.floor((x + 0.5) * this.voxelSize / 16)},${Math.floor((y + 0.5) * this.voxelSize / 16)}`; }
    private mark(x: number, y: number) { for (const dx of [-1, 0, 1])
        for (const dy of [-1, 0, 1])
            this.dirty.add(this.tileKey(x + dx, y + dy)); }
    private move(s: Slot) {
        s.source = compose(this.placements.get(s.placement) ?? identity(), s.Tcs);
        if (!s.built)
            return;
        const a = s.source, b = s.built;
        let rotation = 0;
        for (const i of [0, 1, 2, 4, 5, 6, 8, 9, 10])
            rotation += (a[i] - b[i]) ** 2;
        if (Math.hypot(a[3] - b[3], a[7] - b[7], a[11] - b[11]) + Math.sqrt(rotation) * s.radius < this.voxelSize / 2)
            return;
        for (const c of s.chunks.values())
            this.contribute(s, c, -1);
        s.built = s.source.slice();
        for (const c of s.chunks.values())
            this.contribute(s, c, 1);
    }
    private contribute(s: Slot, c: Chunk, sign: number) {
        if (sign < 0) {
            for (const [key, bin, count] of c.heights) {
                const h = this.heights.get(key)!;
                const next = h.get(bin)! - count;
                if (next)
                    h.set(bin, next);
                else
                    h.delete(bin);
                if (!h.size)
                    this.heights.delete(key);
            }
            c.heights = [];
        }
        if (sign < 0) {
            for (const key of c.keys) {
                const [x, y] = key.split(',').map(Number), tk = this.tileKey(x, y), tile = this.tiles.get(tk)!, v = tile.get(key)!;
                if (--v.count === 0) {
                    tile.delete(key);
                    this.count--;
                }
                if (!tile.size)
                    this.tiles.delete(tk);
                this.mark(x, y);
            }
            c.keys = [];
            return;
        }
        const T = s.built!;
        const seen = new Set<string>();
        for (const p of c.centroids) {
            const [a, b, d] = p.xyz;
            const [x, y, z] = [0, 4, 8].map(i => Math.floor((T[i] * a + T[i + 1] * b + T[i + 2] * d + T[i + 3]) / this.voxelSize));
            const key = `${x},${y},${z}`, tk = this.tileKey(x, y);
            const bin = Math.floor((T[8] * a + T[9] * b + T[10] * d + T[11]) / 0.05);
            let h = this.heights.get(tk);
            if (!h)
                this.heights.set(tk, h = new Map());
            h.set(bin, (h.get(bin) ?? 0) + p.count);
            c.heights.push([tk, bin, p.count]);
            if (seen.has(key))
                continue;
            seen.add(key);
            let tile = this.tiles.get(tk);
            if (!tile)
                this.tiles.set(tk, tile = new Map());
            const v = tile.get(key);
            if (v)
                v.count++;
            else {
                tile.set(key, { x, y, z, count: 1, rgb: p.rgb, owner: c.owner });
                this.count++;
            }
            c.keys.push(key);
            this.mark(x, y);
        }
    }
    resend() { for (const key of this.tiles.keys())
        this.dirty.add(key); }
    flush(): TerrainUpdate {
        if (this.count > this.budget) {
            for (const k of this.tiles.keys())
                this.dirty.add(k);
            this.tiles.clear();
            this.heights.clear();
            this.count = 0;
            this.voxelSize *= 1.5;
            for (const s of this.slots.values()) {
                s.built = s.source.slice();
                for (const c of s.chunks.values()) {
                    c.keys = [];
                    c.heights = [];
                    this.contribute(s, c, 1);
                }
            }
        }
        const tiles: TerrainTile[] = [], removedTiles: string[] = [];
        for (const key of this.dirty) {
            const cells = this.tiles.get(key);
            if (!cells) {
                removedTiles.push(key);
                continue;
            }
            const [tx, ty] = key.split(',').map(Number), halo: TerrainCell[] = [];
            for (let x = tx - 1; x <= tx + 1; x++)
                for (let y = ty - 1; y <= ty + 1; y++)
                    for (const c of this.tiles.get(`${x},${y}`)?.values() ?? []) {
                        const wx = (c.x + 0.5) * this.voxelSize, wy = (c.y + 0.5) * this.voxelSize;
                        if (wx >= tx * 16 - this.voxelSize && wx < (tx + 1) * 16 + this.voxelSize && wy >= ty * 16 - this.voxelSize && wy < (ty + 1) * 16 + this.voxelSize)
                            halo.push(c);
                    }
            tiles.push({ ...buildTile(key, [...cells.values()], halo, this.voxelSize), heights: [...(this.heights.get(key) ?? [])] });
        }
        this.dirty.clear();
        const evictedChunks = this.evictedChunks;
        this.evictedChunks = [];
        return { tiles, removedTiles, voxelSize: this.voxelSize, evictedChunks };
    }
}
export function buildTile(key: string, cells: TerrainCell[], halo: TerrainCell[], size: number): TerrainTile {
    const centers: number[] = [], colors: number[] = [], owners: string[] = [], ground = new Map<string, number>();
    for (const c of cells) {
        const [x, y, z] = [c.x, c.y, c.z].map(n => (n + 0.5) * size);
        centers.push(x, y, z);
        colors.push(...c.rgb);
        owners.push(c.owner);
        const k = `${Math.floor(x / 0.5)},${Math.floor(y / 0.5)}`;
        ground.set(k, Math.min(ground.get(k) ?? Infinity, z));
    }
    const positions: number[] = [], normals: number[] = [], meshColors: number[] = [], meshOwners: string[] = [];
    const triangle = (a: TerrainCell, b: TerrainCell, c: TerrainCell) => {
        const ax = b.x - a.x, ay = b.y - a.y, az = b.z - a.z, bx = c.x - a.x, by = c.y - a.y, bz = c.z - a.z;
        let nx = ay * bz - az * by, ny = az * bx - ax * bz, nz = ax * by - ay * bx;
        if (nz < 0) {
            triangle(a, c, b);
            return;
        }
        const length = Math.hypot(nx, ny, nz) || 1;
        nx /= length;
        ny /= length;
        nz /= length;
        for (const v of [a, b, c]) {
            positions.push((v.x + 0.5) * size, (v.y + 0.5) * size, (v.z + 0.5) * size);
            normals.push(nx, ny, nz);
            meshColors.push(...v.rgb);
            meshOwners.push(v.owner);
        }
    };
    for (const [u, v, depth] of [['x', 'y', 'z'], ['x', 'z', 'y'], ['y', 'z', 'x']] as const) {
        const columns = new Map<string, {
            low: TerrainCell;
            high: TerrainCell;
        }>();
        for (const c of halo) {
            const k = `${c[u]},${c[v]}`, column = columns.get(k);
            if (!column)
                columns.set(k, { low: c, high: c });
            else {
                if (c[depth] < column.low[depth])
                    column.low = c;
                if (c[depth] > column.high[depth])
                    column.high = c;
            }
        }
        const connected = (a: TerrainCell | undefined, b: TerrainCell | undefined, c: TerrainCell | undefined) => a && b && c && Math.max(a[depth], b[depth], c[depth]) - Math.min(a[depth], b[depth], c[depth]) <= 2;
        for (const side of ['low', 'high'] as const)
            for (const column of columns.values()) {
                const a = column[side];
                if (side === 'high' && column.low === column.high)
                    continue;
                if (`${Math.floor((a.x + 0.5) * size / 16)},${Math.floor((a.y + 0.5) * size / 16)}` !== key)
                    continue;
                const b = columns.get(`${a[u] + 1},${a[v]}`)?.[side], c = columns.get(`${a[u]},${a[v] + 1}`)?.[side], d = columns.get(`${a[u] + 1},${a[v] + 1}`)?.[side];
                if (connected(a, b, c))
                    triangle(a, b!, c!);
                if (connected(b, d, c))
                    triangle(b!, d!, c!);
            }
    }
    return { key, voxels: { centers: new Float32Array(centers), colors: new Float32Array(colors), owners }, mesh: { positions: new Float32Array(positions), normals: new Float32Array(normals), colors: new Float32Array(meshColors), owners: meshOwners }, ground: [...ground], heights: [] };
}
