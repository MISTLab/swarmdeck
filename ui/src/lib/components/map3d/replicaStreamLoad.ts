import * as THREE from 'three';
import { ReplicaSubmapModel, matrix16 } from './replicaSubmapModel.ts';
import { ReplicaStreamClient } from './replicaStreamClient.ts';
import { ChunkSelection, chunkKey, type SelectedChunk } from './chunkSelection.ts';
import { ChunkFetcher } from './chunkFetcher.ts';
import { QUALITY, type Quality } from './terrainData.ts';
import type { ReplicaStreamPage } from '../replicas/replicaStreamProtocol.ts';
import { replicaSelectionKey, type ReplicaTacticalSelection, type ReplicaView } from './replicaTactical.ts';
import type { VoxelTerrain } from './voxelTerrain.ts';
import type { TerrainMessage, TerrainUpdate } from './terrainTiles.ts';
export interface StreamCloud {
    view: ReplicaView;
    partial: boolean;
    frameKey: string;
}
interface WorkerPort {
    postMessage(message: TerrainMessage & {
        generation: number;
    }, transfer?: Transferable[]): void;
}
interface Options {
    terrain: VoxelTerrain;
    worker: WorkerPort;
    fetch?: typeof fetch;
    onUpdate: (cloud: StreamCloud, resetView: boolean) => void;
    requestRender: () => void;
    onError?: (error: string | null) => void;
    onProgress?: (known: number, downloaded: number, selected: number, waiting: number, loading: boolean) => void;
}
export class ReplicaStreamLoad {
    readonly model = new ReplicaSubmapModel();
    readonly client: ReplicaStreamClient;
    private chunks: ChunkFetcher;
    private selected = new ChunkSelection();
    private selection: ReplicaTacticalSelection | null = null;
    private quality: Quality = 'balanced';
    private timer: ReturnType<typeof setTimeout> | undefined;
    private options: Options;
    generation = 0;
    hasRgb = false;
    private downloaded = new Set<string>();
    private workerMissing = new Set<string>();
    private waiting = 0;
    private loading = true;
    private active = false;
    private pendingFlush = false;
    private pendingView = true;
    private pointVersion = 0;
    private qualityRevision = 0;
    private refillMissing = false;
    private flushes: {pointVersion: number; qualityRevision: number; refillMissing: boolean}[] = [];
    private frameRevision: string | null = null;
    constructor(options: Options) { this.options = options; this.chunks = this.fetcher(); this.client = new ReplicaStreamClient({ fetch: options.fetch, onPage: p => this.apply(p), onSuccess: recovered => { if (recovered) this.chunks.recover(); options.onError?.(null); }, onError: e => options.onError?.(e) }); }
    private fetcher() {
        return new ChunkFetcher({ fetch: this.options.fetch, onWaiting: n => { this.waiting = n; this.progress(); }, onChunk: (request, local, rgba) => {
                if (!this.model.slots.has(request.slot))
                    return;
                this.hasRgb ||= rgba !== undefined;
                this.pointVersion++;
                this.options.terrain.setProgressive(true);
                this.options.terrain.points.append(request.slot, request.ref.sha256, local, this.selected.stride, rgba);
                const key = chunkKey(request.slot, request.ref.sha256);
                this.downloaded.add(key);
                this.workerMissing.delete(key);
                this.send({ op: 'addChunk', slot: request.slot, sha256: request.ref.sha256, owner: this.model.slots.get(request.slot)!.owner, local, rgba }, [local.buffer as ArrayBuffer, ...(rgba ? [rgba.buffer as ArrayBuffer] : [])]);
                this.changed();
                this.progress();
            } });
    }
    private send(message: TerrainMessage, transfer?: Transferable[]) { this.options.worker.postMessage({ ...message, generation: this.generation }, transfer); }
    start(selection: ReplicaTacticalSelection) {
        if (!this.selection || replicaSelectionKey(selection) !== replicaSelectionKey(this.selection)) {
            this.client.stop();
            this.active = false;
            this.selection = selection;
            this.reset();
            this.pendingView = true;
            this.frameRevision = null;
        }
        if (this.active)
            return;
        this.active = true;
        this.chunks.resume();
        this.client.start(selection);
        if (this.pendingFlush)
            this.changed();
    }
    stop() { this.active = false; this.client.stop(); this.chunks.pause(); clearTimeout(this.timer); this.timer = undefined; }
    /** Forget a cleared display, unlike stop(), which retains it for resumption. */
    forget() {
        this.stop();
        this.selection = null;
        this.reset();
        this.frameRevision = null;
        this.pendingView = true;
        this.pendingFlush = false;
        this.loading = true;
        this.waiting = 0;
        this.progress();
    }
    private reset(clearModel = true) { this.generation++; this.flushes = []; this.refillMissing = false; this.workerMissing.clear(); this.pointVersion = 0; this.hasRgb = false; if (clearModel) {
        this.model.clear();
        this.client.cursor = null;
    } this.selected = new ChunkSelection(undefined, QUALITY[this.quality].points); this.chunks.stop(); this.chunks = this.fetcher(); this.downloaded.clear(); this.options.terrain.clear(); this.send({ op: 'reset', quality: this.quality }); }
    setQuality(quality: Quality) {
        if (quality === this.quality) return;
        const upgrading = QUALITY[quality].points > QUALITY[this.quality].points;
        this.quality = quality;
        this.qualityRevision++;
        this.refillMissing = upgrading;
        const oldStride = this.selected.stride;
        this.selected.setPointBudget(QUALITY[quality].points);
        if (this.selected.stride > oldStride) this.options.terrain.points.setStride(this.selected.stride);
        // Quality is an ordered worker edit, not a stream/geometry reset.
        this.send({op: 'quality', quality});
        if (upgrading) {
            this.queueChunks([...this.selected.selected.values()].filter(c => {
                const key = chunkKey(c.slot, c.sha256), range = this.options.terrain.points.ranges.get(key);
                return this.workerMissing.has(key) || (range !== undefined && range.stride > this.selected.stride);
            }));
            this.chunks.pump();
        } else {
            // A pending refinement is unnecessary once its held range meets the lower tier.
            for (const [key, range] of this.options.terrain.points.ranges)
                if (range.stride <= this.selected.stride) this.chunks.remove(key);
        }
        this.publish();
        this.progress();
        this.changed();
    }
    private place(index: number) {
        const world = matrix16(this.model.placements.get(index)!.T_world_component);
        this.options.terrain.points.setPlacement(index, world);
        this.send({op: 'placement', index, world});
    }
    private position(slot: number, includeOwnerColor: boolean) {
        const s = this.model.slots.get(slot)!;
        const Tcs = matrix16(s.Tcs);
        this.options.terrain.points.setSlot(slot, s.placement, Tcs, includeOwnerColor ? new THREE.Color(this.options.terrain.colorOf(s.owner)) : undefined);
        this.send({op: 'slot', slot, placement: s.placement, Tcs});
    }
    setFocus(focus: [
        number,
        number,
        number
    ]) { this.chunks.setFocus(focus); }
    apply(page: ReplicaStreamPage) {
        if (this.model.cursor === page.cursor)
            return;
        const frameChanged = this.frameRevision !== null && this.frameRevision !== page.header.frame_revision;
        if (frameChanged && !page.reset) {
            this.model.cursor = null;
            throw new Error('Replica frame change requires bootstrap');
        }
        const dropped: string[] = [];
        for (const s of page.submaps) {
            const next = new Set(s.chunks.map(c => c.sha256));
            for (const c of this.model.slots.get(s.slot)?.chunks ?? [])
                if (!next.has(c.sha256))
                    dropped.push(chunkKey(s.slot, c.sha256));
        }
        const change = this.model.apply(frameChanged ? { ...page, reset: true } : page), terrain = this.options.terrain;
        if (page.reset || frameChanged) {
            this.reset(false);
            if (frameChanged)
                this.pendingView = true;
        }
        this.frameRevision = page.header.frame_revision;
        this.loading = !page.complete;
        for (const index of change.movedPlacements) this.place(index);
        for (const slot of new Set([...change.added, ...change.replaced, ...change.moved])) {
            const s = this.model.slots.get(slot)!;
            this.position(slot, change.added.includes(slot));
            const T = this.model.world(slot);
            for (const corner of s.bounds) {
                const [x, y, z] = [0, 4, 8].map(i => T[i] * corner[0] + T[i + 1] * corner[1] + T[i + 2] * corner[2] + T[i + 3]);
                const b = terrain.bounds;
                b.minX = Math.min(b.minX, x);
                b.maxX = Math.max(b.maxX, x);
                b.minY = Math.min(b.minY, y);
                b.maxY = Math.max(b.maxY, y);
                b.minZ = Math.min(b.minZ, z);
                b.maxZ = Math.max(b.maxZ, z);
            }
        }
        for (const slot of change.removed)
            this.send({ op: 'removeSlot', slot });
        const oldStride = this.selected.stride;
        const delta = this.selected.update(page.submaps.flatMap(s => s.chunks.map(c => ({ ...c, slot: s.slot }))), change.removed, dropped);
        for (const key of delta.removed) {
            const [slot, sha] = key.split(':');
            this.chunks.remove(key);
            this.downloaded.delete(key);
            this.workerMissing.delete(key);
            terrain.points.remove(Number(slot), sha);
            this.send({ op: 'removeChunk', slot: Number(slot), sha256: sha });
        }
        if (this.selected.stride !== oldStride)
            terrain.points.setStride(this.selected.stride);
        this.queueChunks(delta.added);
        this.chunks.pump();
        this.publish();
        this.progress();
        if (change.reset || change.added.length || change.replaced.length || change.removed.length || change.moved.length || change.movedPlacements.length)
            this.changed();
    }
    private queueChunks(chunks: SelectedChunk[]) {
        for (const c of chunks) {
            const s = this.model.slots.get(c.slot)!, ref = s.chunks.find(r => r.sha256 === c.sha256)!;
            const local = ref.bounds[0].map((n, i) => (n + ref.bounds[1][i]) / 2);
            const center = () => { const T = this.model.world(c.slot); return [0, 4, 8].map(i => T[i] * local[0] + T[i + 1] * local[1] + T[i + 2] * local[2] + T[i + 3]) as [
                number,
                number,
                number
            ]; };
            this.chunks.add({ slot: c.slot, ref, center, observedAtNs: s.observed_at_ns });
        }
    }
    private publish() {
        const s = this.selection, h = this.model.header;
        if (!s || !h)
            return;
        const selected = { component_id: s.componentId, frame_id: h.frame_id, submaps: [] };
        this.options.onUpdate({ partial: this.selected.partial, frameKey: JSON.stringify([replicaSelectionKey(s), h.frame_id, h.frame_revision]), view: { component_id: s.componentId, session_id: s.sessionId, scope: s.scope ?? 'robot', robot_id: s.robotId, revision: null, snapshot_id: h.snapshot_id, sources: h.sources, solution_order: h.solution_order, solution_order_known: h.solution_order_known, selected, components: [], chunks: [], source_age_s: null } }, this.pendingView);
        this.pendingView = false;
    }
    private progress() { this.options.onProgress?.(this.model.slots.size, this.downloaded.size, this.selected.selected.size, this.waiting, this.loading); }
    private changed() { this.pendingFlush = true; if (this.timer !== undefined || !this.active)
        return; this.timer = setTimeout(() => { this.timer = undefined; this.pendingFlush = false; this.flushes.push({pointVersion: this.pointVersion, qualityRevision: this.qualityRevision, refillMissing: this.refillMissing}); this.refillMissing = false; this.send({ op: 'flush' }); this.options.requestRender(); this.publish(); }, 250); }
    receive(update: TerrainUpdate & {
        generation: number;
    }) {
        if (update.generation !== this.generation) return;
        for (const c of update.evictedChunks ?? []) {
            const key = chunkKey(c.slot, c.sha256);
            if (this.selected.selected.has(key)) this.workerMissing.add(key);
        }
        this.options.terrain.apply(update);
        const flush = this.flushes.shift();
        this.options.terrain.setProgressive(flush !== undefined && flush.pointVersion < this.pointVersion);
        // An eviction notification can still be in flight when an upgrade starts.
        if (flush?.refillMissing && flush.qualityRevision === this.qualityRevision) {
            this.queueChunks([...this.selected.selected.values()].filter(c => this.workerMissing.has(chunkKey(c.slot, c.sha256))));
            this.chunks.pump();
        }
        this.options.requestRender();
    }
    removeOwner(owner: string) {
        const slots = [...this.model.slots.values()].filter(s => s.owner === owner).map(s => s.slot);
        if (!slots.length)
            return;
        // Slot retirement stays in the current worker sequence, including queued tombstones.
        const delta = this.selected.update([], slots);
        for (const key of delta.removed) {
            const [slot, sha] = key.split(':');
            this.chunks.remove(key);
            this.downloaded.delete(key);
            this.workerMissing.delete(key);
            this.options.terrain.points.remove(Number(slot), sha);
        }
        for (const slot of slots) {
            this.model.removeSlot(slot);
            this.send({ op: 'removeSlot', slot });
        }
        this.changed();
        this.progress();
    }
    dispose() { this.stop(); this.chunks.stop(); }
}
