import { MAX_CHUNK_BYTES, parseXYZF32, parseXYZRGBAF32U8 } from '../replicas/replicaPreview.ts';
import type { StreamChunk } from '../replicas/replicaStreamProtocol.ts';
import { chunkKey } from './chunkSelection.ts';
export const CHUNK_TIMEOUT_MS = 15000;
export interface ChunkRequest {
    slot: number;
    ref: StreamChunk;
    center: [
        number,
        number,
        number
    ] | (() => [
        number,
        number,
        number
    ]);
    observedAtNs: number;
}
interface Pending {
    request: ChunkRequest;
    attempts: number;
    due: number;
    controller?: AbortController;
    done: boolean;
}
interface Options {
    fetch?: typeof fetch;
    onChunk: (request: ChunkRequest, points: Float32Array, rgba?: Uint8Array) => void;
    onWaiting?: (count: number) => void;
    onSuccess?: () => void;
}
export class ChunkFetcher {
    private entries = new Map<string, Pending>();
    private active = 0;
    private failed = new Set<Pending>();
    private timer: ReturnType<typeof setTimeout> | undefined;
    private focus: [
        number,
        number,
        number
    ] = [0, 0, 0];
    private queue: Pending[] = [];
    private dirty = true;
    private dequeues = 0;
    private stopped = false;
    private paused = false;
    private options: Options;
    constructor(options: Options) { this.options = options; }
    add(request: ChunkRequest) {
        const key = chunkKey(request.slot, request.ref.sha256);
        if (this.entries.has(key))
            return;
        this.entries.set(key, { request, attempts: 0, due: 0, done: false });
        this.dirty = true;
    }
    remove(key: string) { const p = this.entries.get(key); p?.controller?.abort(); if (p)
        this.failed.delete(p); this.entries.delete(key); this.dirty = true; }
    setFocus(focus: [
        number,
        number,
        number
    ]) {
        if (Math.hypot(...focus.map((n, i) => n - this.focus[i])) > 5) {
            this.focus = focus;
            this.dirty = true;
        }
    }
    recover() {
        for (const p of this.failed) {
            p.due = 0;
            p.attempts = 0;
        }
        this.failed.clear();
        this.pump();
    }
    pump() {
        if (this.stopped || this.paused)
            return;
        clearTimeout(this.timer);
        if (this.dirty || this.dequeues >= 64) {
            const distance = (p: Pending) => (typeof p.request.center === 'function' ? p.request.center() : p.request.center).reduce((sum, n, i) => sum + (n - this.focus[i]) ** 2, 0);
            this.queue = [...this.entries.values()].filter(p => !p.done && !p.controller).sort((a, b) => distance(a) - distance(b) || b.request.observedAtNs - a.request.observedAtNs);
            this.dirty = false;
            this.dequeues = 0;
        }
        const now = Date.now();
        while (this.active < 4) {
            const i = this.queue.findIndex(p => p.due <= now);
            if (i < 0)
                break;
            const p = this.queue.splice(i, 1)[0];
            this.dequeues++;
            void this.download(p);
        }
        this.options.onWaiting?.(this.failed.size);
        if (this.queue.length && this.active < 4)
            this.timer = setTimeout(() => this.pump(), Math.max(1, Math.min(...this.queue.map(p => p.due)) - Date.now()));
    }
    private async download(p: Pending) {
        const controller = new AbortController();
        p.controller = controller;
        this.active++;
        const timer = setTimeout(() => controller.abort(), CHUNK_TIMEOUT_MS);
        try {
            const response = await (this.options.fetch ?? fetch)(`/api/autonomy/chunks/${p.request.ref.sha256}`, { signal: controller.signal, cache: 'force-cache' });
            if (!response.ok)
                throw Error(`Chunk HTTP ${response.status}`);
            if (Number(response.headers.get('content-length') ?? 0) > MAX_CHUNK_BYTES)
                throw Error('Replica chunk exceeds the browser safety limit');
            const bytes = new Uint8Array(await response.arrayBuffer());
            if (bytes.length !== p.request.ref.size_bytes)
                throw Error('Invalid replica chunk size');
            const decoded = p.request.ref.encoding === 'application/vnd.swarmdeck.xyzrgba-f32-u8.v1' ? parseXYZRGBAF32U8(bytes) : { points: parseXYZF32(bytes), rgba: undefined };
            if (decoded.points.length / 3 !== p.request.ref.point_count || !decoded.points.every(Number.isFinite))
                throw Error('Invalid replica chunk points');
            if (this.entries.get(chunkKey(p.request.slot, p.request.ref.sha256)) !== p || controller.signal.aborted)
                return;
            p.done = true;
            this.entries.delete(chunkKey(p.request.slot, p.request.ref.sha256));
            this.failed.delete(p);
            this.options.onChunk(p.request, decoded.points, decoded.rgba);
            this.recover();
            this.options.onSuccess?.();
        }
        catch {
            p.due = Date.now() + [2000, 8000, 30000, 60000][Math.min(p.attempts++, 3)];
            if (this.entries.get(chunkKey(p.request.slot, p.request.ref.sha256)) === p) {
                this.failed.add(p);
                this.queue.push(p);
            }
        }
        finally {
            clearTimeout(timer);
            p.controller = undefined;
            this.active--;
            this.pump();
        }
    }
    pause() { this.paused = true; clearTimeout(this.timer); for (const p of this.entries.values())
        p.controller?.abort(); }
    resume() { this.paused = false; this.recover(); }
    stop() { this.stopped = true; clearTimeout(this.timer); for (const p of this.entries.values())
        p.controller?.abort(); this.entries.clear(); this.failed.clear(); this.queue = []; }
}
