import { parseReplicaStreamPage, type ReplicaStreamPage } from '../replicas/replicaStreamProtocol.ts';
import type { ReplicaTacticalSelection } from './replicaTactical.ts';
export const STREAM_POLL_MS = 2000;
export const STREAM_PAGE_TIMEOUT_MS = 15000;
interface Options {
    fetch?: typeof fetch;
    onPage: (page: ReplicaStreamPage) => void;
    onSuccess?: (recovered: boolean) => void;
    onError?: (message: string) => void;
}
/** Cursor is intentionally memory-only: resuming requires the held model. */
export class ReplicaStreamClient {
    cursor: string | null = null;
    private selection: ReplicaTacticalSelection | null = null;
    private timer: ReturnType<typeof setTimeout> | undefined;
    private controller: AbortController | undefined;
    private generation = 0;
    private failures = 0;
    private failedResponse = false;
    private options: Options;
    constructor(options: Options) { this.options = options; }
    start(selection: ReplicaTacticalSelection) { if (this.selection)
        return; this.selection = selection; void this.request(this.generation); }
    stop() { this.selection = null; this.generation++; clearTimeout(this.timer); this.controller?.abort(); this.controller = undefined; }
    private success() {
        const recovered = this.failedResponse;
        this.failedResponse = false;
        this.failures = 0;
        this.options.onSuccess?.(recovered);
    }
    private async request(generation: number) {
        const selection = this.selection;
        if (!selection || generation !== this.generation)
            return;
        const controller = new AbortController();
        this.controller = controller;
        const timeout = setTimeout(() => controller.abort(), STREAM_PAGE_TIMEOUT_MS);
        let delay = STREAM_POLL_MS;
        const query = new URLSearchParams({ component_id: selection.componentId });
        if (selection.scope !== 'fleet')
            query.set('robot_id', selection.robotId);
        if (this.cursor)
            query.set('cursor', this.cursor);
        try {
            const response = await (this.options.fetch ?? fetch)(`/api/autonomy/replicas/components/stream/${encodeURIComponent(selection.sessionId)}?${query}`, { signal: controller.signal, headers: this.cursor ? { 'If-None-Match': `"${this.cursor}"` } : {}, cache: 'no-cache' });
            if (generation !== this.generation)
                return;
            if (response.status === 304) {
                this.success();
                return;
            }
            if (!response.ok) {
                if (response.status === 400) this.cursor = null;
                if (response.status === 409) {
                    const body = await response.json();
                    delay = Number.isFinite(body.retry_ms) ? Math.max(1000, body.retry_ms) : 2000;
                    this.failedResponse = true;
                    this.options.onError?.(body.error ?? 'Replica component syncing');
                    return;
                }
                throw Error(`Replica stream HTTP ${response.status}`);
            }
            const body = await response.json();
            if (generation !== this.generation || controller.signal.aborted)
                return;
            try {
                const page = parseReplicaStreamPage(body);
                if (page.session_id !== selection.sessionId || page.component_id !== selection.componentId || page.robot_id !== (selection.scope === 'fleet' ? null : selection.robotId))
                    throw Error('Replica stream scope mismatch');
                this.options.onPage(page);
                this.cursor = page.cursor;
                delay = page.complete ? STREAM_POLL_MS : 0;
            }
            catch (error) {
                this.cursor = null;
                throw error;
            }
            this.success();
        }
        catch (error) {
            if (generation !== this.generation)
                return;
            this.failedResponse = true;
            delay = Math.min(15000, 1000 * 2 ** Math.min(this.failures++, 4));
            this.options.onError?.(error instanceof Error ? error.message : String(error));
        }
        finally {
            clearTimeout(timeout);
            if (generation === this.generation && this.selection) {
                this.controller = undefined;
                this.timer = setTimeout(() => void this.request(generation), delay);
            }
        }
    }
}
