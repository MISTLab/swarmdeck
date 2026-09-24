import { MAX_CHUNK_BYTES } from './replicaPreview.ts';
import type { ReplicaViewSource } from '../map3d/replicaTactical.ts';
export type Bounds = [
    [
        number,
        number,
        number
    ],
    [
        number,
        number,
        number
    ]
];
export type Matrix = number[][];
export interface StreamChunk {
    sha256: string;
    encoding: string;
    size_bytes: number;
    point_count: number;
    bounds: Bounds;
}
export interface StreamPlacement {
    index: number;
    robot_id: string | null;
    run_id: string | null;
    component_id: string;
    solution_order: [
        number,
        number
    ] | null;
    T_world_component: Matrix;
    T_world_navigation: Matrix;
}
export interface StreamSubmap {
    slot: number;
    submap_id: string;
    owner: string;
    placement: number;
    geometry_revision: number;
    observed_at_ns: number;
    resolution_m: number;
    bounds: Bounds;
    chunks: StreamChunk[];
}
export interface StreamHeader {
    frame_id: string;
    frame_revision: string;
    composite: boolean;
    solution_order: [
        number,
        number
    ] | null;
    solution_order_known: boolean;
    solution_orders?: Record<string, [
        number,
        number
    ] | null>;
    snapshot_id: string;
    sources: ReplicaViewSource[];
}
export interface ReplicaStreamPage {
    version: 1;
    kind: 'replica_stream_page';
    session_id: string;
    component_id: string;
    robot_id: string | null;
    epoch: string;
    reset: boolean;
    cursor: string;
    head: number;
    complete: boolean;
    header: StreamHeader;
    placements: StreamPlacement[];
    removed_placements: number[];
    removed: number[];
    submaps: StreamSubmap[];
    transforms: Map<number, Float32Array>;
}
function requireValue(ok: unknown, field: string): asserts ok {
    if (!ok)
        throw new Error(`Invalid replica stream: ${field}`);
}
const integer = (v: unknown) => Number.isSafeInteger(v) && (v as number) >= 0;
const index = (v: unknown) => integer(v) && (v as number) < 2 ** 24 - 1;
const text = (v: unknown) => typeof v === 'string' && v.length > 0;
const digest = (v: unknown) => typeof v === 'string' && /^[a-f0-9]{64}$/.test(v);
const order = (v: any) => v === null || (Array.isArray(v) && v.length === 2 && integer(v[0]) &&
    Number.isSafeInteger(v[1]) && v[1] >= -1 && (v[1] !== -1 || v[0] === 0));
function bounds(v: any): boolean {
    return Array.isArray(v) && v.length === 2 && v.every(r => Array.isArray(r) && r.length === 3 && r.every(Number.isFinite)) &&
        v[0].every((n: number, i: number) => n <= v[1][i]);
}
function matrix(v: any): boolean {
    return Array.isArray(v) && v.length === 4 && v.every(r => Array.isArray(r) && r.length === 4 && r.every(Number.isFinite)) &&
        v[3].every((n: number, i: number) => Math.abs(n - (i === 3 ? 1 : 0)) < 1e-6);
}
function unique(values: number[], field: string) {
    requireValue(values.every(index) && new Set(values).size === values.length, field);
}
export function decodeTransforms(value: string): Map<number, Float32Array> {
    requireValue(typeof value === 'string' && /^(?:[A-Za-z0-9+/]{4})*(?:[A-Za-z0-9+/]{2}==|[A-Za-z0-9+/]{3}=)?$/.test(value), 'base64');
    const bytes = Uint8Array.from(atob(value), c => c.charCodeAt(0));
    requireValue(bytes.length % 52 === 0, 'transform length');
    const view = new DataView(bytes.buffer), result = new Map<number, Float32Array>();
    let previous = -1;
    for (let i = 0; i < bytes.length; i += 52) {
        const slot = view.getUint32(i, true);
        requireValue(index(slot) && slot > previous, 'transform slot order');
        previous = slot;
        const T = Float32Array.from({ length: 12 }, (_, j) => view.getFloat32(i + 4 + j * 4, true));
        requireValue(T.every(Number.isFinite), 'transform values');
        result.set(slot, T);
    }
    return result;
}
export function parseReplicaStreamPage(value: unknown): ReplicaStreamPage {
    const p = value as any;
    requireValue(p && p.version === 1 && p.kind === 'replica_stream_page', 'envelope');
    requireValue(text(p.session_id) && text(p.component_id) && (p.robot_id === null || text(p.robot_id)), 'scope');
    requireValue(text(p.epoch) && text(p.cursor) && p.cursor.length <= 128 && integer(p.head), 'cursor');
    requireValue(typeof p.reset === 'boolean' && typeof p.complete === 'boolean', 'flags');
    const h = p.header;
    requireValue(h && text(h.frame_id) && text(h.frame_revision) && typeof h.composite === 'boolean' &&
        typeof h.solution_order_known === 'boolean' && order(h.solution_order) && digest(h.snapshot_id), 'header');
    requireValue(Array.isArray(h.sources) && h.sources.every((s: any) => s && text(s.robot_id) && text(s.session_id) && integer(s.revision) && digest(s.snapshot_id)), 'sources');
    if (h.solution_orders !== undefined)
        requireValue(h.solution_orders && !Array.isArray(h.solution_orders) && typeof h.solution_orders === 'object' && Object.values(h.solution_orders).every(order), 'solution_orders');
    for (const field of ['placements', 'removed_placements', 'removed', 'submaps'])
        requireValue(Array.isArray(p[field]), field);
    unique(p.removed, 'removed');
    unique(p.removed_placements, 'removed placements');
    for (const v of p.placements)
        requireValue(v && index(v.index) && (v.robot_id === null || text(v.robot_id)) && (v.run_id === null || text(v.run_id)) && text(v.component_id) && order(v.solution_order) && matrix(v.T_world_component) && matrix(v.T_world_navigation), 'placement');
    unique(p.placements.map((v: any) => v.index), 'placement indices');
    for (const s of p.submaps) {
        requireValue(s && index(s.slot) && index(s.placement) && text(s.submap_id) && text(s.owner) && integer(s.geometry_revision) && Number.isInteger(s.observed_at_ns) && s.observed_at_ns >= 0 && Number.isFinite(s.resolution_m) && s.resolution_m > 0 && bounds(s.bounds) && Array.isArray(s.chunks), 'submap');
        for (const c of s.chunks)
            requireValue(c && digest(c.sha256) && ['application/vnd.swarmdeck.xyz-f32.v1', 'application/vnd.swarmdeck.xyzrgba-f32-u8.v1'].includes(c.encoding) && integer(c.point_count) && integer(c.size_bytes) && c.size_bytes >= 16 && c.size_bytes <= MAX_CHUNK_BYTES && bounds(c.bounds), 'chunk');
        requireValue(new Set(s.chunks.map((c: StreamChunk) => c.sha256)).size === s.chunks.length, 'duplicate chunk');
    }
    unique(p.submaps.map((s: any) => s.slot), 'submap slots');
    return { ...p, transforms: decodeTransforms(p.transforms) };
}
