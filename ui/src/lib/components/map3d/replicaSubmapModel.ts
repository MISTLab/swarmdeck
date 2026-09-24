import type { ReplicaStreamPage, StreamHeader, StreamPlacement, StreamSubmap } from '../replicas/replicaStreamProtocol.ts';
export interface ModelSlot extends StreamSubmap {
    Tcs: Float32Array;
}
export interface ModelChange {
    reset: boolean;
    added: number[];
    replaced: number[];
    removed: number[];
    moved: number[];
    movedPlacements: number[];
    removedPlacements: number[];
    header: StreamHeader;
}
export function matrix16(rows: number[][] | Float32Array): Float64Array {
    return Float64Array.from([...Array.from(rows instanceof Float32Array ? rows : rows.flat()).slice(0, 12), 0, 0, 0, 1]);
}
export function compose(a: ArrayLike<number>, b: ArrayLike<number>): Float64Array {
    return Float64Array.from({ length: 16 }, (_, i) => {
        const row = Math.floor(i / 4) * 4, col = i % 4;
        return a[row] * b[col] + a[row + 1] * b[col + 4] + a[row + 2] * b[col + 8] + a[row + 3] * b[col + 12];
    });
}
const equal = (a: ArrayLike<number>, b: ArrayLike<number>) => a.length === b.length && Array.from(a).every((n, i) => n === b[i]);
export class ReplicaSubmapModel {
    readonly placements = new Map<number, StreamPlacement>();
    readonly slots = new Map<number, ModelSlot>();
    private readonly placementSlots = new Map<number, Set<number>>();
    cursor: string | null = null;
    epoch: string | null = null;
    header: StreamHeader | null = null;
    apply(page: ReplicaStreamPage): ModelChange {
        // Validate against the prospective page state before changing any held object.
        const records = new Map(page.submaps.map(s => [s.slot, s]));
        const placements = new Set(page.placements.map(p => p.index));
        const removed = new Set(page.removed), removedPlacements = new Set(page.removed_placements);
        try {
            for (const s of page.submaps) {
                if (!page.transforms.has(s.slot))
                    throw new Error('I1: missing record transform');
                if (removedPlacements.has(s.placement) || (!placements.has(s.placement) && (page.reset || !this.placements.has(s.placement))))
                    throw new Error('I3: unknown placement');
            }
            for (const slot of page.transforms.keys()) {
                const held = this.slots.get(slot);
                if (!records.has(slot) && (page.reset || !held || removed.has(slot) || removedPlacements.has(held.placement)))
                    throw new Error('I2: unknown transform slot');
            }
        }
        catch (error) {
            this.cursor = null;
            throw error;
        }
        const change: ModelChange = { reset: page.reset, added: [], replaced: [], removed: [], moved: [], movedPlacements: [], removedPlacements: [], header: page.header };
        if (page.reset)
            this.clear();
        this.header = page.header;
        this.epoch = page.epoch;
        for (const p of page.placements) {
            const old = this.placements.get(p.index);
            if (!old || !equal(old.T_world_component.flat(), p.T_world_component.flat()))
                change.movedPlacements.push(p.index);
            this.placements.set(p.index, p);
        }
        for (const index of page.removed_placements) {
            if (this.placements.delete(index))
                change.removedPlacements.push(index);
            for (const slot of this.placementSlots.get(index) ?? []) {
                this.slots.delete(slot);
                change.removed.push(slot);
            }
            this.placementSlots.delete(index);
        }
        for (const slot of page.removed)
            if (this.removeSlot(slot))
                change.removed.push(slot);
        for (const s of page.submaps) {
            const old = this.slots.get(s.slot);
            if (!old)
                change.added.push(s.slot);
            else if (JSON.stringify({ ...old, Tcs: undefined }) !== JSON.stringify(s))
                change.replaced.push(s.slot);
            if (old && old.placement !== s.placement)
                this.placementSlots.get(old.placement)?.delete(s.slot);
            let members = this.placementSlots.get(s.placement);
            if (!members)
                this.placementSlots.set(s.placement, members = new Set());
            members.add(s.slot);
            this.slots.set(s.slot, { ...s, Tcs: old?.Tcs ?? new Float32Array(12) });
        }
        for (const [slot, Tcs] of page.transforms) {
            const held = this.slots.get(slot)!;
            if (!equal(held.Tcs, Tcs) || change.replaced.includes(slot))
                change.moved.push(slot);
            held.Tcs = Tcs;
        }
        this.cursor = page.cursor;
        return change;
    }
    removeSlot(slot: number): boolean {
        const held = this.slots.get(slot);
        if (!held)
            return false;
        this.placementSlots.get(held.placement)?.delete(slot);
        return this.slots.delete(slot);
    }
    clear() { this.slots.clear(); this.placements.clear(); this.placementSlots.clear(); this.cursor = null; this.header = null; }
    world(slot: number): Float64Array {
        const s = this.slots.get(slot)!;
        return compose(matrix16(this.placements.get(s.placement)!.T_world_component), matrix16(s.Tcs));
    }
}
