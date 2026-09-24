/** One automatic opening per drawing frame; an operator cut always wins. */
export class CeilingCut {
    private pending = true;
    private manual = false;
    reset() { this.pending = true; this.manual = false; }
    setManual() { this.manual = true; this.pending = false; }
    automatic(floor: number | null, maxZ: number): number | null {
        if (!this.pending || this.manual || floor === null)
            return null;
        this.pending = false;
        return maxZ - floor > 4 ? maxZ + 0.2 : Math.min(maxZ + 0.2, floor + 2.3);
    }
}
export function heightPercentile(histogram: Map<number, number>, fraction = 0.1): number | null {
    let total = 0;
    for (const count of histogram.values())
        total += count;
    if (!total)
        return null;
    const target = Math.floor(total * fraction);
    let seen = 0;
    for (const [bin, count] of [...histogram].sort((a, b) => a[0] - b[0])) {
        seen += count;
        if (seen > target)
            return bin * 0.05;
    }
    return null;
}
