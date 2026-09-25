import * as THREE from 'three';
import { chunkKey } from './chunkSelection.ts';
interface Range {
    start: number;
    count: number;
    stride: number;
    slot: number;
}
export class ReplicaPointLayer {
    geometry = new THREE.BufferGeometry();
    readonly material = new THREE.PointsMaterial({ size: 0.07, vertexColors: true });
    readonly mesh = new THREE.Points(this.geometry, this.material);
    texture: THREE.DataTexture;
    private matrices = new Float32Array(1024 * 4);
    private textureFullUpload = true;
    private textureUniform: {
        value: THREE.DataTexture;
    };
    readonly colorMode = { value: 0 };
    readonly minZ = { value: 0 };
    readonly maxZ = { value: 3 };
    readonly ranges = new Map<string, Range>();
    private slots = new Map<number, number>();
    private capacity = 1024;
    private tail = 0;
    private holes = 0;
    pointCount = 0;
    uploadedAttributeBytes = 0;
    uploadedTexels = 0;
    constructor() {
        this.texture = this.makeTexture();
        this.textureUniform = { value: this.texture };
        this.allocate();
        this.mesh.frustumCulled = false;
        this.material.onBeforeCompile = shader => {
            Object.assign(shader.uniforms, { replicaMatrices: this.textureUniform, replicaColorMode: this.colorMode, replicaMinZ: this.minZ, replicaMaxZ: this.maxZ });
            shader.vertexShader = `attribute float slot;
        uniform sampler2D replicaMatrices;
        uniform float replicaColorMode, replicaMinZ, replicaMaxZ;
        vec4 replicaRow(int index) { return texelFetch(replicaMatrices, ivec2(index % 1024, index / 1024), 0); }
        vec3 replicaTransform(int row, vec3 p) { vec4 v=vec4(p,1.0); return vec3(dot(replicaRow(row),v),dot(replicaRow(row+1),v),dot(replicaRow(row+2),v)); }
        ` + shader.vertexShader;
            shader.vertexShader = shader.vertexShader.replace('#include <begin_vertex>', `
        int row=(int(slot)-1)*7+3;
        vec4 info=replicaRow(row+3);
        vec3 transformed=replicaTransform(int(info.x)*7,replicaTransform(row,position));
        // three declares vColor as vec4 (r185) or vec3 (older): write .rgb only.
        #ifdef USE_COLOR
        if(replicaColorMode==1.0) vColor.rgb=info.yzw;
        if(replicaColorMode==0.0) { float h=clamp((transformed.z-replicaMinZ)/max(0.1,replicaMaxZ-replicaMinZ),0.0,1.0); vColor.rgb=mix(vec3(0.1,0.3,0.8),vec3(1.0,0.7,0.15),h); }
        #endif
      `).replace('#include <project_vertex>', '#include <project_vertex>\nif(slot==0.0) gl_Position=vec4(2.0,2.0,2.0,1.0);');
        };
    }
    private makeTexture() {
        const t = new THREE.DataTexture(this.matrices, 1024, this.matrices.length / 4096, THREE.RGBAFormat, THREE.FloatType);
        this.textureFullUpload = true;
        t.onUpdate = () => { this.textureFullUpload = false; };
        t.needsUpdate = true;
        return t;
    }
    private allocate() {
        const previous = this.geometry;
        const geometry = new THREE.BufferGeometry();
        for (const [name, size, Type, normalized] of [['position', 3, Float32Array, false], ['slot', 1, Float32Array, false], ['color', 3, Uint8Array, true]] as const) {
            const old = this.geometry.getAttribute(name), data = new Type(this.capacity * size);
            if (old)
                data.set(old.array as any);
            geometry.setAttribute(name, new THREE.BufferAttribute(data, size, normalized).setUsage(THREE.DynamicDrawUsage));
        }
        geometry.setDrawRange(previous.drawRange.start, previous.drawRange.count);
        this.geometry = geometry;
        this.mesh.geometry = geometry;
        // Dispose while the previous geometry still owns all its old attributes.
        previous.dispose();
    }
    private upload(name: string, start: number, count: number) {
        const a = this.geometry.getAttribute(name) as THREE.BufferAttribute;
        a.addUpdateRange(start, count);
        a.needsUpdate = true;
        this.uploadedAttributeBytes += count * a.array.BYTES_PER_ELEMENT;
    }
    append(slot: number, sha: string, points: Float32Array, stride: number, rgba?: Uint8Array) {
        const key = chunkKey(slot, sha);
        const previous = this.ranges.get(key);
        if (previous) {
            if (previous.stride <= stride) return;
            // Replace synchronously only after finer cached bytes have arrived.
            this.remove(slot, sha);
        }
        const count = Math.ceil(points.length / 3 / stride);
        if (this.tail + count > this.capacity) {
            while (this.tail + count > this.capacity)
                this.capacity *= 2;
            this.allocate();
        }
        const position = this.geometry.getAttribute('position').array, ids = this.geometry.getAttribute('slot').array, colors = this.geometry.getAttribute('color').array;
        for (let i = 0; i < count; i++) {
            const source = i * stride, target = this.tail + i;
            position.set(points.subarray(source * 3, source * 3 + 3), target * 3);
            ids[target] = slot + 1;
            colors.set(rgba && rgba[source * 4 + 3] ? rgba.subarray(source * 4, source * 4 + 3) : [148, 148, 148], target * 3);
        }
        this.ranges.set(key, { slot, start: this.tail, count, stride });
        this.upload('position', this.tail * 3, count * 3);
        this.upload('color', this.tail * 3, count * 3);
        this.upload('slot', this.tail, count);
        this.tail += count;
        this.pointCount += count;
        this.geometry.setDrawRange(0, this.tail);
    }
    remove(slot: number, sha: string) {
        const key = chunkKey(slot, sha), r = this.ranges.get(key);
        if (!r)
            return;
        this.geometry.getAttribute('slot').array.fill(0, r.start, r.start + r.count);
        this.upload('slot', r.start, r.count);
        this.ranges.delete(key);
        this.pointCount -= r.count;
        this.holes += r.count;
        if (this.holes > this.capacity / 4)
            this.compact();
    }
    setStride(stride: number) { this.compact(stride); }
    compact(stride?: number) {
        let tail = 0;
        for (const r of this.ranges.values()) {
            const step = Math.max(1, (stride ?? r.stride) / r.stride), count = Math.ceil(r.count / step);
            for (let j = 0; j < count; j++)
                for (const name of ['position', 'color', 'slot']) {
                    const a = this.geometry.getAttribute(name), size = a.itemSize;
                    a.array.copyWithin((tail + j) * size, (r.start + j * step) * size, (r.start + j * step + 1) * size);
                }
            r.start = tail;
            r.count = count;
            r.stride *= step;
            tail += count;
        }
        this.tail = tail;
        this.pointCount = tail;
        this.holes = 0;
        this.geometry.setDrawRange(0, tail);
        for (const name of ['position', 'color', 'slot'])
            this.upload(name, 0, tail * this.geometry.getAttribute(name).itemSize);
    }
    private writeMatrix(texel: number, T: ArrayLike<number>, count = 3) {
        const end = (texel + count) * 4;
        if (end > this.matrices.length) {
            let size = this.matrices.length;
            while (size < end)
                size *= 2;
            const next = new Float32Array(size);
            next.set(this.matrices);
            this.matrices = next;
            this.texture.dispose();
            this.texture = this.makeTexture();
            this.textureUniform.value = this.texture;
        }
        this.matrices.set(Array.from(T).slice(0, count * 4), texel * 4);
        // three.js update ranges are scalar components, not texels.
        // WebGLTextures uploads each update range as a single texture row.
        for (let start = texel, remaining = this.textureFullUpload ? 0 : count; remaining > 0;) {
            const width = Math.min(remaining, 1024 - start % 1024);
            this.texture.addUpdateRange(start * 4, width * 4);
            start += width;
            remaining -= width;
        }
        this.texture.needsUpdate = true;
        this.uploadedTexels += count;
    }
    setSlot(slot: number, placement: number, T: ArrayLike<number>, color?: THREE.Color) {
        this.writeMatrix(slot * 7 + 3, T);
        if (this.slots.get(slot) !== placement || color) {
            this.writeMatrix(slot * 7 + 6, [placement, color?.r ?? 0.58, color?.g ?? 0.58, color?.b ?? 0.58], 1);
            this.slots.set(slot, placement);
        }
    }
    setPlacement(index: number, T: ArrayLike<number>) { this.writeMatrix(index * 7, T); }
    clear() { this.ranges.clear(); this.slots.clear(); this.tail = 0; this.holes = 0; this.pointCount = 0; this.geometry.setDrawRange(0, 0); }
    dispose() { this.geometry.dispose(); this.material.dispose(); this.texture.dispose(); }
}
