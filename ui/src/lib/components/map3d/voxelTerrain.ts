import * as THREE from 'three';
import { ReplicaPointLayer } from './replicaPointLayer.ts';
import { heightPercentile } from './ceilingCut.ts';
import type { TerrainTile, TerrainUpdate } from './terrainTiles.ts';
import type { CloudBounds, Map3DColorMode, Map3DRenderMode } from './types.ts';
interface TileMesh {
    data: TerrainTile;
    voxel: THREE.InstancedMesh;
    mesh: THREE.Mesh;
}
export class VoxelTerrain {
    readonly group = new THREE.Group();
    readonly points = new ReplicaPointLayer();
    readonly tiles = new Map<string, TileMesh>();
    readonly ceilingClipPlane = new THREE.Plane(new THREE.Vector3(0, 0, -1), 3);
    bounds: CloudBounds = { minX: -15, maxX: 15, minY: -15, maxY: 15, minZ: 0, maxZ: 3 };
    renderMode: Map3DRenderMode = 'voxels';
    colorMode: Map3DColorMode = 'elevation';
    pointSize = 0.07;
    voxelCount = 0;
    private proxy = false;
    private progressive = false;
    setProgressive(visible: boolean) { this.progressive = visible; this.visibility(); }
    private ground = new Map<string, Map<string, number>>();
    private heights = new Map<number, number>();
    get floorZ() { return heightPercentile(this.heights); }
    colorOf: (owner: string) => string = () => '#949494';
    constructor() { this.group.add(this.points.mesh); this.points.material.clippingPlanes = [this.ceilingClipPlane]; }
    get pointCount() { return this.points.pointCount; }
    get pointsMesh() { return this.points.mesh; }
    setCeilingCutoff(z: number) { this.ceilingClipPlane.constant = z; }
    setPointSize(size: number) { this.pointSize = size; this.points.material.size = size; }
    setRenderMode(mode: Map3DRenderMode) { this.renderMode = mode; this.visibility(); }
    setGaussianProxy(visible: boolean) { this.proxy = visible; this.visibility(); }
    private visibility() { this.points.mesh.visible = this.renderMode === 'points' || this.proxy || (this.renderMode !== 'gaussians' && (this.progressive || this.tiles.size === 0)); for (const t of this.tiles.values()) {
        t.voxel.visible = this.renderMode === 'voxels';
        t.mesh.visible = this.renderMode === 'mesh';
    } }
    setColorMode(mode: Map3DColorMode) { if (mode === this.colorMode)
        return; this.colorMode = mode; this.points.colorMode.value = { elevation: 0, robot: 1, camera: 2 }[mode]; for (const t of this.tiles.values())
        this.recolor(t); }
    /**
     * The nearest displayed terrain surface along `raycaster`'s ray: the voxel
     * boxes, or the triangle mesh in mesh mode (the voxels stand for the same
     * surface under points and gaussians), skipping what the ceiling cut
     * clips away. Null when the ray meets none.
     */
    surfaceHit(raycaster: THREE.Raycaster): THREE.Vector3 | null {
        const shown = [...this.tiles.values()].map((t) => (this.renderMode === 'mesh' ? t.mesh : t.voxel));
        const hit = raycaster.intersectObjects(shown, false).find((h) => this.ceilingClipPlane.distanceToPoint(h.point) >= -1e-6);
        return hit ? hit.point.clone() : null;
    }
    sampleGroundZ(x: number, y: number): number | undefined { const k = `${Math.floor(x / 0.5)},${Math.floor(y / 0.5)}`, values = this.ground.get(k); return values?.size ? Math.min(...values.values()) : undefined; }
    getGroundZ(x: number, y: number) { return this.sampleGroundZ(x, y) ?? 0; }
    private remove(key: string) {
        const t = this.tiles.get(key);
        if (!t)
            return;
        for (const [bin, count] of t.data.heights) {
            const next = this.heights.get(bin)! - count;
            if (next)
                this.heights.set(bin, next);
            else
                this.heights.delete(bin);
        }
        for (const m of [t.voxel, t.mesh]) {
            this.group.remove(m);
            m.geometry.dispose();
            (m.material as THREE.Material).dispose();
        }
        this.voxelCount -= t.data.voxels.centers.length / 3;
        for (const [k] of t.data.ground) {
            const refs = this.ground.get(k);
            refs?.delete(key);
            if (!refs?.size)
                this.ground.delete(k);
        }
        this.tiles.delete(key);
    }
    apply(update: TerrainUpdate) {
        for (const k of update.removedTiles)
            this.remove(k);
        let minZ = Infinity, maxZ = -Infinity;
        for (const data of update.tiles) {
            this.remove(data.key);
            const v = data.voxels, count = v.centers.length / 3;
            const voxel = new THREE.InstancedMesh(new THREE.BoxGeometry(update.voxelSize, update.voxelSize, update.voxelSize), new THREE.MeshLambertMaterial({ clippingPlanes: [this.ceilingClipPlane] }), count);
            const matrix = new THREE.Matrix4();
            for (let i = 0; i < count; i++) {
                matrix.makeTranslation(v.centers[i * 3], v.centers[i * 3 + 1], v.centers[i * 3 + 2]);
                voxel.setMatrixAt(i, matrix);
                minZ = Math.min(minZ, v.centers[i * 3 + 2]);
                maxZ = Math.max(maxZ, v.centers[i * 3 + 2]);
            }
            voxel.instanceMatrix.needsUpdate = true;
            const geometry = new THREE.BufferGeometry();
            geometry.setAttribute('position', new THREE.BufferAttribute(data.mesh.positions, 3));
            geometry.setAttribute('normal', new THREE.BufferAttribute(data.mesh.normals, 3));
            const mesh = new THREE.Mesh(geometry, new THREE.MeshLambertMaterial({ vertexColors: true, side: THREE.DoubleSide, clippingPlanes: [this.ceilingClipPlane] }));
            for (const [bin, count] of data.heights)
                this.heights.set(bin, (this.heights.get(bin) ?? 0) + count);
            const t = { data, voxel, mesh };
            this.tiles.set(data.key, t);
            this.group.add(voxel, mesh);
            this.voxelCount += count;
            for (const [k, z] of data.ground) {
                let refs = this.ground.get(k);
                if (!refs)
                    this.ground.set(k, refs = new Map());
                refs.set(data.key, z);
            }
            this.recolor(t);
        }
        if (minZ < this.points.minZ.value - 0.25 || maxZ > this.points.maxZ.value + 0.25) {
            this.points.minZ.value = Math.min(minZ, this.points.minZ.value);
            this.points.maxZ.value = Math.max(maxZ, this.points.maxZ.value);
            if (this.colorMode === 'elevation')
                for (const t of this.tiles.values())
                    this.recolor(t);
        }
        this.visibility();
    }
    private recolor(t: TileMesh) {
        const color = new THREE.Color();
        const sample = (positions: Float32Array, colors: Float32Array, owners: string[], i: number) => {
            if (this.colorMode === 'camera')
                return color.setRGB(colors[i * 3], colors[i * 3 + 1], colors[i * 3 + 2]);
            if (this.colorMode === 'robot')
                return color.set(this.colorOf(owners[i]));
            const h = THREE.MathUtils.clamp((positions[i * 3 + 2] - this.points.minZ.value) / Math.max(0.1, this.points.maxZ.value - this.points.minZ.value), 0, 1);
            return color.setHSL((1 - h) * 0.65, 0.8, 0.5);
        };
        const v = t.data.voxels;
        for (let i = 0; i < v.centers.length / 3; i++)
            t.voxel.setColorAt(i, sample(v.centers, v.colors, v.owners, i));
        if (t.voxel.instanceColor)
            t.voxel.instanceColor.needsUpdate = true;
        const m = t.data.mesh, colors = new Float32Array(m.colors.length);
        for (let i = 0; i < m.positions.length / 3; i++)
            sample(m.positions, m.colors, m.owners, i).toArray(colors, i * 3);
        t.mesh.geometry.setAttribute('color', new THREE.BufferAttribute(colors, 3));
    }
    clear() { for (const key of [...this.tiles.keys()])
        this.remove(key); this.points.clear(); this.ground.clear(); this.heights.clear(); this.visibility(); }
    dispose() { this.clear(); this.points.dispose(); }
}
