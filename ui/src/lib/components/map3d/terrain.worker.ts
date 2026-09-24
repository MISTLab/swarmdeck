import { prepareTerrain, type CloudInput } from './terrainData';
import { TerrainTiles, type TerrainMessage } from './terrainTiles';
const terrain = new TerrainTiles();
self.onmessage = (event: MessageEvent<(CloudInput & { id: number }) | TerrainMessage>) => {
  try {
    if ('op' in event.data) {
      const update = terrain.message(event.data);
      if (update) {
        const transfer = update.tiles.flatMap(t => [t.voxels.centers.buffer, t.voxels.colors.buffer, t.mesh.positions.buffer, t.mesh.normals.buffer, t.mesh.colors.buffer]) as ArrayBuffer[];
        self.postMessage(update, { transfer });
      }
      return;
    }
    const data = prepareTerrain(event.data);
    const transfer = Object.values(data)
      .filter((v) => ArrayBuffer.isView(v))
      .map((v) => (v as ArrayBufferView).buffer as ArrayBuffer);
    self.postMessage({ id: event.data.id, data }, { transfer });
  } catch (error) {
    self.postMessage({ id: 'id' in event.data ? event.data.id : undefined, error: String(error) });
  }
};
