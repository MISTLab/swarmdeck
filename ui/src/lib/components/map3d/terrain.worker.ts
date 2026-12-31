import { TerrainTiles, type TerrainMessage } from './terrainTiles';
const terrain = new TerrainTiles();
let generation = 0;
self.onmessage = (event: MessageEvent<TerrainMessage & { generation: number }>) => {
  try {
    if (event.data.generation !== generation) {
      generation = event.data.generation;
      terrain.resend();
    }
    const update = terrain.message(event.data);
    if (update) {
      const transfer = update.tiles.flatMap(t => [
        t.voxels.centers.buffer, t.voxels.colors.buffer, t.mesh.positions.buffer,
        t.mesh.normals.buffer, t.mesh.colors.buffer
      ]) as ArrayBuffer[];
      self.postMessage({ ...update, generation }, { transfer });
    }
  } catch (error) {
    self.postMessage({ generation, error: String(error) });
  }
};
