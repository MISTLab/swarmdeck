export const QUALITY = {
  low: { points: 250000, voxels: 30000, splats: 30000, dpr: 1, fps: 30 },
  balanced: { points: 600000, voxels: 80000, splats: 80000, dpr: 1.5, fps: 45 },
  high: { points: 1200000, voxels: 160000, splats: 150000, dpr: 2, fps: 60 }
} as const;
export type Quality = keyof typeof QUALITY;
