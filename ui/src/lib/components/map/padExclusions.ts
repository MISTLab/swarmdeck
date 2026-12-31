import type { MapRobot, RoutePoint } from './mapRobot.ts';

/** One metric boundary per ground-platform pad reach, shared by both maps. */
export function padExclusionRings(robots: readonly MapRobot[]): RoutePoint[][] {
  return robots.flatMap(robot => (robot.pad_exclusions ?? []).map(pad =>
    Array.from({length: 65}, (_, i) => ({
      x: pad.x + pad.radius_m * Math.cos(i * 2 * Math.PI / 64),
      y: pad.y + pad.radius_m * Math.sin(i * 2 * Math.PI / 64),
      z: pad.z
    }))
  ));
}
