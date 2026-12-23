import { test } from 'node:test';
import assert from 'node:assert/strict';
import {
  decalPose,
  replicaNetworkTransforms,
  routePositions
} from '../src/lib/components/map3d/mapFrames.ts';
import type { LiveReplicaFrame } from '../src/lib/components/map3d/liveReplicaFrame.ts';
import {
  hasQualifiedRasterFrame,
  membersRasterCannotPlace,
  projectRobotToRaster,
  projectTrailToRaster,
  rasterProjection,
  RasterRobotProjectionCache,
  RasterTrailProjectionCache
} from '../src/lib/components/map2d/mapFrames.ts';
import { globalMapMembers } from '../src/lib/components/map/mapMembership.ts';
import {
  applyPlanarTransform,
  detectionPositionInFrame,
  overlayFrameOnGlobalGrid,
  planarTransform,
  planarTransformFromMatrix,
  resolveNetworkOverlayFrame
} from '../src/lib/components/map/overlayFrame.ts';
import type { Point, Pose, RobotState } from '../src/lib/types/protocol.ts';
import { TrailRecorder } from '../src/lib/stores/trailRecorder.ts';
const transform = { x: 10, y: 20, yaw: Math.PI / 2 };


test('network decals preserve the raster frame transform', () => {
  const pose = decalPose({width: 2, height: 4, resolution: 1, origin:{x:0,y:0}}, transform);
  assert.equal(pose.x, 8); assert.equal(pose.y, 21);
  assert.equal(pose.yaw, Math.PI / 2);
  assert.equal(pose.width, 2); assert.equal(pose.height, 4);
});

test('3D routes preserve map-frame height and only infer absent legacy Z', () => {
  const calls: [number, number][] = [];
  const positions = routePositions([
    { x: 1, y: 2, z: -0.4 },
    { x: 3, y: 4 },
    { x: 5, y: 6, z: 1.75 }
  ], (x, y) => {
    calls.push([x, y]);
    return 0.25;
  });
  assert.deepEqual(positions, [1, 2, -0.4, 3, 4, 0.25, 5, 6, 1.75]);
  assert.deepEqual(calls, [[3, 4]]);
});

test('3D route display sampling remains bounded and retains both endpoints', () => {
  const path = Array.from({ length: 5000 }, (_, x) => ({ x, y: x * 2, z: x / 10 }));
  const positions = routePositions(path);
  assert.equal(positions.length, 1024 * 3);
  assert.deepEqual(positions.slice(0, 3), [0, 0, 0]);
  assert.deepEqual(positions.slice(-3), [4999, 9998, 499.9]);
});

function packet(source: Pose, rawPose: Pose): RobotState {
  const apply = <T extends Point & { yaw?: number }>(point: T): T => {
    const c = Math.cos(source.yaw), s = Math.sin(source.yaw);
    return { ...point, x: source.x + point.x * c - point.y * s,
      y: source.y + point.x * s + point.y * c } as T;
  };
  const rawPath = [{ x: 0, y: 0 }, { x: 4, y: 1 }, { x: 8, y: 2 }];
  return {
    robot_id: 'r0', navigation_transform: source, pose: apply(rawPose),
    goal: apply({ x: 8, y: 2 }), planned_path: rawPath.map(apply),
    global_planned_path: rawPath.map(apply), local_planned_path: rawPath.slice(0, 2).map(apply)
  } as RobotState;
}

test('moving telemetry and a corrected source frame stay fixed on an older raster', () => {
  const raster = { r0: { x: -3, y: 7, yaw: -0.6 } };
  const first = projectRobotToRaster(packet({ x: 2, y: 1, yaw: 0.2 }, { x: 0, y: 0, yaw: 0 }), raster)!;
  const nextPacket = packet({ x: 12, y: -4, yaw: 1.1 }, { x: 1.5, y: 0.2, yaw: 0.3 });
  const second = projectRobotToRaster(nextPacket, raster)!;
  assert.ok(Math.hypot(second.goal!.x - first.goal!.x, second.goal!.y - first.goal!.y) < 1e-12);
  second.global_planned_path!.forEach((point, index) => assert.ok(Math.hypot(
    point.x - first.global_planned_path![index].x,
    point.y - first.global_planned_path![index].y
  ) < 1e-12));
  assert.notDeepEqual(second.pose, first.pose);

  const cache = new RasterRobotProjectionCache();
  assert.equal(cache.project(nextPacket, raster), cache.project(nextPacket, raster));
  const correctedRaster = { r0: { x: -2, y: 7, yaw: -0.6 } };
  assert.notEqual(cache.project(nextPacket, correctedRaster), cache.project(nextPacket, raster));
});

test('a recorded trail is placed on the raster with the robot that drove it', () => {
  const raster = { r0: { x: -3, y: 7, yaw: -0.6 } };
  const source = { x: 2, y: 1, yaw: 0.2 };
  const robot = packet(source, { x: 0, y: 0, yaw: 0 });
  // The trail holds the poses the robot reported, so projecting the trail and
  // projecting the robot must put the last point under the robot.
  const trail = [{ x: robot.pose.x, y: robot.pose.y }];
  const placed = projectTrailToRaster(trail, rasterProjection(robot, raster));
  const projected = projectRobotToRaster(robot, raster)!;
  assert.ok(Math.hypot(placed[0].x - projected.pose.x, placed[0].y - projected.pose.y) < 1e-12);

  // A robot the raster cannot place has nothing to draw; a robot that needs no
  // correction keeps its recorded points.
  assert.deepEqual(projectTrailToRaster(trail, rasterProjection(robot, undefined)), []);
  const legacy = { ...robot, navigation_transform: undefined };
  assert.equal(projectTrailToRaster(trail, rasterProjection(legacy, undefined)), trail);
});

test('mixed registration packets cannot create a fictitious trail on an unchanged raster', () => {
  const recorder = new TrailRecorder();
  const raster = { r0: { x: 0, y: 0, yaw: 0 } };
  let robot = packet(raster.r0, { x: 0, y: 0, yaw: 0 });
  recorder.record('r0', robot.pose.x, robot.pose.y, robot.navigation_transform);
  const cache = new RasterTrailProjectionCache();
  assert.deepEqual(cache.project(robot, recorder.points('r0'), raster), [{ x: 0, y: 0 }]);
  robot = packet({ x: 1, y: 0, yaw: 0 }, { x: 0, y: 0, yaw: 0 });
  recorder.record('r0', robot.pose.x, robot.pose.y, robot.navigation_transform);
  assert.deepEqual(cache.project(robot, recorder.points('r0'), raster), [{ x: 0, y: 0 }]);
});

test('trail placement is recomputed for a new point or a new raster, not for a redraw', () => {
  const raster = { r0: { x: -3, y: 7, yaw: -0.6 } };
  const robot = packet({ x: 2, y: 1, yaw: 0.2 }, { x: 0, y: 0, yaw: 0 });
  const trail = [{ x: 1, y: 1 }];
  const cache = new RasterTrailProjectionCache();
  const first = cache.project(robot, trail, raster);
  assert.equal(cache.project(robot, trail, raster), first);
  trail.push({ x: 1.4, y: 1 });
  assert.notEqual(cache.project(robot, trail, raster), first);
  const moved = cache.project(robot, trail, raster);
  assert.notEqual(cache.project(robot, trail, { r0: { x: -2, y: 7, yaw: -0.6 } }), moved);
});

test('missing raster provenance blocks projection and navigation qualification', () => {
  const robot = packet({ x: 2, y: 1, yaw: 0.2 }, { x: 0, y: 0, yaw: 0 });
  assert.equal(projectRobotToRaster(robot, undefined), null);
  assert.equal(hasQualifiedRasterFrame(robot, undefined), false);
  const legacy = { ...robot, navigation_transform: undefined };
  assert.equal(projectRobotToRaster(legacy, undefined), legacy);
  assert.equal(hasQualifiedRasterFrame(legacy, undefined), true);
});

const rasterFrames = { robot_0: { x: 0, y: 0, yaw: 0 }, robot_1: { x: 4, y: -2, yaw: 1.2 } };

test('an optimized raster on show is populated by its catalogue scope, not the SLAM merge', () => {
  // Measured on benchbot: the composite raster is displayed while the central
  // SLAM service is idle and reports no merged-map members at all.
  assert.deepEqual(
    globalMapMembers({
      showingOptimizedGrid: true,
      optimizedRobots: ['robot_0', 'robot_1'],
      transforms: rasterFrames,
      globalMembers: []
    }),
    ['robot_0', 'robot_1']
  );
  // The catalogue entry wins over both the transform header and the SLAM list.
  assert.deepEqual(
    globalMapMembers({
      showingOptimizedGrid: true,
      optimizedRobots: ['robot_0', 'robot_1'],
      transforms: { ...rasterFrames, robot_2: { x: 1, y: 1, yaw: 0 } },
      globalMembers: ['robot_2']
    }),
    ['robot_0', 'robot_1']
  );
});

test('an optimized raster whose scope the index no longer lists falls back to its transform header', () => {
  assert.deepEqual(
    globalMapMembers({
      showingOptimizedGrid: true,
      optimizedRobots: undefined,
      transforms: rasterFrames,
      globalMembers: []
    }),
    ['robot_0', 'robot_1']
  );
  // A listed scope with no robots is as good as unlisted.
  assert.deepEqual(
    globalMapMembers({
      showingOptimizedGrid: true,
      optimizedRobots: [],
      transforms: rasterFrames,
      globalMembers: ['robot_2']
    }),
    ['robot_0', 'robot_1']
  );
});

test('the SLAM merged grid keeps its own membership', () => {
  assert.deepEqual(
    globalMapMembers({
      showingOptimizedGrid: false,
      optimizedRobots: ['robot_0', 'robot_1'],
      transforms: rasterFrames,
      globalMembers: ['robot_1', 'robot_2']
    }),
    ['robot_1', 'robot_2']
  );
  assert.deepEqual(
    globalMapMembers({ showingOptimizedGrid: false, transforms: undefined, globalMembers: [] }),
    null
  );
});

test('nothing known about the global map places every robot on it', () => {
  // Operator decision: hiding robots is the worse failure, so both views show
  // everyone rather than nobody (the 2D canvas used to show nobody here).
  assert.equal(globalMapMembers({ showingOptimizedGrid: false, transforms: undefined }), null);
  assert.equal(globalMapMembers({ showingOptimizedGrid: true, transforms: undefined }), null);
  assert.equal(
    globalMapMembers({ showingOptimizedGrid: true, optimizedRobots: null, transforms: {}, globalMembers: null }),
    null
  );
});

test('the canvas names the members its raster cannot place, so the operator sees the gap', () => {
  // The 3D scene draws these robots; the 2D canvas has no transform to put
  // them on its raster, so it lists them instead of dropping them silently.
  const origin = { x: 0, y: 0, yaw: 0 };
  const members = [
    { ...packet(origin, origin), robot_id: 'robot_0' },
    { ...packet(origin, origin), robot_id: 'robot_2' },
    { ...packet(origin, origin), robot_id: 'robot_3', navigation_transform: undefined }
  ];
  assert.deepEqual(membersRasterCannotPlace(members, rasterFrames), ['robot_2']);
  assert.deepEqual(membersRasterCannotPlace(members, undefined), ['robot_0', 'robot_2']);
  assert.deepEqual(membersRasterCannotPlace([], rasterFrames), []);
});

test('network heatmaps require transform provenance from the displayed raster header', () => {
  const rasterFrames = { robot_2: { x: -0.02, y: -2.0, yaw: 0.0015 } };
  assert.deepEqual(overlayFrameOnGlobalGrid('robot_2', rasterFrames), rasterFrames.robot_2);
  assert.equal(overlayFrameOnGlobalGrid('robot_2', undefined), undefined);
  assert.equal(overlayFrameOnGlobalGrid('robot_9', rasterFrames), undefined);
});


test('the 2D raster and the 3D decal place overlays with the same rigid transform', () => {
  const pose = { x: 3.2, y: -1.7, yaw: 0.9 };
  const point = { x: 4.1, y: 2.3 };
  const c = Math.cos(pose.yaw), s = Math.sin(pose.yaw);
  const expected = { x: pose.x + point.x * c - point.y * s, y: pose.y + point.x * s + point.y * c };
  assert.deepEqual(applyPlanarTransform(planarTransform(pose), point), expected);
  const decal = decalPose({ width: 0, height: 0, resolution: 1, origin: point }, pose);
  assert.deepEqual({ x: decal.x, y: decal.y }, expected);
  const identity = decalPose({ width: 2, height: 4, resolution: 0.5, origin: { x: -1, y: 1 } });
  assert.deepEqual(identity, { width: 1, height: 2, x: -0.5, y: 2, yaw: 0 });
});

test('pad no-go circles follow the raster frame, retaining metric radius', () => {
  const robot = { robot_id: 'r0', pose: {x: 0, y: 0, yaw: 0}, planned_path: [],
    navigation_transform: {x: 0, y: 0, yaw: 0},
    pad_exclusions: [{drone_id: 'd', x: 1, y: 0, z: 0, radius_m: 2.4}]
  } as RobotState;
  const projected = projectRobotToRaster(robot, {r0: transform})!;
  assert.ok(Math.abs(projected.pad_exclusions![0].x - 10) < 1e-9);
  assert.ok(Math.abs(projected.pad_exclusions![0].y - 21) < 1e-9);
  assert.equal(projected.pad_exclusions![0].radius_m, 2.4);
});

function se3(x: number, y: number, z: number, yaw: number): number[][] {
  const c = Math.cos(yaw), s = Math.sin(yaw);
  return [
    [c, -s, 0, x],
    [s, c, 0, y],
    [0, 0, 1, z],
    [0, 0, 0, 1]
  ];
}

test('planarTransformFromMatrix extracts translation, height and yaw from SE(3)', () => {
  for (const pose of [
    { x: 0, y: 0, z: 0, yaw: 0 },
    { x: 8.75, y: -17.09, z: 0.42, yaw: 2.370354 },
    { x: -3.1, y: 4.2, z: -0.5, yaw: -1.9 }
  ]) {
    const out = planarTransformFromMatrix(se3(pose.x, pose.y, pose.z, pose.yaw));
    assert.ok(Math.abs(out.x - pose.x) < 1e-9);
    assert.ok(Math.abs(out.y - pose.y) < 1e-9);
    assert.ok(Math.abs((out.z ?? 0) - pose.z) < 1e-9);
    assert.ok(Math.abs(out.yaw - pose.yaw) < 1e-9);
  }
});

test('resolveNetworkOverlayFrame applies explicit frame transforms in both local and global modes', () => {
  const botman = { x: 8.75, y: -17.09, yaw: 2.370354 };
  const frames = { botman_0: botman };
  const fallback = { x: 0, y: 0, yaw: 0 };
  // Local mode with X-Map-Transforms must STILL apply the component transform.
  assert.deepEqual(resolveNetworkOverlayFrame('botman_0', frames, fallback, true), {
    placed: true,
    transform: botman
  });
  // Global mode with explicit frame transforms rejects robots absent from the frame.
  assert.deepEqual(resolveNetworkOverlayFrame('aslan_0', frames, fallback, false), {
    placed: false,
    transform: undefined
  });
  // Legacy mode (no frame transforms) falls back to navigation_transform in global, identity in local.
  assert.deepEqual(resolveNetworkOverlayFrame('botman_0', undefined, fallback, false), {
    placed: true,
    transform: fallback
  });
  assert.deepEqual(resolveNetworkOverlayFrame('botman_0', undefined, fallback, true), {
    placed: true,
    transform: undefined
  });
});

test('replicaNetworkTransforms uses live telemetry when online and falls back cleanly when offline or pre-frame', () => {
  const registeredMat = se3(8.75, -17.09, 0.1, 2.370354);
  const updatedMat = se3(9.0, -17.0, 0.1, 2.4);
  const frame: LiveReplicaFrame = {
    version: 1,
    mission_id: 'm1',
    session_id: 'm1',
    component_id: 'component:c1',
    frame_id: 'map',
    solution_order: [10, 0],
    robots: [
      {
        robot_id: 'botman_0',
        mission_id: 'm1',
        component_id: 'component:c1',
        navigation_frame: 'botman_0/odom',
        T_component_navigation: registeredMat,
        pose: { x: 0, y: 0, z: 0, yaw: 0 },
        goal: null,
        planned_path: [],
        global_planned_path: [],
        local_planned_path: [],
        freshness: { pose_s: 0.1, goal_s: null, path_s: null },
        solution_order: [10, 0]
      }
    ]
  };
  const onlineState = {
    robot_id: 'botman_0',
    online: true,
    live_mapping: {
      robot_id: 'botman_0',
      mission_id: 'm1',
      component_id: 'component:c1',
      navigation_frame: 'botman_0/odom',
      solution_order: [11, 0],
      authority_age_s: 0.2,
      T_component_navigation: updatedMat,
      pose: { x: 1, y: 2, z: 0, yaw: 0 }
    }
  } as unknown as RobotState;
  const online = replicaNetworkTransforms(
    frame,
    'component:c1',
    [onlineState],
    () => ({ state: onlineState, receivedAt: 1000 }),
    1100
  );
  assert.ok(Math.abs(online.botman_0.x - 9.0) < 1e-9);
  assert.ok(Math.abs(online.botman_0.yaw - 2.4) < 1e-9);

  // Offline robot keeps its registered T_component_navigation from the live frame.
  const offline = replicaNetworkTransforms(
    frame,
    'component:c1',
    [{ ...onlineState, online: false }],
    () => ({ state: { ...onlineState, online: false }, receivedAt: 1000 }),
    1100
  );
  assert.ok(Math.abs(offline.botman_0.x - 8.75) < 1e-9);
  assert.ok(Math.abs(offline.botman_0.yaw - 2.370354) < 1e-9);

  // Before liveFrame arrives, falls back to fleet live_mapping matching component_id.
  const preFrame = replicaNetworkTransforms(
    null,
    'component:c1',
    [onlineState],
    () => ({ state: onlineState, receivedAt: 1000 }),
    1100
  );
  assert.ok(Math.abs(preFrame.botman_0.x - 9.0) < 1e-9);
  assert.ok(Math.abs(preFrame.botman_0.yaw - 2.4) < 1e-9);
});

test('detections project into the displayed 2D raster or 3D replica frame using per-robot local centroids', () => {
  const botmanYaw = (122.51 * Math.PI) / 180;
  const aslanYaw = (0.46 * Math.PI) / 180;
  const mergedFrames = {
    aslan_0: { x: -0.024, y: 0.022, yaw: aslanYaw },
    botman_0: { x: 7.734, y: -17.496, yaw: botmanYaw }
  };

  // Single-robot detection from botman_0 placed on merged map (and on botman_0's own component raster).
  const botmanSpool = {
    position: { x: 8.465, y: -1.208 }, // stale pre-merge server position
    robot_ids: ['botman_0'],
    robot_positions: { botman_0: { x: 8.465, y: -1.208, count: 2 } }
  };
  const placedMerged = detectionPositionInFrame(botmanSpool, mergedFrames)!;
  const expectedBotman = applyPlanarTransform(planarTransform(mergedFrames.botman_0), {
    x: 8.465,
    y: -1.208
  });
  assert.ok(Math.hypot(placedMerged.x - expectedBotman.x, placedMerged.y - expectedBotman.y) < 1e-9);

  // Viewing aslan_0's local raster cannot place a botman_0-only object.
  assert.equal(detectionPositionInFrame(botmanSpool, { aslan_0: mergedFrames.aslan_0 }), null);

  // Multi-robot entity weights each robot's projected centroid by its viewpoint count,
  // and in local view uses only the displayed robot's observations.
  const sharedCone = {
    position: { x: 0, y: 0 },
    robot_ids: ['aslan_0', 'botman_0'],
    robot_positions: {
      aslan_0: { x: 5.791, y: -9.1, count: 1 },
      botman_0: { x: 7.975, y: -2.807, count: 3 }
    }
  };
  const aPlaced = applyPlanarTransform(planarTransform(mergedFrames.aslan_0), { x: 5.791, y: -9.1 });
  const bPlaced = applyPlanarTransform(planarTransform(mergedFrames.botman_0), { x: 7.975, y: -2.807 });
  const sharedPlaced = detectionPositionInFrame(sharedCone, mergedFrames)!;
  assert.ok(Math.abs(sharedPlaced.x - (aPlaced.x + 3 * bPlaced.x) / 4) < 1e-9);
  assert.ok(Math.abs(sharedPlaced.y - (aPlaced.y + 3 * bPlaced.y) / 4) < 1e-9);

  const localOnly = detectionPositionInFrame(sharedCone, { botman_0: mergedFrames.botman_0 })!;
  assert.ok(Math.hypot(localOnly.x - bPlaced.x, localOnly.y - bPlaced.y) < 1e-9);

  // Legacy single-robot object without robot_positions still reprojects via navigation_transform.
  const legacyObj = {
    position: { x: 8.465, y: -1.208 },
    robot_ids: ['botman_0']
  };
  const legacyPlaced = detectionPositionInFrame(
    legacyObj,
    mergedFrames,
    () => ({ x: 0, y: 0, yaw: 0 })
  )!;
  assert.ok(Math.hypot(legacyPlaced.x - expectedBotman.x, legacyPlaced.y - expectedBotman.y) < 1e-9);

  // Mock/legacy views without explicit frame transforms keep object.position unchanged.
  assert.deepEqual(detectionPositionInFrame(botmanSpool, undefined), botmanSpool.position);
});
