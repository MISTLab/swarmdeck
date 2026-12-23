<script lang="ts">
  import { onMount, untrack } from 'svelte';
  import { CanvasViewport, type CanvasView } from './canvasViewport';
  import { goalPolicy, participantMode, trialPerimeter } from '$lib/stores/station';
  import { record } from '$lib/stores/ideas';
  import {
    loadNorthRotation,
    rotation2DFromYaw3D,
    saveNorthRotation,
    wrapAngle,
    yaw3DFromRotation2D
  } from '../map/viewOrientation';
  import { CanvasInteraction, qualifiedNavigateTargets } from './canvasInteraction';
  import { MAP_POLL_TICK_MS, MapPollScheduler } from './mapPollScheduler';
  import {
    membersRasterCannotPlace,
    RasterRobotProjectionCache,
    RasterTrailProjectionCache
  } from './mapFrames';
  import {
    Box,
    Compass,
    Crosshair,
    Focus,
    Grid3X3,
    Layers3,
    Locate,
    Maximize2,
    Minus,
    Plus,
    RotateCcw,
    RotateCw,
    Route,
    ScanLine,
    Tags,
    Trash2,
    Wifi
  } from 'lucide-svelte';
  let Map3D = $state<typeof import('../map3d/Map3D.svelte').default | null>(null);
  let map3DLoadError = $state('');
  $effect(() => {
    if(show3D && !Map3D) import('../map3d/Map3D.svelte').then(module=>Map3D=module.default).catch(error=>map3DLoadError=String(error));
  });
  import { fleet } from '$lib/stores/fleet.svelte';
  import { mapStore } from '$lib/stores/mapstore.svelte';
  import { mapRobots } from '$lib/stores/mapRobots.svelte';
  import { replicaTactical } from '$lib/stores/replicaTactical.svelte';
  import { session } from '$lib/stores/session.svelte';
  import { trails } from '$lib/stores/trails.svelte';
  import { navigation } from '$lib/stores/navigation.svelte';
  import { settings } from '$lib/stores/settings.svelte';
  import { review } from '$lib/stores/review.svelte';
  import { detectionCatalog } from '$lib/stores/detection.svelte';
  import { actions } from '$lib/api/connection';
  import { postGlobalRasterGoal } from './globalGoal';
  import { robotOptimizedScope } from '$lib/stores/optimizedScopes';
  import { droneGoalRefusal } from '../fleet/flightStatus';
  import { robotDisplayName } from '$lib/robotDisplayName';
  import ReplicaCatalogueSelector from '$lib/components/replicas/ReplicaCatalogueSelector.svelte';
  import ReplicaCatalogueAuto from '$lib/components/replicas/ReplicaCatalogueAuto.svelte';
  import type { MapRegistration } from '$lib/types/protocol';
  import {
    drawLoopClosures,
    drawMetricGrid,
    drawNetworkHeatmap,
    metricGridSpacing,
    drawReviewedObjects,
    drawRobots,
    drawScaleBar,
    hitTestReviewedObject,
    reviewedObjectPosition
  } from './mapLayers';

  let host = $state<HTMLDivElement | null>(null);
  let canvas = $state<HTMLCanvasElement | null>(null);
  let map3D = $state<{
    centreFleet: () => void;
    centreSelected: () => void;
    zoomBy: (factor: number) => void;
    fitCloud: () => void;
    rotateBy?: (angle: number) => void;
    resetRotation?: () => void;
    getYaw?: () => number | null;
    setYaw?: (yaw: number) => void;
  } | null>(null);
  const initialNorthRotation = loadNorthRotation(
    typeof localStorage !== 'undefined' ? localStorage : null
  );
  const initialYaw3D =
    Math.abs(initialNorthRotation) > 0.01
      ? yaw3DFromRotation2D(initialNorthRotation)
      : undefined;
  let northRotation = $state(initialNorthRotation);
  let pendingYaw3D = $state<number | undefined>(
    initialYaw3D
  );
  let yaw3D = $state<number>(initialYaw3D ?? -0.75);
  const view = $state<CanvasView>({
    scale: 0.55,
    tx: 0,
    ty: 0,
    rotation: initialNorthRotation,
    initialised: false
  });
  let follow = $state(true);
  let cursorWorld = $state<{ x: number; y: number } | null>(null);
  let layersOpen = $state(false);
  // Begin participant trials with the lightweight lidar raster so the initial
  // reconstruction download does not compete with the selected camera.
  const initialView = typeof location === 'undefined' ? null : new URLSearchParams(location.search).get('view');
  let show3D = $state(participantMode ? initialView === '3d' : initialView !== '2d');
  function setShow3D(next: boolean) {
    if (next === show3D) return;
    if (!next) {
      const yaw3D = map3D?.getYaw?.();
      if (typeof yaw3D === 'number' && Number.isFinite(yaw3D)) {
        const targetRotation = rotation2DFromYaw3D(yaw3D);
        if (view.initialised && canvas) {
          const rect = canvas.getBoundingClientRect();
          viewport.rotateAt(wrapAngle(targetRotation - view.rotation), rect.width / 2, rect.height / 2);
        } else {
          view.rotation = targetRotation;
        }
      }
    } else {
      const targetYaw = yaw3DFromRotation2D(view.rotation);
      pendingYaw3D = targetYaw;
      map3D?.setYaw?.(targetYaw);
    }
    show3D = next;
  }

  let observedExplicitShowRevision = replicaTactical.explicitShowRevision;
  $effect(() => {
    const revision = replicaTactical.explicitShowRevision;
    if (revision !== observedExplicitShowRevision) {
      observedExplicitShowRevision = revision;
      setShow3D(true);
    }
  });
  let showGrid = $state(true);
  let showTrails = $state(true);
  let showLabels = $state(true);
  let showSensors = $state(false);
  let showPlans = $state(true);
  let showNetwork = $state(false);
  let resetPending = $state(false);
  let resetError = $state<string | null>(null);

  const overlayCache = new RasterRobotProjectionCache();
  const trailCache = new RasterTrailProjectionCache();
  const seenMapEpochs = new Map<string, string>();
  $effect(() => {
    for (const [robotId, epoch] of Object.entries(mapStore.robotMapEpochs)) {
      if (seenMapEpochs.get(robotId) === epoch) continue;
      seenMapEpochs.set(robotId, epoch);
      trails.clear(robotId);
      mapRobots.clear();
    }
  });

  /** A robot's recorded history, placed on the raster this canvas is showing. */
  function trailOnRaster(robotId: string): readonly { x: number; y: number }[] {
    const robot = fleet.get(robotId);
    if (!robot) return [];
    return trailCache.project(robot, trails.points(robotId), mapStore.info?.transforms);
  }

  /** Members the 3D scene draws but this raster cannot place, named for the operator. */
  const notOnRaster = $derived(
    mapStore.info ? membersRasterCannotPlace(membersOfMap(), mapStore.info.transforms).map(robotDisplayName) : []
  );

  const viewport = new CanvasViewport(view);
  const { screenOf } = viewport;

  /** The robots this map has, shared with the 3D scene, before the raster places them. */
  function membersOfMap() {
    const ids = mapRobots.ids;
    return fleet.robots.filter((robot) => ids.includes(robot.robot_id));
  }

  function robotsOnMap() {
    return membersOfMap()
      .map((robot) => overlayCache.project(robot, mapStore.info?.transforms))
      .filter((robot): robot is (typeof fleet.robots)[number] => robot !== null);
  }

  function centreOnFleet() {
    const info = mapStore.info;
    if (!info || !canvas || fleet.count === 0) return;
    let sx = 0,
      sy = 0,
      n = 0;
    for (const r of robotsOnMap()) {
      const g = mapStore.worldToGrid(r.pose.x, r.pose.y);
      if (!g) continue;
      sx += g.gx;
      sy += g.gy;
      n++;
    }
    if (!n) return;
    viewport.centreAt(sx / n, sy / n, canvas.width / devicePixelRatio, canvas.height / devicePixelRatio);
  }

  function centreOnSelected() {
    const info = mapStore.info;
    if (!info || !canvas) return;
    const selected = robotsOnMap().filter((robot) => fleet.selected.includes(robot.robot_id));
    if (!selected.length) return;
    let gx = 0;
    let gy = 0;
    for (const robot of selected) {
      const p = mapStore.worldToGrid(robot.pose.x, robot.pose.y);
      if (!p) continue;
      gx += p.gx;
      gy += p.gy;
    }
    viewport.centreAt(
      gx / selected.length,
      gy / selected.length,
      canvas.width / devicePixelRatio,
      canvas.height / devicePixelRatio
    );
    follow = false;
  }

  function clearTrails() {
    trails.clear();
    trailCache.clear();
  }

  async function resetMaps(robotId?: string) {
    const label = robotId ? robotDisplayName(robotId) : 'every robot';
    const confirmed = window.confirm(
      `Reset the accumulated map for ${label}?\n\n` +
        (robotId
          ? "This stops this robot and restarts its mapping and planner from where it stands. Its old map and closures are retired; other robots keep their maps and missions. Return Home uses the new start unless a surveyed start is configured."
          : 'This requests a fleet map reset. Peer mapping requires the full mission reset instead.')
    );
    if (!confirmed) return;

    resetPending = true;
    resetError = null;
    try {
      await actions.resetMap(robotId);
      if (robotId) trails.clear(robotId);
      else clearTrails();
      if (!robotId || mapStore.viewMode === 'global' || mapStore.viewRobot === robotId) {
        await mapStore.reloadCurrentView();
      }
      await mapStore.refreshStatus();
    } catch (error) {
      resetError = error instanceof Error ? error.message : 'Map reset failed';
    } finally {
      resetPending = false;
    }
  }

  function fitMap() {
    const info = mapStore.info;
    if (!info || !host) return;
    const bounds = perimeter();
    if (bounds) {
      const a = bounds[0], b = bounds[2];
      const diagonal = Math.hypot(a.gx - b.gx, a.gy - b.gy);
      if (diagonal > 0) {
        view.scale = Math.max(0.12, Math.min(6, (Math.min(host.clientWidth, host.clientHeight) - 48) / diagonal));
        viewport.centreAt((a.gx+b.gx)/2, (a.gy+b.gy)/2, host.clientWidth, host.clientHeight);
        follow = false;
        return;
      }
    }
    viewport.fit(host.clientWidth, host.clientHeight, info);
    if (view.rotation) {
      viewport.centreAt(info.width / 2, info.height / 2, host.clientWidth, host.clientHeight);
    }
    follow = false;
  }

  function zoomBy(factor: number, ax?: number, ay?: number) {
    if (!canvas) return;
    const rect = canvas.getBoundingClientRect();
    viewport.zoomAt(factor, ax ?? rect.width / 2, ay ?? rect.height / 2);
    follow = false;
  }

  function rotateBy(angleDelta: number, ax?: number, ay?: number) {
    if (show3D) {
      map3D?.rotateBy?.(angleDelta);
      follow = false;
      return;
    }
    if (!canvas) return;
    const rect = canvas.getBoundingClientRect();
    viewport.rotateAt(angleDelta, ax ?? rect.width / 2, ay ?? rect.height / 2);
    follow = false;
  }

  const currentRotation = $derived(show3D ? rotation2DFromYaw3D(yaw3D) : view.rotation);
  const offsetFromNorth = $derived(wrapAngle(currentRotation - northRotation));
  const rotatedFromNorth = $derived(Math.abs(offsetFromNorth) > 0.01);
  const hasCustomNorth = $derived(Math.abs(northRotation) > 0.01);

  function setCurrentAsNorth() {
    northRotation = saveNorthRotation(
      currentRotation,
      typeof localStorage !== 'undefined' ? localStorage : null
    );
  }

  function resetRotation() {
    if (rotatedFromNorth) {
      if (show3D) {
        const targetYaw = yaw3DFromRotation2D(northRotation);
        pendingYaw3D = targetYaw;
        map3D?.setYaw?.(targetYaw);
        return;
      }
      if (!canvas) return;
      const rect = canvas.getBoundingClientRect();
      rotateBy(wrapAngle(northRotation - view.rotation), rect.width / 2, rect.height / 2);
      return;
    }
    if (hasCustomNorth) {
      northRotation = saveNorthRotation(
        0,
        typeof localStorage !== 'undefined' ? localStorage : null
      );
      if (show3D) {
        const targetYaw = yaw3DFromRotation2D(0);
        pendingYaw3D = targetYaw;
        map3D?.setYaw?.(targetYaw);
        return;
      }
      if (!canvas) return;
      const rect = canvas.getBoundingClientRect();
      rotateBy(wrapAngle(-view.rotation), rect.width / 2, rect.height / 2);
    }
  }

  function toggleFollow() {
    follow = !follow;
    if (!follow) return;
    if (show3D) map3D?.centreFleet();
    else centreOnFleet();
  }

  function centreSelectedForView() {
    if (show3D) {
      map3D?.centreSelected();
      follow = false;
    } else {
      centreOnSelected();
    }
  }

  function zoomForView(factor: number) {
    if (show3D) map3D?.zoomBy(factor);
    else zoomBy(factor);
  }

  function fitView() {
    if (show3D) {
      map3D?.fitCloud();
      follow = false;
    } else {
      fitMap();
    }
  }

  // Canvas layers live in mapLayers.ts; this component owns only viewport state.
  function perimeter() {
    const info = mapStore.info;
    if (!participantMode || !info?.transforms) return;
    for (const id of Object.keys(info.transforms).sort()) {
      const mapping = fleet.get(id)?.live_mapping;
      if (!mapping) continue;
      const points = trialPerimeter(mapping.mission_id, id, mapping.robot_map_epoch, info.transforms[id]);
      if (points) return points.map(({x,y}) => mapStore.worldToGrid(x,y)!);
    }
  }

  function draw() {
    if(show3D || document.hidden) return;
    if (!canvas || !host) return;
    const ctx = canvas.getContext('2d');
    if (!ctx) return;

    const dpr = window.devicePixelRatio || 1;
    const w = host.clientWidth;
    const h = host.clientHeight;
    if (canvas.width !== w * dpr || canvas.height !== h * dpr) {
      canvas.width = w * dpr;
      canvas.height = h * dpr;
    }
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, w, h);
    ctx.fillStyle = '#d6dae0';
    ctx.fillRect(0, 0, w, h);

    const info = mapStore.info;
    const grid = mapStore.canvas;
    if (viewport.adoptRaster(info, fleet.count > 0)) {
      fitMap();
      // A local map belongs to one robot. Centre it on that robot when the
      // async map load completes, even if the operator had panned the prior
      // robot's map.
      if (!perimeter() && mapStore.viewMode === 'local' && mapStore.viewRobot) {
        centreOnFleet();
      }
    }
    if (follow) centreOnFleet();

    if (grid && info) {
      const gw = info.width * view.scale;
      const gh = info.height * view.scale;
      ctx.save();
      ctx.translate(view.tx, view.ty);
      if (view.rotation) ctx.rotate(view.rotation);
      ctx.imageSmoothingEnabled = view.scale < 1;
      ctx.drawImage(grid, 0, 0, gw, gh);
      const mask = mapStore.occupancyMask(view.scale);
      if (mask) {
        ctx.imageSmoothingEnabled = false;
        ctx.drawImage(mask, 0, 0, gw, gh);
      }
      ctx.restore();
      drawNetworkHeatmap(ctx, screenOf, view, showNetwork);
    }

    drawMetricGrid(ctx, w, h, info, view, screenOf, showGrid);
    const boundary = perimeter();
    if (boundary) {
      ctx.save();
      ctx.beginPath();
      boundary.forEach(({gx,gy}, i) => {
        const {sx, sy} = screenOf(gx, gy);
        if (i === 0) ctx.moveTo(sx,sy);
        else ctx.lineTo(sx,sy);
      });
      ctx.closePath();
      ctx.lineWidth = 2;
      ctx.strokeStyle = '#256489';
      ctx.setLineDash([7, 4]);
      ctx.stroke();
      ctx.restore();
    }
    drawLoopClosures(ctx, screenOf, showPlans);
    if (!participantMode) drawReviewedObjects(ctx, screenOf);
    if (info) {
      drawRobots(ctx, robotsOnMap(), {
        info,
        view,
        screenOf,
        trailOf: trailOnRaster,
        showTrails,
        showPlans,
        showSensors,
        showLabels
      });
    }
    drawScaleBar(ctx, info, view, w, h);
  }

  // Redraw whenever the map, fleet, settings, or view changes.
  $effect(() => {
    if (mapStore.viewMode === 'local' && mapStore.viewRobot && !fleet.isEnabled(mapStore.viewRobot)) {
      void mapStore.setViewPreference('global', null);
    }
  });

  // Redraw on demand & resize observer.
  //
  // The canvas used to redraw on every animation frame whether or not anything
  // had changed, and did so even while the 3D view was covering it. Nothing on
  // it animates on its own, so a frame is drawn only when one of the things it
  // is drawn from changed.
  let redrawHandle = 0;
  function scheduleDraw() {
    if (redrawHandle || show3D || document.hidden) return;
    redrawHandle = requestAnimationFrame(() => {
      redrawHandle = 0;
      draw();
    });
  }

  $effect(() => {
    // Everything the canvas is drawn from.
    void show3D;
    void mapRobots.ids;
    void mapStore.revision;
    void mapStore.seq;
    void mapStore.ready;
    void mapStore.info;
    void mapStore.viewMode;
    void mapStore.viewRobot;
    void mapStore.slamGraphs;
    void fleet.sceneRevision;
    void fleet.selected;
    void trails.revision;
    void review.proposals;
    void review.entities;
    void review.selected;
    void review.highlighted;
    void settings.value.robots;
    void view.scale;
    void view.tx;
    void view.ty;
    void view.rotation;
    void view.initialised;
    void follow;
    void showGrid;
    void showTrails;
    void showLabels;
    void showSensors;
    void showPlans;
    void showNetwork;
    untrack(scheduleDraw);
  });

  $effect(() => {
    const ro = new ResizeObserver(() => scheduleDraw());
    if (host) ro.observe(host);
    const onVisibility = () => scheduleDraw();
    document.addEventListener('visibilitychange', onVisibility);
    return () => {
      if (redrawHandle) cancelAnimationFrame(redrawHandle);
      redrawHandle = 0;
      document.removeEventListener('visibilitychange', onVisibility);
      ro.disconnect();
    };
  });

  $effect(() => {
    const cancelGoalMode = (event: KeyboardEvent) => {
      if (event.key === 'Escape') navigation.cancelGoalMode();
    };
    window.addEventListener('keydown', cancelGoalMode);
    return () => window.removeEventListener('keydown', cancelGoalMode);
  });

  // The map's HTTP polling: one timer for the raster catalogue, the merge
  // status and the raster image, each at its own cadence, none of it while the
  // tab is hidden and no raster image while the 3D view is covering the canvas.
  // One live-frame poll survives dimension switches, including a 2D-only URL.
  $effect(() => {
    replicaTactical.selection;
    replicaTactical.preference;
    untrack(() => {
      mapRobots.select();
      if (!document.hidden) mapRobots.refresh();
    });
  });
  onMount(() => {
    const tick = () => { if (!document.hidden) mapRobots.refresh(); };
    const timer = window.setInterval(tick, 1000);
    document.addEventListener('visibilitychange', tick);
    return () => {
      window.clearInterval(timer);
      document.removeEventListener('visibilitychange', tick);
      mapRobots.dispose();
    };
  });
  $effect(() => {
    mapStore.selectedRasterScope;
    if (!show3D) untrack(() => void mapStore.refreshGlobalOptimizedView({ indexLoaded: true }));
  });

  const mapPoll = new MapPollScheduler();
  $effect(() => {
    const visible = !show3D;
    untrack(() => mapPoll.invalidate());
    const tick = () =>
      void mapStore.poll(
        mapPoll.due({
          now: Date.now(),
          hidden: document.hidden,
          rasterVisible: visible,
          rasterReady: mapStore.ready
        })
      );
    tick();
    const timer = window.setInterval(tick, MAP_POLL_TICK_MS);
    document.addEventListener('visibilitychange', tick);
    return () => {
      window.clearInterval(timer);
      document.removeEventListener('visibilitychange', tick);
    };
  });

  $effect(() => {
    const selectedRobot = fleet.selected.length === 1 ? fleet.selected[0] : null;
    void mapStore.statusUpdatedAt;
    untrack(() => {
      void mapStore.selectRobotView(selectedRobot);
    });
  });

  $effect(() => {
    void mapStore.viewMode;
    void mapStore.viewRobot;
    untrack(() => {
      // Only the cached raster placement is stale; the recorded history is in
      // the world frame and belongs to the robot, not to the view.
      trailCache.clear();
      viewport.forgetRaster();
    });
  });

  // Pointer gestures, picking and goal entry live in canvasInteraction.ts.
  const interaction = new CanvasInteraction(viewport, {
    goalMode: () => navigation.goalMode,
    robotsOnMap,
    worldToGrid: (x, y) => mapStore.worldToGrid(x, y),
    gridToWorld: (gx, gy) => mapStore.gridToWorld(gx, gy),
    reviewedObjectAt: (x, y) => hitTestReviewedObject(x, y, screenOf),
    reviewSelected: () => review.selected,
    selectReview: (id) => review.select(id),
    focusRobot: (id) => actions.focusRobot(id),
    selectRobot: (id, additive) => {
      fleet.select(id, additive);
      actions.selectRobots(fleet.selected);
    },
    goalTargets: navigateTargets,
    goalScope: () => mapStore.globalOptimizedScope,
    sendGoal: (id, scope, world) => {
      const refusal = droneGoalRefusal(fleet.get(id));
      if (refusal) {
        actions.offerTakeoff(id, refusal);
        return Promise.reject(new Error(refusal));
      }
      // Read as the click is handled: every target is sent, and goal mode
      // finished, before this click's requests can be answered.
      const exploreHere = navigation.exploreHereRobot === id;
      // A robot's own raster is drawn in its live component's frame: the goal
      // goes to that component (the live goal API knows no robot scope).
      const component = scope === robotOptimizedScope(id) ? fleet.get(id)?.live_mapping?.component_id : scope;
      if (!component) return Promise.reject(new Error(`${id} has no live map yet`));
      // A 2D click has no surface height: a drone flies level to it.
      const policy = goalPolicy(id);
      if (policy.blocked || (policy.knownOnly && exploreHere)) {
        record('goal_blocked_2d', { id, component, x: world.x, y: world.y });
        return Promise.reject(new Error('2D goal unavailable in this pretest'));
      }
      record('goal_request_2d', { id, component, x: world.x, y: world.y });
      return postGlobalRasterGoal(id, component, world, fetch, !policy.knownOnly && navigation.exploreIfUnknown, exploreHere);
    },
    goalRefused: (id, reason) =>
      session.addAlert({
        id: `raster_goal_${id}`,
        level: 'warn',
        kind: 'fault',
        robot_id: id,
        message: `Goal on the raster refused: ${reason instanceof Error ? reason.message : String(reason)}`,
        t_wall: Date.now() / 1000,
        acknowledged: false
      }),
    cancelGoalMode: () => navigation.cancelGoalMode(),
    finishGoal: (world) => navigation.finishGoal(world),
    stopFollowing: () => (follow = false),
    setCursor: (world) => (cursorWorld = world),
    canvasCenter: () => (canvas ? { x: canvas.clientWidth / 2, y: canvas.clientHeight / 2 } : null)
  });

  function navigateTargets() {
    return qualifiedNavigateTargets(
      fleet.selected,
      (id) => fleet.can(id, 'navigate'),
      (id) => fleet.get(id),
      mapStore.info?.transforms
    );
  }

  function canvasOrigin() {
    if (!canvas) return null;
    const rect = canvas.getBoundingClientRect();
    return { x: rect.left, y: rect.top };
  }

  function onPointerDown(e: PointerEvent) {
    (e.target as HTMLElement).setPointerCapture(e.pointerId);
    interaction.pointerDown(e.pointerId, { x: e.clientX, y: e.clientY }, e.button, e.altKey);
  }

  function onPointerMove(e: PointerEvent) {
    interaction.pointerMove(e.pointerId, { x: e.clientX, y: e.clientY }, canvasOrigin);
  }

  function onPointerUp(e: PointerEvent) {
    interaction.pointerUp(e.pointerId, { x: e.clientX, y: e.clientY }, canvasOrigin, e.shiftKey);
  }

  function onWheel(e: WheelEvent) {
    e.preventDefault();
    if (!canvas) return;
    const rect = canvas.getBoundingClientRect();
    zoomBy(e.deltaY < 0 ? 1.12 : 1 / 1.12, e.clientX - rect.left, e.clientY - rect.top);
  }

  const canGoal = $derived(navigateTargets().length);
  const registrationEntries = $derived(Object.entries(mapStore.status?.registrations ?? {}));
  const resetRobotId = $derived(fleet.selected.length === 1 ? fleet.selected[0] : null);
  const resetRobot = $derived(resetRobotId ? fleet.get(resetRobotId) : undefined);
  const viewedNetwork = $derived(
    mapStore.viewRobot
      ? fleet.get(mapStore.viewRobot)?.network ?? null
      : (fleet.selected[0] ? fleet.get(fleet.selected[0])?.network : fleet.robots[0]?.network) ?? null
  );
  const resetRobotBlocked = $derived(
    resetPending || !resetRobot
  );
  const resetAllBlocked = $derived(
    resetPending ||
      fleet.robots.some((robot) => robot.nav_status === 'active' || robot.goal !== null)
  );

  /** Why a match has not been accepted, in terms the operator can act on:
   *  drive the robots through the same rooms, versus this building cannot be
   *  told apart under rotation and needs a configured start pose. */
  function registrationBlocker(item: MapRegistration): string {
    if (item.support < 0.35) return 'Waiting for overlap';
    if (item.yaw_ratio > 0.8) return 'Rotation ambiguous';
    return 'Too little detail';
  }
</script>

<div class="panel-glow relative h-full w-full overflow-hidden rounded-[--radius-panel] border border-transparent bg-bg">
  <ReplicaCatalogueAuto />
  <!--
    The 3D view sits over the 2D one rather than replacing it. 2D stays the
    operator's working surface — it is where goals are set and where the fleet
    is supervised — and 3D is a way of inspecting what the robots have actually
    built. Load it on first use, then keep the bounded scene while 2D is shown.
    Its active prop pauses rendering and requests without losing the map.
  -->
  {#if show3D || Map3D}
    <div class="absolute inset-0 z-10" class:hidden={!show3D} aria-hidden={!show3D}>
      {#if Map3D}
      <Map3D
        bind:this={map3D}
        active={show3D}
        {follow}
        {showGrid}
        {showTrails}
        {showLabels}
        {showSensors}
        {showPlans}
        {showNetwork}
        initialYaw={pendingYaw3D}
        trails={trails.all()}
        onCameraInteraction={() => (follow = false)}
        onCursorChange={(coords) => (cursorWorld = coords)}
        onYawChange={(y) => (yaw3D = y)}
      />
      {:else}
        <div class="p-4 text-sm text-fg-muted" role="status">{map3DLoadError || 'Loading 3D map…'}</div>
      {/if}
    </div>
  {/if}
  <div bind:this={host} class="absolute inset-0">
    <canvas
      bind:this={canvas}
      class="h-full w-full touch-none"
      style="cursor:{navigation.goalMode && canGoal ? 'crosshair' : 'grab'}"
      onpointerdown={onPointerDown}
      onpointermove={onPointerMove}
      onpointerup={onPointerUp}
      onpointercancel={onPointerUp}
      onwheel={onWheel}
      oncontextmenu={(e) => e.preventDefault()}
    ></canvas>
  </div>

  {#if !mapStore.ready}
    <div class="pointer-events-none absolute inset-0 grid place-items-center">
      <div class="text-xs text-fg-dim">Waiting for map…</div>
    </div>
  {/if}

  <!-- goal hint -->
  {#if navigation.goalMode && canGoal > 0}
    <div
      class="pointer-events-none absolute left-1/2 top-3 -translate-x-1/2 rounded-[--radius-control] border
             border-accent/20 bg-surface/90 px-3 py-1.5 text-[10px] font-medium text-accent
             shadow-sm"
    >
      <Crosshair class="mr-1 inline h-3 w-3" />
      Click destination for {canGoal} robot{canGoal > 1 ? 's' : ''} · Esc to cancel
    </div>
  {/if}

  <!-- Map layers and registration diagnostics. -->
  <div class="absolute bottom-3 right-20 z-20">
    <button
      title="Map layers"
      class="panel-glow flex h-11 items-center gap-2 rounded-full border border-transparent
             bg-surface/95 px-4 text-[11px] font-semibold text-fg-muted transition-colors
             hover:bg-surface-2 {layersOpen ? 'bg-accent-container text-accent-container-fg' : ''}"
      onclick={() => (layersOpen = !layersOpen)}
    >
      <Layers3 class="h-3.5 w-3.5" />
      Layers
    </button>

    {#if layersOpen}
      <div
        class="panel-glow absolute bottom-14 right-0 w-64 rounded-[--radius-panel] border border-transparent bg-surface/97 p-4
               text-[10px] shadow-[0_16px_40px_-18px_rgb(25_32_42/0.42)]"
      >
        <div class="mb-2 text-[9px] font-semibold uppercase tracking-[0.08em] text-fg-dim">
          Overlays
        </div>
        <button
          class="flex h-9 w-full items-center justify-between rounded-[--radius-control] px-1.5 text-fg-muted hover:bg-surface-2"
          onclick={() => (showGrid = !showGrid)}
        >
          <span class="flex items-center gap-2"><Grid3X3 class="h-3.5 w-3.5" /> Metric grid</span>
          <span class="font-semibold {showGrid ? 'text-accent' : 'text-fg-dim'}">{showGrid ? 'ON' : 'OFF'}</span>
        </button>
        <button
          class="flex h-9 w-full items-center justify-between rounded-[--radius-control] px-1.5 text-fg-muted hover:bg-surface-2"
          onclick={() => (showTrails = !showTrails)}
        >
          <span class="flex items-center gap-2"><Focus class="h-3.5 w-3.5" /> Robot trails</span>
          <span class="font-semibold {showTrails ? 'text-accent' : 'text-fg-dim'}">{showTrails ? 'ON' : 'OFF'}</span>
        </button>
        <button
          class="flex h-9 w-full items-center justify-between rounded-[--radius-control] px-1.5 text-fg-muted hover:bg-surface-2"
          title="Dashed = global planner route; solid = local controller route"
          onclick={() => (showPlans = !showPlans)}
        >
          <span class="flex items-center gap-2"><Route class="h-3.5 w-3.5" /> Global + local paths</span>
          <span class="font-semibold {showPlans ? 'text-accent' : 'text-fg-dim'}">{showPlans ? 'ON' : 'OFF'}</span>
        </button>
        <button
          class="flex h-9 w-full items-center justify-between rounded-[--radius-control] px-1.5 text-fg-muted hover:bg-surface-2"
          onclick={() => (showLabels = !showLabels)}
        >
          <span class="flex items-center gap-2"><Tags class="h-3.5 w-3.5" /> Robot labels</span>
          <span class="font-semibold {showLabels ? 'text-accent' : 'text-fg-dim'}">{showLabels ? 'ON' : 'OFF'}</span>
        </button>
        <button
          class="flex h-9 w-full items-center justify-between rounded-[--radius-control] px-1.5 text-fg-muted hover:bg-surface-2"
          onclick={() => (showSensors = !showSensors)}
        >
          <span class="flex items-center gap-2"><ScanLine class="h-3.5 w-3.5" /> Sensors + actual footprint</span>
          <span class="font-semibold {showSensors ? 'text-accent' : 'text-fg-dim'}">{showSensors ? 'ON' : 'OFF'}</span>
        </button>
        <button
          class="flex h-9 w-full items-center justify-between rounded-[--radius-control] px-1.5 text-fg-muted hover:bg-surface-2"
          title="Robot-side Wi-Fi quality on the selected robot's local map"
          onclick={() => (showNetwork = !showNetwork)}
        >
          <span class="flex items-center gap-2"><Wifi class="h-3.5 w-3.5" /> Network heatmap</span>
          <span class="font-semibold {showNetwork ? 'text-accent' : 'text-fg-dim'}">{showNetwork ? 'ON' : 'OFF'}</span>
        </button>
        <button
          class="flex h-9 w-full items-center justify-between rounded-[--radius-control] px-1.5 text-fg-muted hover:bg-surface-2"
          aria-pressed={show3D}
          onclick={() => {
            setShow3D(!show3D);
          }}
        >
          <span class="flex items-center gap-2"><Box class="h-3.5 w-3.5" /> 3D cloud</span>
          <span class="font-semibold {show3D ? 'text-accent' : 'text-fg-dim'}">{show3D ? 'ON' : 'OFF'}</span>
        </button>
        <button
          class="mt-1 flex h-9 w-full items-center gap-2 rounded-[--radius-control] border-t border-border px-1.5
                 text-fg-muted hover:bg-surface-2"
          onclick={clearTrails}
        >
          <Trash2 class="h-3.5 w-3.5" /> Clear trails
        </button>

        <div class="my-2 border-t border-border"></div>
        <div class="mb-1 text-[9px] font-semibold uppercase tracking-[0.08em] text-fg-dim">
          Map raster
        </div>
        <div class="mb-1 rounded-[--radius-control] bg-surface-2 px-1.5 py-1 text-[9px] text-fg-dim">
          {#if mapStore.globalOptimizedLabel}
            Showing {mapStore.globalOptimizedLabel}
          {:else}
            Waiting for a replica raster
          {/if}
        </div>
        {#if mapStore.unmergedRobots.length}
          <div class="mb-1 rounded-[--radius-control] bg-surface-2 px-1.5 py-1 text-[9px] text-fg-dim">
            Not merged into the fleet map:
            <span class="font-medium text-fg-muted">
              {mapStore.unmergedRobots
                .map(robotDisplayName)
                .join(', ')}
            </span>
          </div>
        {/if}

        {#if !participantMode}
        <ReplicaCatalogueSelector />

        <div class="my-2 border-t border-border"></div>
        <div class="mb-1 text-[9px] font-semibold uppercase tracking-[0.08em] text-fg-dim">
          Map data
        </div>
        <button
          class="flex h-9 w-full items-center gap-2 rounded-[--radius-control] px-1.5 text-fg-muted
                 hover:bg-surface-2 disabled:cursor-not-allowed disabled:opacity-35"
          title={resetRobot
            ? resetRobotBlocked
              ? 'A map reset is already in progress'
              : `Stop and restart ${robotDisplayName(resetRobot.robot_id)} mapping from its current location`
            : 'Select exactly one robot'}
          disabled={resetRobotBlocked}
          onclick={() => resetRobotId && void resetMaps(resetRobotId)}
        >
          <RotateCcw class="h-3.5 w-3.5" />
          {resetPending && resetRobotId ? 'Resetting…' : resetRobotId ? `Reset ${robotDisplayName(resetRobotId)}` : 'Reset selected map'}
        </button>
        <button
          class="flex h-9 w-full items-center gap-2 rounded-[--radius-control] px-1.5 text-danger
                 hover:bg-danger/8 disabled:cursor-not-allowed disabled:opacity-35"
          title={resetAllBlocked ? 'Stop all navigating robots before resetting maps' : 'Reset every accumulated map'}
          disabled={resetAllBlocked}
          onclick={() => void resetMaps()}
        >
          <Trash2 class="h-3.5 w-3.5" /> Reset all maps
        </button>
        {#if resetError}
          <div class="mt-1 rounded-[--radius-control] bg-danger/8 px-1.5 py-1 text-danger">{resetError}</div>
        {/if}
        {/if}

        {#if mapStore.status}
          <div class="my-2 border-t border-border"></div>
          <div class="flex items-center justify-between text-fg-dim">
            <span>Reference frame</span>
            <span class="font-medium text-fg-muted">
              {mapStore.status.reference ? robotDisplayName(mapStore.status.reference) : '—'}
            </span>
          </div>
          {#each registrationEntries as [robotId, item]}
            <div class="mt-1 flex items-start justify-between gap-2 text-fg-dim">
              <span>{robotDisplayName(robotId)}</span>
              <span
                class="max-w-36 text-right font-medium {item.accepted
                  ? 'text-ok'
                  : item.rejection?.startsWith('outside')
                    ? 'text-warn'
                    : 'text-fg-muted'}"
                title={item.accepted && item.misses > 0
                  ? `${item.misses} ambiguous frame(s) since the last accepted match; ` +
                    'still merging on the transform from that match'
                  : (item.rejection ??
                      `score ${item.score} · shared area ${(item.support * 100).toFixed(0)}%` +
                        ` · rival rotation ${(item.yaw_ratio * 100).toFixed(0)}%`)}
              >
                {item.accepted && item.misses > 0
                  ? 'Holding last match'
                  : item.accepted
                    ? `Matched · ${(item.score * 100).toFixed(0)}%`
                    : item.rejection?.startsWith('outside')
                      ? 'Configured prior held'
                      : registrationBlocker(item)}
              </span>
            </div>
          {/each}
        {/if}
      </div>
    {/if}
  </div>

  {#if showNetwork && (mapStore.networkLayers.length > 0 || viewedNetwork)}
    <div
      class="pointer-events-none absolute top-3 left-3 z-20 rounded-[--radius-control] border border-border
             bg-surface/90 px-2.5 py-1.5 text-[9px] text-fg-dim shadow-sm"
    >
      <div class="mb-1 flex items-center justify-between gap-4">
        <span class="font-semibold uppercase tracking-[0.07em]">
          {viewedNetwork?.interface === 'mesh'
            ? 'Mesh quality'
            : viewedNetwork?.interface === 'ping'
              ? 'Network latency'
              : 'Wi-Fi quality'}
        </span>
        <span class="font-mono text-fg-muted">
          {viewedNetwork
            ? `${viewedNetwork.ssid ? viewedNetwork.ssid + ' · ' : ''}${Math.round(viewedNetwork.quality_pct)}% · ${Math.round(viewedNetwork.rssi_dbm)} dBm${
                viewedNetwork.interface === 'mesh' && viewedNetwork.hops != null
                  ? ` · ${viewedNetwork.hops} hop${viewedNetwork.hops === 1 ? '' : 's'}${
                      viewedNetwork.rate_mbps != null ? ` · ${Math.round(viewedNetwork.rate_mbps)} Mbps` : ''
                    }`
                  : viewedNetwork.ping_ms !== undefined
                    ? ' · ' + Math.round(viewedNetwork.ping_ms) + 'ms'
                    : ''
              }`
            : 'history'}
        </span>
      </div>
      <div
        class="h-1.5 w-44 rounded-full"
        style="background:linear-gradient(90deg, rgb(210 48 115), rgb(245 190 60), rgb(31 158 137))"
      ></div>
      <div class="mt-0.5 flex justify-between"><span>Poor</span><span>Fair</span><span>Good</span></div>
    </div>
  {/if}


  <!-- View controls keep the same meaning in 2D and 3D. -->
  <div class="panel-glow absolute bottom-3 right-3 z-20 flex flex-col overflow-hidden rounded-[--radius-panel] border border-transparent bg-surface/95 p-1">
    <button
      title="Follow fleet"
      class="grid h-10 w-10 touch-target place-items-center rounded-[--radius-control]
             transition-colors hover:bg-surface-2
             {follow ? 'bg-accent-container text-accent-container-fg' : 'text-fg-muted'}"
      onclick={toggleFollow}
    >
      <Locate class="h-4 w-4" />
    </button>
    <button
      title="Centre selected robots"
      disabled={fleet.selected.length === 0}
      class="grid h-10 w-10 touch-target place-items-center rounded-[--radius-control] text-fg-muted
             transition-colors hover:bg-surface-2 disabled:opacity-35"
      onclick={centreSelectedForView}
    >
      <Focus class="h-4 w-4" />
    </button>
    <button
      title="Zoom in"
      class="grid h-10 w-10 touch-target place-items-center rounded-[--radius-control] text-fg-muted
             transition-colors hover:bg-surface-2"
      onclick={() => zoomForView(1.25)}
    >
      <Plus class="h-4 w-4" />
    </button>
    <button
      title="Zoom out"
      class="grid h-10 w-10 touch-target place-items-center rounded-[--radius-control] text-fg-muted
             transition-colors hover:bg-surface-2"
      onclick={() => zoomForView(1 / 1.25)}
    >
      <Minus class="h-4 w-4" />
    </button>
    <button
      title="Rotate counter-clockwise 15° (right-drag or Alt+drag on 2D map to rotate freely)"
      class="grid h-10 w-10 touch-target place-items-center rounded-[--radius-control] text-fg-muted transition-colors hover:bg-surface-2"
      onclick={() => rotateBy(-Math.PI / 12)}
    >
      <RotateCcw class="h-4 w-4" />
    </button>
    <button
      title="Rotate clockwise 15° (right-drag or Alt+drag on 2D map to rotate freely)"
      class="grid h-10 w-10 touch-target place-items-center rounded-[--radius-control] text-fg-muted transition-colors hover:bg-surface-2"
      onclick={() => rotateBy(Math.PI / 12)}
    >
      <RotateCw class="h-4 w-4" />
    </button>
    <button
      title={rotatedFromNorth
        ? `Align to North (${Math.round((wrapAngle(-offsetFromNorth) * 180) / Math.PI)}° off)`
        : hasCustomNorth
          ? `Custom North set (${Math.round((northRotation * 180) / Math.PI)}°) — click to reset to map default (0°)`
          : 'Aligned to North (right-drag on 2D map to choose custom North)'}
      class="grid h-10 w-10 touch-target place-items-center rounded-[--radius-control] transition-colors hover:bg-surface-2
             {rotatedFromNorth ? 'text-accent' : 'text-fg-muted'}"
      onclick={resetRotation}
    >
      <Compass
        class="h-4 w-4 transition-transform duration-150"
        style="transform: rotate({-offsetFromNorth * (180 / Math.PI)}deg)"
      />
    </button>
    {#if rotatedFromNorth}
      <button
        title="Set current orientation as North"
        class="grid h-10 w-10 touch-target place-items-center rounded-[--radius-control] bg-accent-container
               text-[11px] font-bold text-accent-container-fg transition-colors hover:opacity-90"
        onclick={setCurrentAsNorth}
      >
        N
      </button>
    {/if}
    <button
      title="Fit fleet"
      class="grid h-10 w-10 touch-target place-items-center rounded-[--radius-control] text-fg-muted transition-colors
             hover:bg-surface-2"
      onclick={fitView}
    >
      <Maximize2 class="h-4 w-4" />
    </button>
  </div>

  {#if !participantMode && (review.selected || review.focused)}
    {@const activeDetectionId = review.selected ?? review.focused}
    {@const activeObj = activeDetectionId
      ? (review.proposalOf(activeDetectionId) ?? review.entityOf(activeDetectionId))
      : null}
    {@const activePos = activeObj ? reviewedObjectPosition(activeObj) : null}
    {@const activeGrid = activePos
      ? mapStore.worldToGrid(activePos.x, activePos.y)
      : null}
    {@const activeScreen = activeGrid ? screenOf(activeGrid.gx, activeGrid.gy) : null}

    {#if activeObj && activeObj.image && activeScreen && activeScreen.sx >= -50 && activeScreen.sx <= (host?.clientWidth ?? 0) + 50 && activeScreen.sy >= -50 && activeScreen.sy <= (host?.clientHeight ?? 0) + 50}
      <div
        class="pointer-events-none absolute z-25 flex -translate-x-1/2 -translate-y-full
               flex-col items-center pb-3.5"
        style="left: {activeScreen.sx}px; top: {activeScreen.sy}px;"
      >
        <div
          class="flex flex-col items-center overflow-hidden rounded-xl border border-border/80
                 bg-surface/95 p-1.5 shadow-2xl"
        >
          <img
            src={activeObj.image}
            alt="{detectionCatalog.labelOf(activeObj.class)} detection crop"
            class="h-32 w-32 rounded-lg object-cover shadow-sm"
          />
          <div class="mt-1 flex w-full items-center justify-between px-1 text-[9px] font-semibold text-fg">
            <span>{detectionCatalog.labelOf(activeObj.class)}</span>
            <span class="font-normal text-fg-dim">
              {`${Math.round(activeObj.best_score * 100)}%`}
            </span>
          </div>
        </div>
        <div class="-mt-1 h-2 w-2 rotate-45 border-b border-r border-border/80 bg-surface shadow-sm"></div>
      </div>
    {/if}
  {/if}

  <!-- cursor readout -->
  <div
    class="pointer-events-none absolute bottom-3 left-3 z-20 flex items-center gap-2 rounded-[--radius-control]
           border border-transparent bg-surface/92 px-3 py-1.5 text-[10px] tabular text-fg-dim
           shadow-[0_2px_8px_-5px_rgb(25_32_42/0.35)]"
  >
    <span>{cursorWorld ? `${cursorWorld.x.toFixed(1)}, ${cursorWorld.y.toFixed(1)} m` : 'Move cursor to inspect'}</span>
    {#if rotatedFromNorth || hasCustomNorth}
      <span class="h-3 w-px bg-border"></span>
      <span>{rotatedFromNorth ? `${Math.round((wrapAngle(-offsetFromNorth) * 180) / Math.PI)}°` : 'N'}</span>
    {/if}
    {#if mapStore.info}
      <span class="h-3 w-px bg-border"></span>
      <span>Grid: {metricGridSpacing(mapStore.info, view)} m</span>
      {#if mapStore.seq >= 0}
        <span class="h-3 w-px bg-border"></span>
        <span>rev {mapStore.seq}</span>
      {/if}
      {#if notOnRaster.length}
        <span class="h-3 w-px bg-border"></span>
        <span class="text-warn">Not on this raster: {notOnRaster.join(', ')}</span>
      {/if}
    {/if}
  </div>
</div>
