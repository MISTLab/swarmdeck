# Exploration v2 Ground Local/Global Split Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Implement §4, the ground components of §3, and phase 1a of §10: rolling-map MGG planning with continuously spliced Nav2 execution.

**Architecture:** ROS-free map, certification, path and planning units in `mgg_core`/`mgg_map_octomap`, driven by a new local-planner process whose ROS-free core is shared with its replay runner. Today's global graph becomes temporary guidance. Adapters own session-fenced splicing and the final velocity fence. Phase 0 owns the telemetry envelope, recorder, exporter, scorer and replay protocol (C4/C5); this plan owns its producers, recorder-topic rows and `mgg_local_replay`.

**Tech Stack:** C++17/Eigen/ament/gtest; ROS2 Jazzy (sim), Nav2 Humble (hardware); Python/pytest/black; Nav2 MPPI.

**Spec:** `docs/superpowers/specs/2026-10-03-exploration-architecture-design.md`. Binding cross-plan contracts: `docs/superpowers/plans/2026-10-03-exploration-v2-cross-plan-contracts.md` (C1–C7 as amended by C1a–C10).

## Ground local policy amendment — 2026-10-05

The operator requested a simple rolling grid with Dijkstra toward a global
navigation target. This replaces P1a's local gain selection, turn-aware
multi-destination search and preferred-length candidate ranking. The rolling
map, ground layer, certification cache, execution lineage and braking fence stay.

1. Global guidance supplies the target. For a target outside the window, use
   the last nontrivial coarse-route waypoint inside it when available; otherwise
   use the distant target directly. Without a target or useful route, return `blocked` with
   `waiting for global target`, never local or fleet exhaustion.
2. Build the world-aligned 0.4 m local lattice on the rolling map. A locally
   observed exact endpoint may join it so final arrival does not depend on
   lattice spacing. Unknown or disconnected target ground does not prevent
   partial progress on other observed ground.
3. Run one Dijkstra search from the current pose, or the retained commitment's
   end. Rank reachable cells by XY distance to the aim, then Dijkstra path cost,
   then vertex id. Endpoint progress toward that aim is required; individual
   edges may move away while going around obstacles. One narrow exception:
   if both the root and nearby aim lack observed support inside the standing
   disk, the virtual root may depart to the closest certified observed grid
   endpoint even when farther from the aim. An observed root (including a
   retained commitment endpoint) must again make progress. All certification
   and arrival checks still apply; no exception for a distant blocked goal.
4. Reconstruct each candidate's shortest path in rank order. Keep turn,
   footprint, terrain, no-go, standing-arrival and braking checks. Reject unsafe
   paths; do not run a second heading-state search. Resample checked edges for
   the controller; do not run shortcut searches. This conservative policy can
   decline a destination whose longer turn-compliant route exists.
5. Publish the first certified useful path, capped at 10 m, without a 6 m
   preference. Nonterminal paths must cover one commitment; terminal paths can
   be shorter. Only proximity to the original goal on observed local ground
   sets `reaches_goal`. A closest local endpoint is partial progress.

**Bounded stopped recovery — 2026-10-07:** New Dijkstra edges must not cross or retrace the retained, untravelled prefix; departure from its endpoint remains allowed, including repeated endpoint samples. Normal cycles retain the single-search policy above. If no certified extension succeeds, at least one edge was excluded by this prefix constraint, the search completed, no ground work is pending, and measured speed is below 0.05 m/s, the planner may retry the same search once from the actual pose. The retry uses the original absolute deadline and sequence identity, publishes BREAK, and rechecks all ordinary certificates. It has no retained prefix, so it cannot trigger another retry. Moving commitments remain intact. A prefix-constrained failure alone is not terminal reachability evidence in P2. This bounded exception replaces an otherwise persistent stopped dead end without a new planner or persistent retry state. Common commit `95acfac` passes 1,398 native tests; the combined P2 snapshot passes 1,530, with no errors/failures and four skips in each gate. Straight and bent corridor regressions fail before the recovery change. These are implementation gates, not exploration acceptance.

The global planner still owns exploration targets and completion. A current-session, sequence-validated COMPLETE stops and fences local execution; the adapter no longer waits for local-exhaustion cycles. Coordinated robots retain the `locally_exhausted` report so fleet completion remains separate. Replacing its
legacy frontier discovery and tour remains phase 2. Ground local telemetry no
longer populates gain-viewpoint counters. Map, identity and execution wire
contracts are unchanged. The drone selector is unaffected.

Validation must cover distant targets without a route, blocked/unknown goals,
no movement without guidance, safe partial progress, no-progress refusal,
route guidance that initially moves away from the final goal, final arrival,
cancellation, and retained-prefix/safety regressions. Report path length as a
diagnostic; a median of 6 m is no longer an acceptance threshold. Keep the other
motion, safety, route-success and Orin acceptance gates.

### Implementation and validation — 2026-10-05

Implemented in the P1a worktrees based on MGG `7376f5c` and SwarmDeck
`5adb4de7`. The planner simplification is committed locally as `e944394`; image pins are unchanged.
The original implementation failed three of the four initial policy regressions
(distant target without a route, closest progress before a wall, and waiting
without local gain selection). The final MGG gate, including the additional
cost-tie and certified obstacle-progress regressions, reports **1,254 tests,
0 errors, 0 failures, 4 skipped**:

```bash
flock /tmp/bb-mgg-gate.lock bash \
  /home/beltrame/Projects/swarmdeck-lanes/_lanes/benchbot/bb-run.sh \
  /home/beltrame/Projects/swarmdeck-lanes/mgg-ev2-p1a off test
```

That gate covers the initial local-policy commit only. Subsequent integration
adds global target fallback, current-session global completion, optional local
depth observations and an acceptance-evidence checker. The diagnostic smoke
`p1a-simple-smoke-20261005` exposed target starvation and simulation-clock
freshness issues; it is not acceptance evidence. The combined native gate reports **1,261 tests, zero failures, four skipped**;
the integrated Python gate reports **303 passed**. Integration is committed
locally as MGG `b2a6730`, SwarmDeck runtime `26151fa1` and acceptance tools
`5e196b92`. The isolated Botman Orin baseline replay completed (details below). Image pins remain unchanged;
legacy removal and hardware motion qualification are still pending.
The obstacle regression intentionally records the conservative turn limitation:
a safe path can pass the obstacle while remaining a partial route to the goal.

The follow-up `p1a-integrated-smoke-20261005` used drift odometry and the local
image `swarmdeck-mgg:p1a-integrated` (image SHA `b739a9340275`). It completed
132 simulated seconds in 135 wall seconds. Ground travel was approximately
2.19/0/2.70/0 m; all 216 offered paths were accepted, with no stale-pose
refusals and no recorded tilt trips. Local-cycle p95 was 60.25 ms for
robot 0 and 67.89 ms for robot 2 (host diagnostics, not Orin qualification).
Robot 1 received short-frontier targets
but found no improving reachable grid point; robot 3 had a bounded incomplete
search before retry. Its depth input was live (337 accepted images recorded
for robot 1). This short diagnostic does **not** pass fleet acceptance.
The simulation adapter now uses ROS time for pose age and motion inactivity,
while transport and hardware clocks remain monotonic. Global completion is
validated by session and sequence before cancelling local execution.

Remaining usability issue: robot 1 repeatedly receives a target 0.566 m away
inside the camera blind region, while the nearest inspected depth return is
1.05 m forward. Improving endpoint distance excludes that observed ground.
Track global target usefulness under P2; it is not a new P1a redesign task.
Do not waive local certification or the progress test merely because the moving
standing disk covers the root. The evidence checker is implemented, but three full
trials, native Orin qualification, controller/braking measurements, merged
image pins and acceptance-gated legacy removal remain outstanding.

### Botman diagnostic and blind-start correction

The isolated AGX Orin replay of `b2a6730` completed 85 cycles in one historical
90-second slice with clouds reduced from 10 Hz to 2 Hz, no depth, one repetition,
a two-core container limit and the existing robot stack running. Median was
221.46 ms, p95 **359.48 ms**, maximum 363.40 ms; only 21/85 checks completed.
There were no runner failures, but 19 historical feedback entries could not be
reproduced. This exceeds the 300 ms target and **does not qualify**. Evidence is
in `_lanes/p1a-orin-20261005/diagnostic-summary.json` and its companion raw files;
Botman's isolated copy is `/ssd/p1a-offline-bench-20261005`. No robot motion,
controller, power mode or live stack configuration was changed.

Commit `2bc5d36` narrowly addresses the blind-start geometry described above:
both root and nearby aim must lack observed support inside the standing disk;
then only observed, certified endpoints may be considered farther from the aim.
The regression failed before the change and passes afterward, including
observed roots, retained commitment, support withdrawal and occupied endpoints.
The full gate reports **1,262 tests, zero failures, four skipped**. The Orin
measurement predates this correction. In repeat smoke
`p1a-supported-start-smoke-20261005`, robot 1's first target cycle found 166
candidates and certified a 2.4 m departure; it began moving instead of remaining
stationary. By simulation time 183 s, ground travel was approximately 5.78/3.42/3.02/0 m,
but net displacement only 0.65/0.74/0.59/0 m. Robot 3 waited for global
guidance in all 40 recorded local cycles. The departure deadlock is improved;
target usefulness and oscillation remain, so this is not sustained acceptance.

Performance follow-up: default core allowance is 300 ms plus two 20 ms ground
rechecks; replay also includes accumulated input-callback time. The phase split
is not measured, so attributing the full 359 ms to any one phase would be
speculation. Profile callback/map work, ground rechecks, lattice construction
and Dijkstra/certification separately. Moving-but-incomplete cycles also hit
the 170 ms lattice cap; reducing the total timeout alone is not a speed fix.

### Scope correction and profiling — 2026-10-06

P1a remains the local rolling-map planner and its execution boundary. P2 owns
replacement of legacy global frontier selection and tour guidance. The operator
requested local profiling before further optimization: the 300 ms gate is not
a desired local-planner latency. Separate input/map callbacks, ground rechecks,
lattice construction, Dijkstra and certification rather than reporting their
sum as Dijkstra time. Global exploration search is outside this local replay.

The operator explicitly authorized teardown of Botman's running stack for this
measurement. All 16 SwarmDeck containers were stopped and removed; data volumes
were retained. CPU governor and power mode are unchanged. Repeat the historical
baseline without a CPU quota, then profile the current local implementation on
the same input. These short reduced-rate recordings diagnose bottlenecks; they
do not replace full-rate qualification.

The first profile of `e96f374` measured 255 cycles across three identical
recorded-input replays. Mean measured cycle time was 220.86 ms and p95
348.37 ms. Mean exclusive costs were: lattice construction/goal linking
117.71 ms (53.29%), input callbacks 73.95 ms (33.48%), certification 12.71 ms
(5.75%), in-plan ground repair 11.29 ms (5.11%), other plan work 5.06 ms
(2.29%), and Dijkstra 0.136 ms (0.06%). Dijkstra p95 was 0.258 ms; core plan
p95 was 227.49 ms. Stage percentiles are independent, not additive. Only
75/255 cycles completed all checks; do not use completed-only timings to claim
qualification. Mean graph size was 149 vertices and 375 edges.

This identifies repeated lattice construction and input/map work as the P1a
optimization targets, not Dijkstra and not P2 global exploration. First reduce
reconstruction/revalidation of unchanged local geometry; separately break down
input callbacks before optimizing their map/ground/retained-path work. The
callback bucket is not yet split by input kind. Keep safety certification and
budgets unchanged while establishing these costs. The instrumentation gate
passed 1,263 native tests with zero failures and four skipped.

Raw evidence and source/host metadata are preserved under
`_lanes/p1a-profile-20261006/`, with the instrumented results in
`profile-20261006/summary.json`. Runs had no CPU quota or throttling, and no
running stack containers. Inputs remain the historical 90-second, 2 Hz lidar
slice without depth, so these measurements identify bottlenecks rather than
qualifying production input rates. The reset supervisor remained running because
administrator authentication was unavailable; its residual load is recorded.

## Global Constraints

- “a rolling window of about 16 × 16 m, centred on the robot, in its odometry frame. Cells that scroll out of the window are forgotten.”
- “Admission bits on an invalidated result are withdrawn immediately.” Nothing withdrawn is usable before re-check.
- Run every 0.5–1 s and when the commitment becomes invalid. Output the closest certified progress, at most 10 m and at least one commitment unless terminal; commitment is about 1.5–2 s of driving.
- Use one Dijkstra search with `PathTurnCheck`, certified native-spacing step/grade and body checks. Failed or bounded search never proves physical unreachability.
- Reverse only without turning room, along own recent track, bounded to three robot lengths.
- “Commitment never overrides safety.” No endpoint reservations, peer discs, third-party planner code, Nav2 planner/BT/recovery servers, or unrelated refactoring.
- `exploration_architecture: v2 | legacy`, default legacy until acceptance; ground-only in 1a (C3). Delete replaced ground legacy only after acceptance.
- Acceptance: three 15-minute 5-robot SubT runs without teleop; no-path ≤5%, >10 m route success ≥80%, ≤2 stops/100 m, zero planner-caused tilt trips; Orin p95 ≤300 ms.
- Pending map work blocks only done/exhaustion and candidates whose own dependency regions are pending (C10).
- `adapters` stays a namespace package: never add `adapters/__init__.py` (C7a).
- Planning is read-only in all repositories; write only this lane. Execution/hardware commands below require later authorization.
- Lane workers use separate worktrees, TDD, explicit-path commits and cross-family review per task.

## Review Focus

1. Sustained moving-obstacle churn must not starve an unchanged safe corridor: Task 5 `MovingChurnRecoversWithinOneCycle`.
2. Grazing lidar flicker must not continually withdraw static admissions: Task 1 `StableScanAndSingleContraryRay`.
3. Odometry jumps must clear ground admissions, not only voxels: Task 5 `ResetClearsGroundAndMovesOrigin`.
4. Stop/teleop racing splice acceptance must never emit stale velocity: Task 9 `test_late_acceptance_cannot_reopen_relay`.
5. Planner restart and delayed old-session output must not corrupt current execution: Task 8 `test_restart_and_session_fences`.

---

## Ownership, ordering and verification conventions

Roots: **S**=`/home/beltrame/Projects/swarmdeck-lanes/drone-scout` at `2c12b654199c03cec9569d2305cb06679272f050`; **M**=`/home/beltrame/Projects/swarmdeck-lanes/mgg-integ2` at `9494a98c4e47bd341bb9859ab2d604c415aba1b8`; **E**=`/home/beltrame/Projects/swarmdeck-lanes/ego-ops` at `d4d31d858da71a7c69eca506858c3aa5582160ab` (unchanged).

`core(X)` expands to M `ros2/src/mgg_core/include/mgg_core/X.h`, `src/X.cpp`, `test/test_X.cpp`; `map(X)` and `ros(X)` expand identically under `mgg_map_octomap` and `mgg_ros`. A task creating such a unit modifies that package's `CMakeLists.txt` to build, install and register its test. `adapter(X)` expands to S `adapters/X.py`, `adapters/test/test_X.py`. All types live in namespace `mgg`.

Contract ownership in this plan: C1/C1a Task 1; C2/C2a Tasks 4–5; C3 Tasks 6–7; C4a/C4b Task 11; C5 Task 12; C5a Task 5; C6/C6a Tasks 5, 8, 10; C7/C7a Tasks 7, 13; C8 Tasks 7, 13; C10 Task 4. `planner_node.cpp` (7654 lines) receives wiring and branch guards only.

Ordering: MGG Tasks 1–6 first. Task 7 needs Tasks 5–6 committed on the MGG lane branch (temporary pin). SwarmDeck Tasks 8–10 may use contract fakes. Task 11 needs p0 Tasks 6a/6b/7; Task 12 needs p0 Task 8; Task 13 needs everything merged.

Define once, in the worker worktree:
```bash
export PYTHONPATH="$PWD/server:$PWD/adapters:$PWD"
PY=/home/beltrame/Projects/swarmdeck/server/.venv/bin/python
BB=/home/beltrame/Projects/swarmdeck-lanes/_lanes/benchbot/bb-run.sh
mtest() { flock /tmp/bb-mgg-gate.lock bash "$BB" "$PWD" off quick "$@"; }
mfull() { flock /tmp/bb-mgg-gate.lock bash "$BB" "$PWD" off test; }
sfull() {
  "$PY" -m pytest -q && "$PY" -m pytest -q tests/deployment autonomy/tests &&
  "$PY" -m pytest -q -W error::pytest.PytestUnhandledThreadExceptionWarning adapters/test &&
  black --check . && (cd ui && node -e 'if(process.versions.node.split(".")[0]!=="22")process.exit(1)' && npm test && npm run check)
}
```
EGO is unchanged. If an approved follow-up changes it, its gate from E root is:
```bash
docker run --rm --network none --tmpfs /work:exec -v "$PWD:/src:ro" swarmdeck-drone-deps:jazzy bash -lc 'source /opt/ros/jazzy/setup.bash; cd /work; MAKEFLAGS=-j3 colcon build --base-paths /src/src --parallel-workers 1 --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON && source install/setup.bash && colcon test --parallel-workers 1 --event-handlers console_direct- && colcon test-result --verbose'
```
Red must fail the new assertion (missing symbols are initial red only); green means exit 0 with no failed or skipped required tests. Commit steps: review the Files diff, stage only the expanded explicit paths, run the quoted commit. Never `git add -A` (`ui/node_modules` is untracked).

### Task 1: Shared rolling voxels and dirty regions (C1, C1a)

**Files:** Create `core(dirty_region)`, `map(rolling_voxel_map)`, M `ros2/src/mgg_map_octomap/test/synthetic_scan.h` (test ray-cast scene builder).

**Interfaces (Produces, C1a verbatim):**
- `dirty_region.h`: `struct VoxelKey{int32_t x, y, z;}` with `operator==` and `VoxelKeyHash`; `keyOf(const Eigen::Vector3d&, double resolution)->VoxelKey` and `centerOf(const VoxelKey&, double resolution)->Eigen::Vector3d` (world-anchored `floor(p/res)`, so keys survive scrolling and `MapInterface`-only consumers can use them with `getResolution()`); `struct MapChange{uint64_t revision = 0; std::vector<Eigen::AlignedBox3d> boxes; bool everything = false;}`; `dirtyRegions(const MapChange&, double halo_m)->std::vector<Eigen::AlignedBox3d>`; `changeReaches(const MapChange&, const Eigen::AlignedBox3d&)->bool` (inclusive).
- `rolling_voxel_map.h`: `struct RollingWindowParams{Eigen::Vector3d window_size_m{16, 16, 6}; bool follow_vertical = false; double resolution = 0.2;}`. `class RollingVoxelMap : public MapInterface`, `explicit RollingVoxelMap(const RollingWindowParams&)`; implements all of `MapInterface`, outside-window status `kUnknown`. `insertScan(const std::vector<Eigen::Vector3d>& points, const Eigen::Vector3d& origin, const Eigen::Vector3d& robot)->MapChange` recenters on `robot` first; its change includes evicted and entering slabs. `recenter(const Eigen::Vector3d&)->MapChange` (same slabs), `reset(const Eigen::Vector3d&)->MapChange` (`everything=true`), `window() const->Eigen::AlignedBox3d` (inclusive bounds), `revision() const->uint64_t`, `keyOf(const Eigen::Vector3d&) const->VoxelKey`, `centerOf(const VoxelKey&) const->Eigen::Vector3d`. Ground z fixed until reset; `follow_vertical` follows. No per-consumer cursors.

- [ ] **Step 1 — tests:**

| Test | Assertions |
|---|---|
| `RollingVoxelMap.RollAndForget` | `EXPECT_EQ(map.getVoxelStatus(evicted), VoxelStatus::kUnknown); EXPECT_FALSE(change.boxes.empty());` |
| `RollingVoxelMap.EnteringSlabAndInclusiveBounds` | after a 1 m x scan-recenter: `EXPECT_TRUE(changeReaches(change, entering_slab)); EXPECT_TRUE(changeReaches(change, evicted_slab)); EXPECT_EQ(map.getVoxelStatus(on_max_bound), VoxelStatus::kFree);` |
| `RollingVoxelMap.StableKeys` | `EXPECT_EQ(map.keyOf(p), key_before_scroll); EXPECT_TRUE(map.centerOf(key_before_scroll).isApprox(keyOf_center));` |
| `RollingVoxelMap.VerticalPolicyAndHalo` | `EXPECT_EQ(ground.window().min().z(), old_z); EXPECT_NEAR(drone.window().center().z(), 4, 0.2); EXPECT_TRUE(dirtyRegions(change, 0.2)[0].contains(neighbour));` |
| `RollingVoxelMap.StableScanAndSingleContraryRay` | `EXPECT_EQ(repeated.revision, before); EXPECT_TRUE(repeated.boxes.empty()); EXPECT_EQ(after_one_miss, VoxelStatus::kOccupied);` |
| `DirtyRegion.TouchAndOutside` | 0.2 m cube centred boundary+0.1 m touches, boundary+0.2 m does not: `EXPECT_TRUE(changeReaches(touch, dep)); EXPECT_FALSE(changeReaches(outside, dep));` |

- [ ] **Step 2 — red:** `mtest mgg_map_octomap test_rolling_voxel_map 'RollingVoxelMap.*'; mtest mgg_core test_dirty_region 'DirtyRegion.*'`.
- [ ] **Step 3 — implement:** Dense ring buffer; hit/miss .7/.4, clamp .12/.97, occupied threshold .5, max range 20 m; origin-to-point ray carving with the existing `voxel_walk.h`. Revisions change only on ternary changes and evictions/entries. Build the library and test unconditionally.
- [ ] **Step 4 — green:** Repeat Step 2; `git diff -- ros2/src/mgg_map_octomap/CMakeLists.txt` shows the target outside the conditionals; `mfull`.
- [ ] **Step 5 — commit:** `git commit -m "MGG: shared rolling voxels and dirty regions"`.

### Task 2: Certified ground layer lifecycle

**Files:** Create `core(ground_layer)`; reuse `mgg_core/test/terrain_fixture.h`.

**Interfaces:** Consumes Task 1 `MapChange` and existing `GroundProjection`. Produces `GroundLayer(const MapInterface& map, const PlanningParams& planning, const RobotParams& robot)`; `reset(const Eigen::Vector3d& robot, double ground_z)->void`; `recenter(const Eigen::Vector3d& robot, double ground_z)->void`; `withdraw(const MapChange&)->void`; `recheck(std::chrono::steady_clock::time_point deadline)->void`; `pendingCount() const->int`; `pending(const Eigen::AlignedBox3d&) const->bool`; `verdict(const Eigen::Vector2d&) const->GroundVerdict`; `occupancy() const->std::vector<int8_t>`; `origin() const->Eigen::Vector2d`. `enum class GroundVerdict {kUnknown, kPending, kAdmitted, kRefusedStepGrade, kRefusedOverhang}`. Grid resolution/width follow the map. No `RollingVoxelMap` include (C1a).

- [ ] **Step 1 — tests:** `GroundLayer.CertifiedTerrainMapping`: `EXPECT_EQ(flat, 0); EXPECT_EQ(ramp16deg, 0); EXPECT_EQ(step030_max015, 100); EXPECT_EQ(ceiling030, 100); EXPECT_EQ(unseen, -1);`. `GroundLayer.ResetAndScrollWithdraw`: `EXPECT_NE(origin_after, origin_before); EXPECT_EQ(stale_admission, -1); EXPECT_GT(layer.pendingCount(), 0);`. `GroundLayer.DeadlineNeverExportsPendingFree`: after an expired recheck `EXPECT_EQ(pending, -1); EXPECT_EQ(refused, 100);`.
- [ ] **Step 2 — red:** `mtest mgg_core test_ground_layer 'GroundLayer.*'`.
- [ ] **Step 3 — implement:** Seed from the robot's driving anchor minus `max_ground_height`, projected onto observed ground; a failed seed stays unknown. Flood adjacent columns with `projectSample`; `groundStepsAdmissible` in eight directions at native spacing; body-band boxes for overhangs. Refusals stay lethal during recheck; admissions become pending immediately. Nearest-first budgeted rechecks. A column's dependency covers its flood-parent ground rays; withdrawing a parent withdraws descendants.
- [ ] **Step 4 — green:** Repeat Step 2; `mfull`.
- [ ] **Step 5 — commit:** `git commit -m "MGG: certified rolling ground layer"`.

### Task 3: Dependency-complete certification cache

**Files:** Create `core(certification_cache)`; Modify M `ros2/src/mgg_core/include/mgg_core/graph_expansion.h`, `include/mgg_core/grid_graph.h`, `src/grid_graph.cpp`, `test/test_grid_graph.cpp`.

**Interfaces:** Produces `struct DependencyHalos`; `dependencyHalos(const RobotParams&, const PlanningParams&, double resolution, double max_projection_length)->DependencyHalos`; `edgeDependency(const Eigen::Vector3d& a, const Eigen::Vector3d& b, const DependencyHalos&)`, `turnRoomDependency(const Eigen::Vector3d&, const DependencyHalos&)`, `slopeDependency(const Eigen::Vector3d&, const DependencyHalos&)`, each `->Eigen::AlignedBox3d`. `CertificationCache(const DependencyHalos&)`: `edges()->EdgeVerdictCache&`, `turnRoom(TurnRoomFn)->TurnRoomFn`, `slope(SlopeFn)->SlopeFn`, `withdraw(const MapChange&)->void`, `flushAll()->void`. Adds `EdgeVerdictCache::eraseIf(std::function<bool(const Key&)>)->size_t`, `clear()->void`, and `GridGraphParams::world_aligned = false` (v2 sets true).

Halos: edge XY = half planning-box diagonal + `(kGroundBridgeCells+1)*resolution`, below = projection length, above = body height + resolution. Turn XY = turning radius + resolution, below = max(projection length, 2·max_ground_height) + resolution, above = body height + resolution. Slope XY = max(robot length, width) + resolution, below = projection length + resolution, above = resolution. Cached slope uses `groundSlope(..., nullptr)`. Standing/no-go changes flush.

- [ ] **Step 1 — tests:** `CertificationCache.FloorBelowPoseWithdrawsSlope`: `EXPECT_EQ(calls_after_floor_change, 2); EXPECT_FALSE(old_admission_available);`. `CertificationCache.HaloNotOnlyCells`: `EXPECT_EQ(cache.edges().size(), 0u);`. `CertificationCache.WarmEqualsCold`: over 20 seeded terrain edits `EXPECT_EQ(warm_edges, cold_edges);`. `GridGraph.WorldAlignedOverlap`: roots .13 m apart, `EXPECT_EQ(overlap_a, overlap_b);`.
- [ ] **Step 2 — red:** `mtest mgg_core test_certification_cache 'CertificationCache.*'; mtest mgg_core test_grid_graph 'GridGraph.WorldAlignedOverlap'`.
- [ ] **Step 3 — implement:** Erase reached entries immediately; recompute only within the planning budget. World-aligned non-root lattice centres repeat across poses; the root stays exact; legacy default unchanged.
- [ ] **Step 4 — green:** Repeat Step 2; `mfull`.
- [ ] **Step 5 — commit:** `git commit -m "MGG: dependency-complete local certification cache"`.

### Task 4: Path, receding search and bounded reverse (C2, C10)

**Policy updated by the 2026-10-05 amendment above.** Local gain, turn-state routing and preferred-length requirements are removed.

**Files:** Create `core(local_path)`, `core(local_planner)`, `core(recent_track)`, M `ros2/src/mgg_core/include/mgg_core/local_planner_status.h`.

**Interfaces:** C2: `enum class LocalStatus {kMoving, kWaitingForMap, kNoLocalTarget, kBlocked}` only in `local_planner_status.h`. `enum class LocalPathKind {kStart, kExtend, kBreak}`; `LocalPathPlan` = Task 5 path wire fields plus edge dependency boxes. Produces `committedPrefix(const LocalPathPlan&, double progress_m, double length_m)->LocalPathPlan`; `splicePath(const LocalPathPlan& prefix, const LocalPathPlan& extension)->LocalPathPlan`; `LocalPlanner(const MapInterface&, const GroundLayer&, CertificationCache&, const PlanningParams&, const RobotParams&, const SensorParams&)` with `plan(const LocalPlanInputs&, const MapChange&)->LocalPlanResult` and `pathStillCertified(const LocalPathPlan&, double progress_m)->bool`; `RecentTrack::add(const StateVec&)`, `backFrom(const StateVec&, double max_m)->std::vector<StateVec>`. `LocalPlanInputs`: pose, speed, session_id, request_id, map revision, executing path and progress, invalid flag, target and coarse route, goal tolerance, no-go zones, braking bounds. `LocalPlanResult`: `std::optional<LocalPathPlan> path`, `LocalStatus status`, `std::string reason`, `bool checks_complete`, `double cycle_ms`.

- [ ] **Step 1 — tests:**

| Test | Assertions |
|---|---|
| `LocalPlanner.CorridorAndSplice` | `EXPECT_GE(length, 6); EXPECT_LE(length, 10); EXPECT_EQ(prefix, old_remaining_prefix); EXPECT_EQ(extension.front(), prefix.back());` |
| `LocalPlanner.StatusCompleteness` | `EXPECT_EQ(all_pending, kWaitingForMap); EXPECT_EQ(no_guidance, kBlocked); EXPECT_FALSE(no_guidance.checks_complete); EXPECT_FALSE(reason.empty());` |
| `LocalPlanner.DijkstraDistantTargetNeedsNoRouteOrGainSensor` | nearest certified progress toward an out-of-window goal; not terminal; no gain scoring |
| `LocalPlanner.DijkstraStopsAtClosestReachableCellBeforeWall` | stop on observed ground before the wall; repeated planning at that endpoint yields no false arrival or sideways motion |
| `LocalPlanner.DijkstraUsesGlobalRouteToGoAwayFromFinalGoal` | route waypoint may direct motion away from the final destination |
| `LocalPlanner.DijkstraEqualTargetDistancePrefersShorterPath` | equally close grid cells are ranked by Dijkstra cost |
| `LocalPlanner.DijkstraMakesCertifiedProgressAroundObstacle` | certified progress past an obstacle; a refused shortest-path turn does not produce false arrival |
| `LocalPlanner.PendingElsewhereStillMoves` (C10) | unobservable pending region plus a valid candidate elsewhere: `ASSERT_TRUE(result.path); EXPECT_EQ(result.status, kMoving);` |
| `LocalPlanner.CertificationNotFallback` | `EXPECT_FALSE(sharp_fallback.path); EXPECT_FALSE(no_go.path); EXPECT_FALSE(window_boundary_only.path);` |
| `LocalPlanner.FinalNotIntermediateGoal` | `EXPECT_TRUE(short_terminal.reaches_goal); EXPECT_FALSE(window_exit.reaches_goal); EXPECT_TRUE(at_tolerance.reaches_goal); EXPECT_FALSE(beyond_tolerance.reaches_goal);` |
| `RecentTrack.ReverseBoundAndPermission` | `EXPECT_LE(reverse_length, 3*robot_length); EXPECT_LE(track_distance, 0.05); EXPECT_FALSE(can_turn.reverse); EXPECT_FALSE(disallowed.reverse);` |
| `LocalPath.BrakingCouplesCommitment` | `EXPECT_GE(commit_m, v*v/(2*a) + v*(tau + planning_latency) + margin); EXPECT_GE(commit_m, 1.5*v);` |

- [ ] **Step 2 — red:** `mtest mgg_core test_local_planner 'LocalPlanner.*'; mtest mgg_core test_recent_track 'RecentTrack.*'; mtest mgg_core test_local_path 'LocalPath.*'`.
- [ ] **Step 3 — implement:** Period .5 s, search budget .3 s, world-aligned lattice .4 m, resampling .25 m. Use `buildGridGraph`, one `GraphManager::findShortestPaths` Dijkstra call, then rank reached cells by target distance, path cost and vertex id. Use a useful in-window coarse-route waypoint for a distant goal, otherwise the target itself. Connect an observed exact endpoint when possible. Without a target or useful route, wait for guidance. Reconstruct shortest paths in rank order and check turns, terrain, footprint, no-go zones, pending dependencies and standing arrival. Resample without shortcut searches; revalidate the concatenated retained commitment and extension. Publish the first certified path covering one commitment (shorter terminal paths allowed), capped at 10 m. No gain or preferred-length ranking. Reverse only without turning room, along recent track to the first refuge within three robot lengths. Preserve braking speed caps, original-goal arrival semantics, and BREAK for an invalid prefix.
- [ ] **Step 4 — green:** Repeat Step 2; `mfull`.
- [ ] **Step 5 — commit:** `git commit -m "MGG: certified receding local paths and short reverse"`.

### Task 5: Wire contracts, scan input and local node (C2a, C5a, C6a)

**Files:** Create `ros(local_planning_core)`, `ros(local_path_conversions)`, `ros(scan_input)`, `ros(local_planner_node)`, M `ros2/src/mgg_ros/src/local_planner_main.cpp`; create M `ros2/src/mgg_msgs/msg/{LocalPath,LocalPathFeedback,LocalPathInvalidation,LocalPlannerStatus,GlobalGuidance}.msg`, `srv/SetLocalPlannerMode.srv`; Modify `mgg_msgs/CMakeLists.txt`.

**Interfaces:**
- `LocalPlannerStatus` (C2a): `string status` with constants `MOVING="moving"`, `WAITING_FOR_MAP="waiting_for_map"`, `NO_LOCAL_TARGET="no_local_target"`, `BLOCKED="blocked"`; `string reason`, `uint64 map_revision`, `string session_id`, `string request_id`, `builtin_interfaces/Time stamp`; optional extra `uint64 guidance_sequence_id` (consumers must not require it).
- `SetLocalPlannerMode`: request `string session_id`, `string request_id`, `uint8 mode` (IDLE=0, EXPLORE=1, FOLLOW_ROUTE=2), `geometry_msgs/Point goal`, `float64 tolerance_m`, `geometry_msgs/Point[] route`; response `bool accepted`, `string reason`, `uint64 epoch`.
- `LocalPath`: Header, `string session_id`, `string request_id`, `uint64 epoch, sequence_id, extends_sequence_id, map_revision, guidance_sequence_id`, `uint8 kind` (START=0, EXTEND=1, BREAK=2), `uint32 prefix_length`, `float64 commit_length_m`, `geometry_msgs/Pose[] poses`, `bool[] reverse`, `bool reaches_goal`.
- `LocalPathInvalidation`: Header, session_id, epoch, sequence_id, `uint64 map_revision`, reason. `LocalPathFeedback`: Header, session_id, epoch, sequence_id, `string state`, `float64 progress_m, speed_mps, deceleration_mps2, latency_s, speed_cap_mps`. `GlobalGuidance`: Header, session_id, sequence_id, `uint8 kind` (NONE/TARGET/COMPLETE), `geometry_msgs/Point target`, `geometry_msgs/Point[] route`, reason.
- Conversions: `toLocalPathMsg`, `fromLocalPathMsg`, `statusName(LocalStatus)->std::string`.
- C5a: `scanInOdom(const sensor_msgs::msg::PointCloud2&, const tf2::BufferCore&, const std::string& odom_frame)->std::optional<OdomScan>`, `OdomScan{std::vector<Eigen::Vector3d> points; Eigen::Vector3d origin;}`: TF looked up at the cloud stamp; origin is the sensor frame origin. Ground robots never use `scan/points_odom`.
- `LocalPlanningCore` (ROS-free, shared with Task 12): `onScan(const OdomScan&, const StateVec& robot)->MapChange`, `onOdometry(const StateVec& robot)->MapChange`, `setMode(const LocalModeRequest&)->LocalModeResponse`, `setGuidance(const LocalGuidance&)->void`, `setNoGoZones(const NoGoZones&)->void`, `onFeedback(const LocalFeedback&)->void` (session-fenced: a foreign `session_id` is ignored; updates execution progress and braking bounds), `plan(std::chrono::steady_clock::time_point deadline)->LocalPlanResult`.
- Node `mgg_local_planner_node`, name `mggplanner_node`, namespace `<robot>/mgg/local_planner`; relative topics `local_path`, `local_path_feedback`, `local_path_invalidation`, `status`, `traversability`, `global_guidance`, `pointcloud`, `odometry`, `no_go_zones`; service `set_mode`. Status/grid/guidance reliable transient-local depth 1; path/feedback/invalidation reliable; cloud best-effort depth 2.

- [ ] **Step 1 — tests:** `LocalPathConversions.RoundTripAndStatus`: for all four enums `EXPECT_EQ(statusName(s), msg_constant)`; `EXPECT_EQ(decoded.session_id, in.session_id); EXPECT_EQ(decoded.request_id, in.request_id);`. `ScanInput.TfAtStampAndSensorOrigin`: `EXPECT_TRUE(scan->origin.isApprox(origin_at_stamp)); EXPECT_FALSE(scanInOdom(cloud_without_tf, buffer, "odom"));`. `LocalPlannerNode.ResetClearsGroundAndMovesOrigin`: `EXPECT_NE(grid.origin, old_origin); EXPECT_EQ(stale_cell, -1); EXPECT_EQ(status, "waiting_for_map"); EXPECT_TRUE(all_paths_invalidated);`. `LocalPlannerNode.MovingChurnRecoversWithinOneCycle`: 10 Hz side-obstacle changes for 5 s, `EXPECT_LE(recovery_s, 0.5); EXPECT_GT(extensions, 5); EXPECT_EQ(unsafe_outputs, 0);`. `LocalPlanningCore.FeedbackIsSessionFenced`: `core.onFeedback(old_session_fb); EXPECT_EQ(core.progress(), 0.0); core.onFeedback(fb); EXPECT_DOUBLE_EQ(core.progress(), fb.progress_m);`. `LocalPlanningCore.NoGoZonesBlockPath`: `EXPECT_FALSE(pathCrosses(result.path, zone));`. `LocalPlannerNode.SessionAndRequestEcho`: `EXPECT_EQ(path.session_id, new_session); EXPECT_EQ(status.request_id, latest_request); EXPECT_FALSE(old_feedback_applied);`.
- [ ] **Step 2 — red:** `mtest mgg_ros test_local_path_conversions 'LocalPathConversions.*'; mtest mgg_ros test_scan_input 'ScanInput.*'; mtest mgg_ros test_local_planner_node 'LocalPlannerNode.*'`.
- [ ] **Step 3 — implement:** Odometry frame from the odometry header; drop and count scans without TF at their stamp, never latest-TF. Serialize callbacks. Recenter voxel and ground layers, withdraw, then budgeted recheck (20 ms ground). Jump >1 m resets map, ground, cache and track. Recheck every retained path touched by dirty dependencies; failure or unfinished required recheck invalidates it and plans immediately. Outputs echo the session and latest accepted request; stale-session inputs dropped. New process epoch; sequences start at 1.
- [ ] **Step 4 — green:** Repeat Step 2; `mfull`.
- [ ] **Step 5 — commit:** `git commit -m "MGG: session-aware local planning process"`.

### Task 6: Architecture parameter and temporary global guidance (C3)

**Files:** Create `ros(global_guidance)`, M `ros2/src/mgg_ros/src/planner_guidance.cpp`; Modify `include/mgg_ros/planner_node.h`, `src/planner_node.cpp`, `test/test_planner_node.cpp` in `mgg_ros`.

**Interfaces:** C3: `PlannerNode` declares string parameter `exploration_architecture`, default `"legacy"`; any value other than `"legacy"`/`"v2"` throws `std::invalid_argument` at construction. v2 calls `setupGuidance()->void`; also `guidanceTick()->void`, `objectiveRouteIsGuidance()->bool`, `onLocalPlannerStatus(mgg_msgs::msg::LocalPlannerStatus::ConstSharedPtr)->void`, all in `planner_guidance.cpp`. Publishes relative `global_guidance` (→ `/<robot>/mgg/global_guidance`); service `guidance/set_mode` of type `SetLocalPlannerMode` (→ `/<robot>/mgg/guidance/set_mode`), called by the adapter with the same session/request ids as the local node. Cycle ≤1 Hz plus events. Aerial planners stay legacy (C3; p1b lifts it).

- [ ] **Step 1 — tests:** `PlannerNodeTest.ArchitectureParameter`: `EXPECT_EQ(default_node.get_parameter("exploration_architecture").as_string(), "legacy"); EXPECT_THROW(makeNode("v3"), std::invalid_argument);`. `GlobalGuidance.TargetAndComplete`: `EXPECT_EQ(target.route, global_route); EXPECT_EQ(done.kind, GlobalGuidance::COMPLETE); EXPECT_EQ(target.session_id, mode_session);`. `PlannerNodeTest.V2OffsetNarrowStartIsGuidance`: hardware Bunker, nonzero reference offset, no turn room, `EXPECT_EQ(response.status, SUCCEEDED); EXPECT_FALSE(response.path.empty());`. `PlannerNodeTest.LegacyStillRequiresSafeSpin`: `EXPECT_NE(response.status, SUCCEEDED);`. `PlannerNodeTest.StaleStatusCannotBlockTarget`: `EXPECT_FALSE(target_set_aside);`.
- [ ] **Step 2 — red:** `mtest mgg_ros test_global_guidance 'GlobalGuidance.*'; mtest mgg_ros test_planner_node 'PlannerNodeTest.Architecture*:PlannerNodeTest.V2Offset*:PlannerNodeTest.LegacyStill*:PlannerNodeTest.StaleStatus*'`.
- [ ] **Step 3 — implement:** In v2, guard both `routeStartsWithTurnWithoutRoom` and `startPathAfterChassisSpin` for guidance; keep terrain, body and no-go validation; no initial spin/departure execution. Only a matching-session status may set the tour target aside, with retry; never mark it physically unreachable.
- [ ] **Step 4 — green:** Repeat Step 2; `mfull`; `git diff -- ros2/src/mgg_ros/src/planner_node.cpp` is wiring and guards only.
- [ ] **Step 5 — commit:** `git commit -m "MGG: architecture switch and temporary global guidance"`.

### Task 7: Switch, launch, costmap, controller, packaging and v2 config (C3, C7a, C8)

**Files:** Create `adapter(exploration_architecture)`, S `configs/5robot_subt_drone_v2.yaml`, `swarmdeck_ros/src/swarmdeck_nav/config/{nav2_params_v2,botman_nav2_params_v2}.yaml`, `swarmdeck_ros/src/swarmdeck_bringup/test/test_nav2_v2_contract.py`, `tests/deployment/test_v2_images.py`, `tests/deployment/v2_image_smoke.py`, `docs/operations/exploration-v2-ground.md`. Modify S `deploy/mgg/{robot,fleet,hardware}.launch.py`, `tests/deployment/test_mgg_launch.py`, `tests/deployment/conftest.py`, `swarmdeck_ros/src/swarmdeck_bringup/launch/session.launch.py`, `swarmdeck_ros/src/swarmdeck_nav/launch/{botman,aslan}.launch.py`, `deploy/docker/Dockerfile.{mgg,sim,robot-ros2,robot-nav2}`.

**Interfaces:**
- C3: `exploration_architecture(*configs: dict) -> str`; rejects unknown values and conflicts; default `"legacy"`.
- `robot_nodes(..., architecture="legacy", cloud_topic=None)`: passes `exploration_architecture` to the planner; for v2 ground adds `mgg_local_planner_node` with remaps `pointcloud`→`cloud_topic` or `/<robot>/scan/points`, `odometry`→odom, `global_guidance`→`/<robot>/mgg/global_guidance`, `no_go_zones`→`/<robot>/mgg/no_go_zones`, plus TF remaps. Aerial robots are forced to legacy. `hardware.launch.py` passes `planner["cloud_topic"]`. `botman`/`aslan` launches take launch argument `exploration_architecture` (default legacy, validated by the resolver) to choose v2 params.
- C7a packaging: MGG image `COPY adapters/exploration_architecture.py /app/adapters/`; sim and robot-ros2 unchanged; Nav2 image copies it to `/opt/swarmdeck_shared/adapters/` (no `__init__.py`) with `/opt/swarmdeck_shared` on `PYTHONPATH`. Temporary pin: set `MGG_REV` in `Dockerfile.{mgg,sim,robot-ros2}` to the MGG lane-branch SHA containing Tasks 5–6, recorded as temporary in the doc; Task 13 replaces it.
- C8: v2 config = `5robot_subt_drone.yaml` plus `exploration_architecture: v2` and `simulation.mesh: {range: unlimited, cap_bandwidth: false}` (C8 spelling; p0 Task 1 normalizes it to the medium's `unlimited=true`).

- [ ] **Step 1 — tests:** `test_switch_ground_only`: `assert architectures == ["v2"]*4 + ["legacy"]; assert local_count == 4`. `test_v2_local_remaps`: `assert ("pointcloud", "/robot_0/scan/points") in remaps; assert ("global_guidance", "/robot_0/mgg/global_guidance") in remaps; assert hw_cloud == "/ouster/points"`. `test_v2_acceptance_config`: `assert cfg["exploration_architecture"] == "v2"; assert cfg["simulation"]["mesh"] == {"range": "unlimited", "cap_bandwidth": False}`. `test_v2_controller_contract`: `assert plugin == "nav2_mppi_controller::MPPIController"; assert managed == {"controller_server", "velocity_smoother"}`. `test_terrain_cannot_be_cleared_by_live_obstacle`: `assert merged_cost == 254`. `test_no_adapters_init`: `assert not Path("adapters/__init__.py").exists()`.
- [ ] **Step 2 — red:** `"$PY" -m pytest -q adapters/test/test_exploration_architecture.py tests/deployment/test_mgg_launch.py swarmdeck_ros/src/swarmdeck_bringup/test/test_nav2_v2_contract.py`.
- [ ] **Step 3 — implement:** MPPI DiffDrive for sim bunker/scout_mini/spot and botman/aslan: it allows in-place turns and reverse together, which RPP's options conflict on. Limits: sim .6/-.15/1.2, hardware .4/-.2/.45 (vx max/min, yaw max); `enforce_path_inversion=true`, footprint CostCritic. Costmap: terrain StaticLayer first (transient-local, footprint clearing off), live ObstacleLayer with max combination, inflation last, unknown tracked; values admitted=0, refused=100, unknown=-1. Doc: CPU qualification; RPP-without-reverse fallback needs renewed acceptance.
- [ ] **Step 4 — green:** Repeat Step 2; `sfull`; `"$PY" -m pytest -q tests/deployment/test_v2_images.py --run-v2-images`. This task adds the option: build four images, then `docker run --rm --network none` with `--entrypoint bash -v "$PWD/tests/deployment/v2_image_smoke.py:/tmp/smoke.py:ro" <image> -lc 'source /opt/ros/$ROS_DISTRO/setup.bash; for f in /opt/mgg/ros2/install/setup.bash /nav_ws/install/setup.bash /app/swarmdeck_ros/install/setup.bash /opt/swarmdeck-mgg-msgs/setup.bash; do test -f "$f" && source "$f"; done; PYTHONPATH=<shared root>:$PYTHONPATH python3 /tmp/smoke.py'` on every image (shared root `/app`, or `/opt/swarmdeck_shared` for Nav2; Task 7 creates `tests/deployment/v2_image_smoke.py`), importing `adapters.exploration_architecture` everywhere, `adapters.drone_config` in MGG/sim/robot-ros2, `adapters.peer_coordination` in sim/robot-ros2, `mgg_msgs.msg.LocalPlannerStatus` where messages are built, and loading each image's launch description; Nav2 also loads the MPPI and StaticLayer plugins.
- [ ] **Step 5 — commit:** `git commit -m "Deploy controller-only ground v2 with packaged switch"`.

### Task 8: Pure splice validation and lineage watermarks (C6a)

**Files:** Create `adapter(local_path)`.

**Interfaces:** Consumes Task 5 wire. Produces frozen dataclass `LocalPath` (wire identity, session_id, request_id, geometry, `plan: PlannerPath`); `local_path(msg, expected_frame: str) -> LocalPath`; `LocalPathSplicer(session_id: str)` with `offer(path, robot_xy) -> SpliceDecision`, `accept(path) -> None`, `note_invalidation(session_id, epoch, sequence_id, map_revision) -> None`, `observe(robot_xy) -> float`, `clear(reason: str) -> None`, property `executing_invalidated: bool`. `SpliceDecision(accepted: bool, reason: str)`. Accept only after the bridge acknowledges dispatch; invalidation tombstones survive `clear`.

- [ ] **Step 1 — tests:** `test_invalidated_parent_rejects_delayed_child`: invalidate seq 5 at revision 12, offer seq 6 extending 5 certified at 11: `assert not decision.accepted; assert decision.reason == "stale map revision"`; child first, then ancestor invalidation: `assert splicer.executing_invalidated`. `test_restart_and_session_fences`: `assert not old_session.accepted; assert new_epoch_start.accepted; assert not old_epoch.accepted`. `test_identity_geometry_and_passed_splice`: `assert not duplicate.accepted; assert not wrong_parent.accepted; assert not passed.accepted`; `with pytest.raises(ValueError): local_path(wrong_frame_or_reverse_count, frame)`.
- [ ] **Step 2 — red:** `"$PY" -m pytest -q adapters/test/test_local_path.py`.
- [ ] **Step 3 — implement:** Track the greatest invalidation revision over each path's ancestor chain; reject older certificates; propagate late ancestor invalidations. Prune only without live descendants; keep a session watermark for pruned ancestors. EXTEND retains the exact certified prefix and arrives before the splice point; BREAK names the current path; START needs idle or a newer epoch. Session mismatch rejects before touching state.
- [ ] **Step 4 — green:** Repeat Step 2; the adapter warning gate from `sfull`.
- [ ] **Step 5 — commit:** `git commit -m "Validate session and lineage on local path splices"`.

### Task 9: Continuous bridge preemption and physical prefix fence

**Files:** Create `adapter(local_motion_fence)`; Modify S `adapters/route_progress.py`, `adapters/adapter_sim/adapter_sim.py`, `adapters/adapter_ros2/adapter_ros2.py`, `adapters/test/test_{route_progress,adapter_sim_goals,adapter_ros2}.py`.

**Interfaces:** Both bridges: `splice_path(plan, expected_generation) -> int | bool | None`, `fence_local_motion(reason: str) -> None`. `RouteProgressWatchdog.splice(path) -> None` keeps the stall clock. `LocalMotionFence(bounds)`: `limit(cmd, progress_m, speed_mps, now) -> Twist`, `arm(session_id, path) -> None`, `invalidate() -> None`. Bounds: deceleration `a`, end-to-end latency `tau`, margin .05 m; stopping distance `v²/(2a) + v·tau + margin`. Applied after smoothing at the final command relay, under the existing goal lock.

- [ ] **Step 1 — tests:** `test_splice_preserves_motion_and_stall_clock`: `assert emitted_v > 0; assert generation == old_generation; assert stall_at_s == 30`. `test_late_acceptance_cannot_reopen_relay`: `assert all(v == 0 for v in emitted_after_stop); assert late_handle.cancel_calls == 1`. `test_invalid_prefix_zeroes_before_cancel_ack`: `assert emitted[-1] == zero_twist; assert cancel_future.done() is False`. `test_brakes_before_prefix_boundary`: simulated actuator, .2 s cancel delay, `assert max_progress <= commit_m; assert missed_count == 1`. `test_unqualified_uses_conservative_nonzero_cap`: `assert 0 < cap <= configured_vmax / 2`.
- [ ] **Step 2 — red:** `"$PY" -m pytest -q adapters/test/test_local_motion_fence.py adapters/test/test_route_progress.py adapters/test/test_adapter_sim_goals.py adapters/test/test_adapter_ros2.py -k 'splice or fence or prefix or unqualified or late_acceptance'`.
- [ ] **Step 3 — implement:** Relay stays open across valid splices; old handles retire silently. Invalidation/Stop closes the relay synchronously and publishes zero regardless of cancel latency. Every command and the 50 Hz watchdog cap speed by the positive root of `v²/(2a) + v·tau ≤ remaining − margin`, zeroing angular motion at the boundary; stale pose closes the relay. Unqualified platforms use half configured speed and half configured deceleration with .2 s latency, visibly flagged. Bounds are reported to the planner (Task 4).
- [ ] **Step 4 — green:** Repeat Step 2; `sfull`.
- [ ] **Step 5 — commit:** `git commit -m "Splice continuously with immediate and braking-aware motion fences"`.

### Task 10: Executor, exploration and ordinary objectives (C6, C6a)

**Files:** Create `adapter(local_execution)`, `adapter(continuous_exploration)`; Modify S `adapters/exploration.py::configure_exploration`, `adapters/objective_planning.py`, both bridge modules, `adapters/test/test_objective_planning.py`.

**Interfaces:** `LocalPathExecutor(bridge)`: `begin(mode, generation, goal=None, tolerance_m=0.0, route=()) -> str | None` (returns the new `session_id`, a fresh UUID per begin/objective; every mode call gets a fresh `request_id`), `end(reason) -> None`, `tick(now) -> None`, `on_local_path(msg)`, `on_status(msg)`, `on_invalidation(msg)`, `controller_finished(status, reason) -> None`; attributes `active`, `last_status`, `route_id`, `on_route_reached`. `begin` calls the local `set_mode` and `guidance/set_mode` with identical ids; outputs ignored until both accept. `route_id` is a fresh UUID per guidance target or objective. `ContinuousExploration(bridge, config)` implements `MggExploration`'s public protocol; `configure_exploration` selects it only for v2 ground. `execute_claimed` uses FOLLOW_ROUTE instead of FollowPath or DEPARTURE_FIRST.

- [ ] **Step 1 — tests:** `test_no_reservation_or_lease_stop`: `coordinator.reserve.assert_not_called(); bridge.cancel_goal.assert_not_called()`. `test_stop_restart_objective_delayed_outputs`: `assert sent_session == new_session; assert stale_path_calls == stale_status_changes == 0`. `test_request_ids_fresh_and_shared`: `assert local_req.request_id == guidance_req.request_id; assert second.request_id != first.request_id`. `test_ordinary_objective_completion`: `assert intermediate.success is False; assert terminal.success is True; assert within_tolerance.success is True`. `test_global_complete_stops_motion_without_local_exhaustion`: current-session global COMPLETE stops and fences motion; NONE, blocked, duplicates and stale sessions never complete. `test_deadline_and_invalidation_are_counted_once`: `assert misses == breaks == 1`.
- [ ] **Step 2 — red:** `"$PY" -m pytest -q adapters/test/test_local_execution.py adapters/test/test_continuous_exploration.py adapters/test/test_objective_planning.py`.
- [ ] **Step 3 — implement:** Feedback every .2 s; physical deadline safety stays in Task 9. Invalidation fences immediately and requests replanning. Only terminal success for the matching session and sequence completes; stationary terminals recheck tolerance. No reservations; coordinator kept for peer poses and completion. Teleop/end invalidates the session before cancelling. Local statuses never create global cell states. End on current-session, sequence-validated global COMPLETE; report `locally_exhausted` when coordinated, otherwise `complete`; do not wait for local-exhaustion cycles; idle sessions fail after 120 s with reason. Legacy and aerial dispatch unchanged.
- [ ] **Step 4 — green:** Repeat Step 2; `sfull`.
- [ ] **Step 5 — commit:** `git commit -m "Execute v2 exploration and objectives through local paths"`.

### Task 11: Native local events and recorded replay topics (C4a, C4b)

**Files:** Create `ros(local_events)`, `adapter(local_events)`; Modify Task 5 `ros2/src/mgg_ros/src/local_planner_node.cpp` and its test, Task 10 `adapters/local_execution.py` and its test, S `tools/sim_trial_recorder.py::replay_topics`, `tests/deployment/test_replay_bundle.py`.

**Interfaces:** Consumes p0: `adapters/exploration_telemetry.py::emit_event(kind, robot_id, payload, stamp)`, `capture_events()`, C++ `mgg_ros::explorationEventLine(...)`, `tools/exploration_score.py::score_run`. No other module names. Every payload carries `session_id`; optional extras are allowed, consumers must not require them.
- `local_plan` (node, one per planning cycle): `request_id`, `duration_ms`, `outcome` (`path` if a LocalPath was published, else `no_path` | `waiting_for_map` | `blocked` from status), `path_length_m` (null without path), `map_revision`; extras `epoch`, `sequence_id`, `extension_m`, `reverse_m`, `checks_complete`, `reason`.
- `local_status` (node, on change): the C2a fields.
- `local_request` (node, per accepted `set_mode`): `request_id`, `session_id`, `continuation` (true only when the session is unchanged), `pose` `{x, y, z, yaw}` in odometry, `stamp`; extras `mode`, `goal`, `tolerance_m`, `route`.
- `splice` (executor): `route_id`, `outcome` (`accepted` | `rejected` | `broken` | `deadline_missed`), `deadline_missed` (bool); extras `sequence_id`, `reason`, `progress_m`.
- `local_exec` (executor): `route_id`, `phase` (`started` | `reached` | `failed` | `cancelled`), `route_length_m` = planar guidance/objective route length fixed at `started`; one `started` and one terminal event per route, never per extension.
- C4b: `replay_topics(robot, aerial=False)` adds `/<robot>/tf_static`, `/<robot>/mgg/global_guidance`, `/<robot>/mgg/no_go_zones`, `/<robot>/mgg/local_planner/local_path_feedback` to p0's ground rows (the global topics are the remap targets of Task 7).

- [ ] **Step 1 — tests:** `test_native_events_use_p0_capture`: one 12 m route over three extensions under `capture_events()`, written as `exploration_events.jsonl` in `tmp_path`: `assert {e["kind"] for e in events} >= {"local_exec", "splice"}; assert score_run(tmp_path)["long_route_success"]["value"] == 1.0`. `test_payload_required_fields`: for each kind `assert REQUIRED[kind] <= payload.keys()`. `test_replay_topics_ground_v2`: `assert expected_ground <= set(replay_topics("robot_0", aerial=False)); assert "/robot_0/mgg/local_planner/local_path_feedback" in topics; assert "/robot_0/scan/points_odom" not in topics`. gtests `LocalEvents.RequiredFields`: `EXPECT_TRUE(j.contains("path_length_m") && j["path_length_m"].is_null());`; `LocalPlannerNode.SetModeEmitsLocalRequest`: `EXPECT_EQ(event["payload"]["request_id"], req.request_id); EXPECT_FALSE(event["payload"]["continuation"]);`.
- [ ] **Step 2 — red:** `"$PY" -m pytest -q adapters/test/test_local_events.py adapters/test/test_local_execution.py tests/deployment/test_replay_bundle.py`; in M `mtest mgg_ros test_local_events 'LocalEvents.*'; mtest mgg_ros test_local_planner_node 'LocalPlannerNode.SetMode*'`.
- [ ] **Step 3 — implement:** Payload builders live in `local_events`; the node logs lines through `RCLCPP_INFO`. No free-text scraping. If p0's scorer lacks a required field, fail the test, don't adapt the payload silently.
- [ ] **Step 4 — green:** Repeat Step 2; `mfull` and `sfull` in their roots.
- [ ] **Step 5 — commit:** S `git commit -m "Emit native local execution events and record v2 replay topics"`; M `git commit -m "MGG: native local planner events"`.

### Task 12: Production local replay runner (C5)

**Files:** Create `ros(local_replay)`, M `ros2/src/mgg_ros/src/local_replay_main.cpp`; Modify `mgg_ros/CMakeLists.txt` (install executable to `lib/mgg_ros`) and `mgg_ros/package.xml` (add `<depend>rosbag2_cpp</depend>` and `<exec_depend>rosbag2_storage_mcap</exec_depend>`).

**Interfaces:** Consumes p0 Task 8 manifest v1, cycle and summary schemas; Task 5 `LocalPlanningCore` and `scanInOdom`; Task 11 `local_request` events. Produces executable `mgg_local_replay --manifest FILE --component local --output FILE`; `runLocalReplay(const std::filesystem::path& manifest, const std::filesystem::path& output)->int`. Cycle records use `component="local"`, `measured_scope="local_map_ground_invalidation_search"`; `duration_ms` covers scan integration, withdrawal/rechecks, selection, search and splicing; `load_ms` covers bag/event loading only. Missing inputs fail the run, never record zero.

- [ ] **Step 1 — tests:** `LocalReplay.RealSearchAndTimingScope`: `EXPECT_TRUE(wall_changes_route); EXPECT_TRUE(reset_clears_cache); EXPECT_EQ(cycle["measured_scope"], "local_map_ground_invalidation_search"); EXPECT_GT(summary["load_ms"], 0); EXPECT_EQ(consumed_inputs, manifest_inputs);`. `LocalReplay.RequestsFromEvents`: `EXPECT_EQ(core_sessions, recorded_local_request_sessions);`. `LocalReplay.FeedbackDrivesSplicing`: same bag with and without recorded feedback: `EXPECT_NE(splice_points_with, splice_points_without); EXPECT_EQ(core_progress_at(t), recorded_progress_at(t));`. `LocalReplay.HashMismatchFails`: `EXPECT_NE(runLocalReplay(tampered, out), 0);`.
- [ ] **Step 2 — red:** `mtest mgg_ros test_local_replay 'LocalReplay.*'`.
- [ ] **Step 3 — implement:** Read the bag with `rosbag2_cpp`, TF into `tf2::BufferCore`, scans through `scanInOdom`; replay `local_request` events in exported order through `setMode`; replay recorded `global_guidance` through `setGuidance`, `no_go_zones` through `setNoGoZones`, and `local_path_feedback` through `onFeedback`; deterministic cold, steady and whole-window-invalidation tags from the manifest.
- [ ] **Step 4 — green:** Repeat Step 2; `mfull`.
- [ ] **Step 5 — commit:** `git commit -m "MGG: replay the production local planning cycle"`.

### Task 13: Qualification, acceptance and gated legacy removal (C7, C8)

**Files:** Modify S `deploy/docker/Dockerfile.{mgg,sim,robot-ros2}`, `docs/operations/exploration-v2-ground.md`; create S `tools/phase1a_acceptance.py`, `tests/deployment/test_phase1a_acceptance.py`. After acceptance only: modify S `adapters/objective_planning.py`, `adapters/exploration.py`, `deploy/mgg/robot.launch.py`, the Task 7 launch selectors and their tests; remove `swarmdeck_ros/src/swarmdeck_nav/config/{nav2_params,botman_nav2_params}.yaml` and rename the v2 files onto them; modify M `ros2/src/mgg_ros/src/planner_node.cpp` and tests to drop ground-only `answer_with_departure` callers, keeping global graph construction and aerial PCI/`MggExploration`.

**Interfaces:** `check_phase1a(scores: list[dict], replays: list[dict], qualification: dict) -> dict` with keys `accepted`, `reasons`; reads `score[name]["value"]` (C4a); every ground robot's Orin local p95 ≤300 ms; CLI `--scores F F F --replays F... --qualification F --output F`, nonzero on failure.

- [ ] **Step 1 — tests:** `test_phase1a_requires_complete_evidence`: `assert not missing_orin["accepted"]; assert not null_metric_value["accepted"]; assert not any_tilt["accepted"]; assert passing_three_runs["accepted"]`; every run must pass each motion metric, no averaging. `test_post_acceptance_ground_only_removal` (enabled only after acceptance approval): `assert ground.local_planner; assert not ground.pci; assert drone.legacy_available`.
- [ ] **Step 2 — red:** `"$PY" -m pytest -q tests/deployment/test_phase1a_acceptance.py`.
- [ ] **Step 3 — implement:** Replace Task 7's temporary `MGG_REV` with the merged MGG SHA in all three Dockerfiles; rerun Task 7's image test. Operator records stopping bounds at forward/reverse limits per platform and controller CPU (20 Hz, no missed-rate warnings, mean ≤60%, p95 ≤100% of one Orin core). MPPI failure or braking overshoot blocks acceptance; no automatic RPP downgrade.
- [ ] **Step 4 — green and authorized acceptance:** Repeat Step 2, `mfull`, `sfull`. Operator (C8):
```bash
for n in 1 2 3; do python3 tools/sim_trial.py run --scenario configs/5robot_subt_drone_v2.yaml --build --minutes 15 --label p1a-acc-$n; done
# Per run archive RUN, per ground robot R in robot_0..robot_3:
"$PY" tools/exploration_score.py "$RUN" --output "$RUN/phase1a-score.json"
"$PY" tools/replay_bundle.py "$RUN" --robot "$R" --output "$REPLAY/$R"
# Authorized Orin console, MGG_WS = built M/ros2:
python3 tools/orin_replay.py --manifest "$REPLAY/$R/manifest.json" --runner local="$MGG_WS/install/mgg_ros/lib/mgg_ros/mgg_local_replay" --output "$REPLAY/$R/orin-local.json" --require-orin
"$PY" tools/phase1a_acceptance.py --scores S1 S2 S3 --replays "$REPLAY"/robot_*/orin-local.json --qualification Q --output "$RUN/phase1a-acceptance.json"
```
- [ ] **Step 5 — commit:** `git commit -m "Qualify and record phase 1a acceptance"`. After supervisor acceptance only: enable the removal test, observe red, delete ground legacy switches/DWB/departure handling, run the focused test and both full gates, cross-family review, `git commit -m "Remove accepted ground legacy execution"`. Keep the C3 resolver for aerial until p1b and C6 fences permanently. EGO unchanged; if integration changes it, escalate, then run the E gate.

## Self-review

Coverage: §4.1 Tasks 1–3, 5; §4.2 Tasks 2, 5, 7; §4.3 Task 4; §4.4 Tasks 4, 5, 8–10; §4.5 Tasks 4–6, 10; §3 ground interfaces Tasks 1–10; §10 switch/evidence/acceptance/deletion Tasks 6, 7, 11–13. Contracts: every p1a owner item in C1a–C10 maps to a task with Files, Interfaces and tests (see Ownership). Step scan: each test step names tests with assertion code; commands are defined once. Type scan: `MapChange`/`VoxelKey` only in `dirty_region.h`; consumers take `const MapInterface&`; `session_id` and `request_id` spelled one way across messages, events and adapter; `route_id` defined in Task 10 and used in Task 11; module names exactly those of C4a. Review Focus: five owning regressions. Proportion: 13 tasks at roughly 300 words each, per r2.

## Changes in r2

- **Review #1 / C4a:** Task 11 adopts p0's canonical fields (`request_id`, `path_length_m`, `phase`, `route_length_m`, `route_id`, boolean `deadline_missed`, C2a status fields), uses `adapters/exploration_telemetry.py` and `tools/replay_bundle.py`, and asserts `score[...]["value"]`; Task 13 uses the exporter CLI.
- **#2 / C7a:** Task 7 copies the resolver into `/app/adapters/` (MGG), leaves sim/robot-ros2 unchanged, uses a namespace directory on the Nav2 image, adds `test_no_adapters_init`, imports `drone_config`/`peer_coordination`, and runs the sim smoke with `--entrypoint bash`.
- **#3 / C1a, C2a, C6a:** Task 1 adds `VoxelKey`, `keyOf`/`centerOf`, inclusive bounds, entering-slab changes, no cursors. Task 5 adds `request_id` to status, path and `SetLocalPlannerMode`; `guidance_sequence_id` is an optional extra. Ground identity needs no PCI or `PlanObjective` change (C6a); drone wire is p1b's.
- **#4 / C5a, C4b:** Task 5 adds `scanInOdom` (TF at stamp, sensor origin) used in sim and hardware; Task 7 remaps `pointcloud`; Task 11 extends `replay_topics` with `tf_static`, guidance and no-go; ground never uses `scan/points_odom`.
- **#5 / C1a:** all `mgg_core` consumers take `const MapInterface&` and `const MapChange&`; `RollingVoxelMap` built unconditionally.
- **#6:** Task 6 owns the MGG `exploration_architecture` parameter and test; Tasks 6–7 fix the guidance topic and remap.
- **#7 / C7a:** Task 7 pins a temporary MGG lane SHA; Task 13 pins the merged SHA.
- **#8:** r2 sets about 300 words per task; replay runner split out (Task 12) to keep tasks proportional.
- **C8:** Task 7 creates and tests the v2 config (mesh via p0 Task 3's `unlimited`/`cap_bandwidth` keys); Task 13 uses the C8 command and `p1a-acc-N` labels.
- **C10:** Task 4 `PendingElsewhereStillMoves`.
- **New task:** Task 12 (replay runner) separated from Task 11 (events), so acceptance becomes Task 13.

**Handoff:** revised in `/tmp/swarmdeck-lanes/plan-p1a/plan.md`; previous version retained as `plan-r1.md` (and `plan-r0.md`). Destination after review: `docs/superpowers/plans/2026-10-03-exploration-v2-phase1a-ground-local.md`. Lane-style execution with cross-family review per task; nothing was run during planning.

## Changes in r3 (supervisor, after the cross-plan review `plan-contracts/crossreview-r2.md`)
Cross-plan consistency fixes only:
- **Wire types:** `request_id` is `string` on every wire and event. The drone uses decimal strings of a per-session counter.
- **Ground replay topics:**
  - the topics are `/<robot>/mgg/global_guidance` and `/<robot>/mgg/no_go_zones`, the remap targets, plus `/<robot>/mgg/local_planner/local_path_feedback`;
  - local replay feeds the recorded feedback into the core;
  - `LocalReplay.FeedbackDrivesSplicing` is added.
- **Required fields:** `session_id` is required in `selector_cycle` and `handover`.
- **Config spelling:** C8 is `simulation.mesh: {range: unlimited, cap_bandwidth: false}`.
- **Test commands:**
  - p0's event gtest command now has its filter;
  - p1a's `test_planner_node` runs in the sole `off` build (`mtest`).
- **Image smoke tests:** every image runs a sourced `--entrypoint bash -lc` with an explicit `PYTHONPATH`.
- **p1b Task 13:** deletes the aerial legacy wire too.
- **Stale field and ordering:** the leftover `dirty_halo_m` is removed. Replay consumes the exporter's order as is.

## Changes in r3b (supervisor, after `plan-contracts/crosscheck-r3.md`)
- **p1b `test_drone_plan_request`:** it is registered unconditionally and runs with `mt off`.
- **p1a `LocalPlanningCore`:**
  - adds `setNoGoZones` and `onFeedback`, which ignores feedback from another session;
  - local replay feeds back recorded guidance, no-go zones and feedback;
  - new tests `FeedbackIsSessionFenced` and `NoGoZonesBlockPath`.
- **Smoke tests:**
  - p1a's image smoke mounts `tests/deployment/v2_image_smoke.py` and sources only the setup files that exist;
  - p0's C-SLAM smoke sources `/cslam_ws`.
- **`session_id`:** listed in p0's per-kind required fields for every planner event.
- **p1b Task 13:** its red step also runs the identified-wire test.
- **p1a replay package:** declares `rosbag2_storage_mcap`.

## Amendment after p1a-acc-2 (v2-motionfix, operator-approved)
- **Spec §4.3 output:** nearest certified progress toward global guidance, capped at 10 m and at least one commitment unless terminal (2026-10-05 amendment).
- **Commitment, not suffix (§4.4, Tasks 4–5, 9):** a retained path's live recheck breaks it only when its commitment is no longer certified; a failure beyond it withdraws the suffix and replans at once from the rest of the commitment. The adapter's fence holds goal paths to their commitment too.
