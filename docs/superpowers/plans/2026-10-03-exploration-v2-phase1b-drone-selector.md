# Exploration v2 Phase 1b: Drone Selector + EGO Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Replace aerial exploration with an incremental viewpoint selector and an early, identity-checked EGO handover, under the approved amendments D3/D5/D8 below.

**Architecture:** Drone frontier, viewpoint and selector units consume p1a's map through `MapInterface` + `MapChange` (C1a). The planner answers the existing PCI request flow as an *identified mode*: `PlannerSrv` gains session/request/continuation, PCI gains identified trigger services and an atomic `IdentifiedPath` topic (C6a). This keeps PCI's readiness, cancel/drain and stale-result fences, and leaves ground and legacy callers untouched. A separate topic would duplicate those fences; a companion identity topic would need pairing by stamp, which is a race. EGO stays the trajectory authority; today's global graph and trail supply far goal chains until phase 2.

**Tech Stack:** C++17, Eigen, ROS 2 Jazzy (Humble on hardware adapters), gtest/ament, rosbag2 (mcap); Python/pytest; EGO unchanged.

**Spec:** `docs/superpowers/specs/2026-10-03-exploration-architecture-design.md`: §5, the drone parts of §3, and the §10 phase 1b row. Contracts: `docs/superpowers/plans/2026-10-03-exploration-v2-cross-plan-contracts.md`, v1 C1–C7 as amended by v2 C1a–C10.

## Global Constraints

- MGG stays. No third-party planner code is adopted or copied.
- Own scans, own odometry frame, a rolling non-accumulating window of about 20 × 20 m that moves vertically with the drone.
- Free voxels adjacent to unknown are frontiers. Updates touch dirty regions plus a one-voxel halo.
- Goals need observed ground, the flight band, **1.0 m dwell clearance** and visibility. Unknown floor or ceiling never counts as free. Gain counts only frontier voxels verified visible.
- Pick the best gain per estimated flight time (distance plus yaw). Commit until reached or invalidated. Request continuation before arrival.
- Keep EGO's collision avoidance, trajectory, occupied-start escape and execution band. Keep the adapter's clearance, departure, dwell, exclusions, landing, battery, cancel/drain and stale-plan rejection.
- Selector at ≤10 Hz; each complete measured cycle **≤100 ms on an Orin**; incremental updates only; no path search. x86 results do not qualify for Orin.
- `exploration_architecture: v2 | legacy`, default `legacy`, until acceptance. Delete the replaced aerial exploration afterwards.
- C10: pending map work blocks only done/exhaustion and candidates whose own dependency regions are pending.
- Lane execution: one worker per task in its own worktree, cross-family review per task. This plan revision ran nothing in any repository.

## Review Focus

1. Unpaired or wrong-frame scans must not build a hits-only map or certify exhaustion: Task 5 `DroneSelectorDriver.ScanPairing`.
2. Pending work in one region must not stall the drone elsewhere (C10): Task 3 `DroneSelector.PendingElsewhere`.
3. A delayed path or status from an old session must never move the drone (C6a): Tasks 4 and 8 `PciIdentity.DropsSupersededResponse`, `test_selector_old_session_is_dropped`.
4. Live exclusions invalidate at once through the real callbacks, and retries survive stale odometry and service outages: Tasks 5 and 9.
5. L-corridor goals may be cut or refused, never assumed reachable: Tasks 2 and 9.

---

## Amendments to spec §10 and the associated §5 obligations (supervisor-approved in r1)

- **D3:** Retained until phase 2: the global-graph aerial sweeps and linking, `aerialRootDepartureTraversable`, `MapInterface::aerialRootRecoveryTraversable`, `aerialNudges` and `relinkAerialHome`, as used by `routeOverLocalLattice`, `routeOverGlobalGraph`, NAVIGATE and RETURN_HOME. In 1b v2, bypass the exploration lattice with its gain, sweeps, recovery and departure, plus lifted targets, the fleet-front bias and the reach cap. Delete those branches after acceptance. This is not full §5.4 deletion.
- **D5:** Window and tour guidance stand in for aerial-cell and scouting-front guidance. Coverage and scouting counts are *unavailable*, not zero. While either is unavailable the drone never reports done, and exhaustion reports `no_local_target`. Phase 2 supplies coverage/done evidence and phase 3 scouting-front semantics.
- **D8 (C9 names):** 1b acceptance uses p0's `revisit_first_visit_60s` (always reported as a proxy) ≤15 %, and `start_departure_s ≤ 30`. Also required: three 15-minute five-robot SubT runs, no teleop, 0 collisions, Orin selector maximum ≤100 ms. Phase 2 re-verifies revisit with coverage.

## Interfaces: cross-plan dependencies

Exact contract names are used throughout. Each dependency blocks only the tasks that name it.

- **C1/C1a (p1a Task 1):** `mgg::RollingVoxelMap` in `mgg_map_octomap`, built unconditionally; `RollingWindowParams{window_size_m, follow_vertical, resolution}` (halo is the `dirtyRegions(change, halo_m)` argument); `insertScan(points, origin, robot) -> MapChange`, which includes the slab entering on recenter; `MapChange{revision, boxes, everything}` in `mgg_core/include/mgg_core/dirty_region.h`; `keyOf(Eigen::Vector3d) -> VoxelKey`, `centerOf(VoxelKey) -> Eigen::Vector3d`, inclusive window bounds. No cursors. Drone parameters: 20 × 20 × 8 m, 0.2 m voxels, `follow_vertical=true`. **Requirement on p1a:** `keyOf` is world-anchored (`keyOf(p) == floor(p / resolution)` per axis), so p1b units that see only `MapInterface` derive identical keys. Task 1's `DroneFrontiers.KeysMatchRollingMap` pins this.
- **C2/C2a (p1a):** `mgg::LocalStatus` in `mgg_core/include/mgg_core/local_planner_status.h`; `mgg_msgs/LocalPlannerStatus` with `status`, `reason`, `map_revision`, `session_id`, `request_id`, `stamp`. p1b publishes it on `/<robot>/mgg/viewpoint_selector/status` and adds no required fields.
- **C3 (p1a):** `adapters/exploration_architecture.py::exploration_architecture(*configs)` and MGG param `exploration_architecture`. Task 7 lifts p1a's aerial-to-legacy restriction.
- **C4/C4a (p0 Tasks 6a/6b/7):** `adapters/exploration_telemetry.py::emit_event(kind, robot_id, payload, stamp)`, `capture_events()`, `validate_event`; C++ `mgg_ros::explorationEventLine(kind, robot_id, payload, stamp_s)` in `mgg_ros/include/mgg_ros/exploration_event.h`; `tools/replay_bundle.py::export_replay_bundle`. p1b produces `selector_cycle`, `selector_status`, `handover` and `selector_request` (Task 10). **Requirement on p0:** the drone's goal phases come from `handover`; Task 10 stops the legacy `goal` kind for aerial v2 so the scorer never double counts.
- **C4b (p0 Task 6b):** `tools/sim_trial_recorder.py::replay_topics`. Task 11 adds the aerial exclusion topics and the rosbag2 dependency.
- **C5 (p0 Task 8):** manifest v1, runner CLI, cycle record with `measured_scope`, summary with `load_ms`, `tools/orin_replay.py`. p1b owns `mgg_selector_replay`, component `selector` (Task 11).
- **C6a (p1b owns the drone wire):** Task 4 (MGG) and Task 8 (adapter).
- **C7a:** `adapters` stays a namespace package. Task 7 copies `adapters/ego_route.py` into the MGG image and temporarily pins the lane MGG SHA. Task 12 pins the merged SHA.
- **C8 (p1a):** `configs/5robot_subt_drone_v2.yaml` and the acceptance command form.

## File structure and execution conventions

Roots: **S** `/home/beltrame/Projects/swarmdeck-lanes/drone-scout` @ `2c12b654199c03cec9569d2305cb06679272f050`; **M** `/home/beltrame/Projects/swarmdeck-lanes/mgg-integ2` @ `9494a98c4e47bd341bb9859ab2d604c415aba1b8`; **E** `/home/beltrame/Projects/swarmdeck-lanes/ego-ops` @ `d4d31d858da71a7c69eca506858c3aa5582160ab`. Paths are relative to the named root.

The layout is:
- Tasks 1–3: pure algorithm units in `mgg_map_octomap`, which see `MapInterface` only.
- Task 4: the wire. Tasks 5–6: ROS driver and planner integration in `mgg_ros`.
- Tasks 7–9: SwarmDeck deployment and adapter.
- Tasks 10–11: evidence. Tasks 12–13: acceptance and deletion.

Register every new C++ source and test in its package `CMakeLists.txt`, unconditionally, including `test_drone_plan_request` alongside the non-ROS-map `PlannerNodeTest` fixture; run it with `mt off`. Each task runs red → implement → green → cross-family review → gates → commit. To commit, `git add --` that task's Files only, run `git diff --cached --check`, commit, then confirm `git diff --cached --name-only` is empty.

### Verification commands

```bash
export PY=/home/beltrame/Projects/swarmdeck/server/.venv/bin/python
export BB=/home/beltrame/Projects/swarmdeck-lanes/_lanes/benchbot/bb-run.sh
mt() { flock /tmp/bb-mgg-gate.lock bash "$BB" "$PWD" "$1" quick "$2" "$3" "$4"; }
pt() { PYTHONPATH="$PWD/server:$PWD/adapters:$PWD" "$PY" -m pytest -q "$@"; }
```

**S gates:**

```bash
PYTHONPATH="$PWD/server:$PWD/adapters:$PWD" "$PY" -m pytest -q
PYTHONPATH="$PWD/server:$PWD/adapters:$PWD" "$PY" -m pytest -q tests/deployment autonomy/tests
PYTHONPATH="$PWD/server:$PWD/adapters:$PWD" "$PY" -m pytest -q adapters/test -W error::pytest.PytestUnhandledThreadExceptionWarning
black --check .
(cd ui && test "$(node -p 'process.versions.node.split(".")[0]')" = 22 && npm test && npm run check)
```

**M gates (current single native backend):**

The original `off`/`on` backend matrix is superseded by the approved native
MOLA plus rolling-voxel implementation. The historical `mgg_map_octomap`
package name remains, but it has no OctoMap backend option or dependency;
`bb-run.sh` accepts only `off`. Do not restore an obsolete backend to satisfy
this old matrix. Run every current package and test once against an immutable
source snapshot in the dependency image. The local native gate is:

```bash
source /opt/ros/jazzy/setup.bash
cd /opt/mgg/ros2
CMAKE_BUILD_PARALLEL_LEVEL=3 MAKEFLAGS=-j3 colcon build --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
colcon test --parallel-workers 2 --event-handlers console_direct-
colcon test-result --verbose
```

Retain the complete build/test/result logs and source/image identities. This
changes the obsolete backend matrix, not the requirement that all native tests
pass.

**E gate (regression only; EGO is unchanged):**

```bash
docker run --rm --network none --tmpfs /work:exec -v "$PWD:/src:ro" swarmdeck-drone-deps:jazzy bash -lc 'source /opt/ros/jazzy/setup.bash; cd /work; MAKEFLAGS=-j3 colcon build --base-paths /src/src --parallel-workers 1 --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON && source install/setup.bash && colcon test --parallel-workers 1 --event-handlers console_direct- && colcon test-result --verbose'
```

**Green means:** zero failures, errors or thread warnings; clean formatting; Node 22. A red run must fail on the new assertion or the missing unit, not on infrastructure.

### Task 1: Incremental drone frontiers (M)

**Files:** Create `ros2/src/mgg_map_octomap/include/mgg_map_octomap/drone_frontiers.h`, `ros2/src/mgg_map_octomap/src/drone_frontiers.cpp`, `ros2/src/mgg_map_octomap/test/drone_world.h`, `ros2/src/mgg_map_octomap/test/test_drone_frontiers.cpp`. Modify `ros2/src/mgg_map_octomap/CMakeLists.txt`.

**Interfaces:**
- **Consumes:** C1a `MapInterface`, `MapChange`; in tests only, `RollingVoxelMap`, `keyOf` and `centerOf`.
- **Produces:**
  - `droneVoxelKey(const MapInterface&, const Eigen::Vector3d&) -> Eigen::Vector3i`;
  - `DroneCluster{uint64_t id; std::vector<Eigen::Vector3i> voxels; Eigen::AlignedBox3d bounds;}`;
  - `FrontierUpdate{std::vector<DroneCluster> clusters; std::vector<Eigen::AlignedBox3d> pending_regions; uint64_t map_revision; bool complete;}`;
  - `DroneFrontiers(int min_cluster_voxels = 10, double max_extent_m = 4.0)`;
  - `DroneFrontiers::update(const MapInterface&, const MapChange&, double now_s, std::function<bool()> expired) -> FrontierUpdate`.

- [ ] **Red tests.** `drone_world.h` builds ray-cast scenes driven through `RollingVoxelMap::insertScan`: an 8×6×3 m room, a 60×4×3 m tunnel, a 3 m-wide L-corridor, and a 12 m chamber with a 3 m pit.

```cpp
// DroneFrontiers.KeysMatchRollingMap: 1000 seeded points in the window.
EXPECT_EQ(droneVoxelKey(map, p), toVector3i(map.keyOf(p)));
// DroneFrontiers.Halo: observe the only unknown neighbour across a dirty-box face.
EXPECT_FALSE(contains(update.clusters, previous_frontier));
// DroneFrontiers.ReferenceFlight: after each of 60 scans/recenters.
EXPECT_EQ(incremental_voxels, full_recompute_voxels);
// DroneFrontiers.BudgetLeavesPending: expired() true after 3 checks, then an empty MapChange.
EXPECT_FALSE(first.complete); EXPECT_FALSE(first.pending_regions.empty());
EXPECT_TRUE(second.complete); EXPECT_EQ(second_voxels, full_recompute_voxels);
// DroneFrontiers.ScrollNeedsObservation: scroll out and back, 2 s without scans.
EXPECT_EQ(map.getVoxelStatus(slab_centre), VoxelStatus::kUnknown);
EXPECT_TRUE(clusters_inside_slab.empty()); EXPECT_FALSE(update.clusters.empty());
// DroneFrontiers.VerticalWindow: centre rises from z=1 to z=9.
EXPECT_FALSE(window.contains(Eigen::Vector3d(0, 0, 0.5)));
EXPECT_TRUE(window.contains(Eigen::Vector3d(0, 0, 12.9)));
```

- [ ] **Run red:** `mt off mgg_map_octomap test_drone_frontiers 'DroneFrontiers.*'`. Expected: the new header is missing.
- [ ] **Implement:**
  - Reclassify `MapChange` boxes grown by one voxel, nearest-to-vehicle first, and check `expired()` between boxes. Unfinished boxes are reported in `pending_regions`.
  - Regrow only the affected 26-connected clusters; split them at the median of the longest axis down to ≤4 m; drop clusters under 10 voxels. Unchanged clusters keep their ids.
  - Scrolled-in space stays unknown. Only observations, never a timer, turn it into anything else.
  - Only the test reference does a full recompute.
- [ ] **Run green:** the same command; six tests pass.
- [ ] **Commit** after the M gates: `feat(selector): incremental drone frontiers on MapInterface and MapChange`.

### Task 2: Admissible viewpoints and sliced visible-only gain (M)

**Files:** Create `ros2/src/mgg_map_octomap/include/mgg_map_octomap/drone_viewpoints.h`, `ros2/src/mgg_map_octomap/src/drone_viewpoints.cpp`, `ros2/src/mgg_map_octomap/test/test_drone_viewpoints.cpp`. Modify the package `CMakeLists.txt`.

**Interfaces:**
- **Consumes:** Task 1; `mgg_core` `StateVec` and `NoGoZones`.
- **Produces:**
  - `DroneViewpointParams{double band_low_m, band_high_m, dwell_clearance_m = 1.0, vertical_fov_rad, gain_range_m = 6.0;}`;
  - `DroneViewpoint{StateVec state; uint64_t cluster_id; int gain = -1; Eigen::AlignedBox3d dependency;}`;
  - `droneViewpoints(const MapInterface&, const DroneCluster&, const DroneViewpointParams&, const NoGoZones& scouting, const NoGoZones& no_go) -> std::vector<DroneViewpoint>`;
  - `visibleFrontierGain(const MapInterface&, const StateVec& view, const DroneCluster&, const DroneViewpointParams&) -> int`, the complete reference;
  - `GainEvaluation(const DroneViewpoint&, const DroneCluster&)`, with `advance(const MapInterface&, const DroneViewpointParams&, const std::function<bool()>& expired) -> bool`, `complete() const -> bool` and `visible() const -> int`.

- [ ] **Red tests.** Band [1.075, 2.475] m, vertical FOV π/2.

```cpp
// DroneViewpoints.Admission
EXPECT_TRUE(free_in_band); EXPECT_FALSE(unknown_floor); EXPECT_FALSE(unknown_ceiling_within_1m);
EXPECT_FALSE(wall_0_8m); EXPECT_TRUE(wall_1_2m); EXPECT_FALSE(outside_band); EXPECT_FALSE(excluded);
// DroneViewpoints.VisibleOnly65: 33 visible and 32 occluded, interleaved.
EXPECT_EQ(gain, 33); EXPECT_EQ(gain_after_adding_unknown_volume, 33);
// DroneViewpoints.FovAndYaw: the same position at two yaws.
EXPECT_EQ(gain_facing, 20); EXPECT_EQ(gain_facing_away, 0);
// DroneViewpoints.SlicedGainEqualsReference: expired() true after every ray.
EXPECT_FALSE(after_one.complete()); EXPECT_EQ(finished.visible(), reference);
// DroneViewpoints.LCorner
EXPECT_TRUE(endpoint_admissible); EXPECT_FALSE(straight_segment_clear);
```

- [ ] **Run red:** `mt off mgg_map_octomap test_drone_viewpoints 'DroneViewpoints.*'`.
- [ ] **Implement:**
  - Candidates sit at radii 1.5/3/4.5 m and 12 azimuths, yawed toward the cluster.
  - Ground is the highest occupied surface below the candidate, with an observed-free column up to it. z is clamped into the band.
  - A candidate needs a free goal, ≥1.0 m clearance to occupied voxels, observed-free space overhead to 1.0 m, and no exclusion.
  - `dependency` is the box spanning the cluster bounds, the clearance box and the gain-range sphere.
  - Gain counts frontier voxels within 6 m and the FOV, each ray-verified, with no extrapolation.
  - Straight-line feasibility is not a ranking term; EGO and the adapter decide trajectory feasibility.
- [ ] **Run green:** the same command; five tests pass.
- [ ] **Commit** after the M gates: `feat(selector): observed-surface viewpoints and sliced visible gain`.

### Task 3: One selector state machine (M)

**Files:** Create `ros2/src/mgg_map_octomap/include/mgg_map_octomap/drone_selector.h`, `ros2/src/mgg_map_octomap/src/drone_selector.cpp`, `ros2/src/mgg_map_octomap/test/test_drone_selector.cpp`. Modify the package `CMakeLists.txt`.

**Interfaces:**
- **Consumes:** Tasks 1–2; C2 `LocalStatus`.
- **Produces:**
  - `DroneSelectorParams{DroneViewpointParams viewpoint; double handover_distance_m, retire_radius_m = 1.0, v_max_mps, yaw_rate_max_rps, deadline_ms = 80;}`;
  - `SelectorReport{LocalStatus status; std::string reason; uint64_t map_revision; std::vector<Eigen::AlignedBox3d> pending_regions; int empty_cycles; bool complete; uint64_t goal_id; std::optional<DroneViewpoint> commitment;}`;
  - `SelectorAnswer{std::optional<DroneViewpoint> goal; uint64_t goal_id; SelectorReport report;}`;
  - `DroneSelector(const DroneSelectorParams&)`, with:
    - `cycle(const MapInterface&, const MapChange&, const StateVec&, double now_s, const std::function<bool()>& expired) -> SelectorReport`;
    - `answer(const MapInterface&, const StateVec&, bool continuation, double now_s) -> SelectorAnswer`;
    - `setExclusions(const NoGoZones& scouting, const NoGoZones& no_go) -> void`;
    - `resetSession() -> void`;
  - `droneDone(std::optional<int> aerial, std::optional<int> scouting, int empty_cycles, bool pending) -> bool`.

- [ ] **Red tests.** Use a controllable clock. A and B both have positive gain; the continuation pose is 4.0 m from A; handover distance is 4.9 m.

```cpp
// DroneSelector.Retirement: unchanged scans.
EXPECT_EQ(first.goal->state, A); EXPECT_NE(continuation.goal->state, A); EXPECT_FALSE(only_A_continuation.goal);
// DroneSelector.CommitmentHolds
EXPECT_EQ(after_better_candidate.goal_id, committed.goal_id);
// DroneSelector.Pending: A's dependency is pending, no other candidate.
EXPECT_FALSE(answer.goal); EXPECT_EQ(answer.report.status, LocalStatus::kWaitingForMap);
// DroneSelector.PendingElsewhere (C10): region R is re-dirtied beyond budget every cycle; B is clear of R.
EXPECT_EQ(answer.goal->state, B); EXPECT_EQ(answer.report.status, LocalStatus::kMoving);
EXPECT_EQ(no_local_target_count_over_20_cycles, 0);
// DroneSelector.PoseJump: a 15 m teleop jump.
EXPECT_FALSE(after_jump.report.commitment);
// DroneSelector.Done
EXPECT_FALSE(droneDone(std::nullopt, 0, 3, false)); EXPECT_FALSE(droneDone(0, std::nullopt, 3, false));
EXPECT_FALSE(droneDone(0, 0, 2, false)); EXPECT_FALSE(droneDone(0, 0, 3, true)); EXPECT_TRUE(droneDone(0, 0, 3, false));
```

- [ ] **Run red:** `mt off mgg_map_octomap test_drone_selector 'DroneSelector.*'`.
- [ ] **Implement:**
  - **Budget:** the deadline covers frontier, candidate and gain work; unfinished `GainEvaluation`s persist and are never ranked.
  - **Status, in order:** valid commitment or evaluated candidate → `kMoving`; any pending region → `kWaitingForMap`; frontiers without an admissible candidate → `kBlocked`; else `kNoLocalTarget`. Candidates whose `dependency` intersects a pending region are skipped.
  - **Score and commitment:** `gain / max(0.1, d/v_max + |wrapped Δyaw|/yaw_rate_max)`. A better score never replaces the commitment; invalidation drops it at once; arrival within 1.0 m retires it.
  - **Continuation:** retires a still-valid goal only within `handover_distance_m`. It scores from the outgoing endpoint and yaw, excluding that cluster and endpoints within 1.0 m (`EGO_NO_REPLAN_M`, `adapters/ego_route.py`). The retirement holds until those frontier voxels vanish or new visible ones appear; a new cluster id alone does not lift it.
  - **Counters:** `empty_cycles` counts complete timer cycles only; `goal_id` increments per new commitment; `resetSession` clears commitment and retirements.
- [ ] **Run green:** the same command; six tests pass.
- [ ] **Commit** after the M gates: `feat(selector): pending-aware commitment and retirement`.

### Task 4: Identified drone request wire, C6a (M)

**Files:**
- Create `ros2/src/mgg_msgs/srv/PciIdentifiedTrigger.srv`, `ros2/src/mgg_msgs/msg/IdentifiedPath.msg`, `ros2/src/mgg_pci/test/test_pci_identity.cpp`.
- Modify `ros2/src/mgg_msgs/srv/PlannerSrv.srv`, `ros2/src/mgg_msgs/CMakeLists.txt`, `ros2/src/mgg_pci/include/mgg_pci/pci_node.h`, `ros2/src/mgg_pci/src/pci_node.cpp`, `ros2/src/mgg_pci/CMakeLists.txt`.

**Interfaces:**
- **`PlannerSrv`:**
  - the request gains `string session_id`, `string request_id`, `bool continuation`;
  - the response gains `string session_id`, `string request_id`, `uint64 goal_id`.
- **`PciIdentifiedTrigger`:**
  - request: `string session_id`, `string request_id`, `bool continuation`;
  - response: `bool success`, `string message`, `string request_id`.
- **`IdentifiedPath`:** `std_msgs/Header header`, `geometry_msgs/PoseStamped[] poses`, `string session_id`, `string request_id`, `uint64 goal_id`, `bool continuation`. Its `header` and `poses` match `nav_msgs/Path`, so `planner_path` reads it unchanged, and it adds no package dependency.
- **PCI:**
  - `struct PlanIdentity{std::string session_id; std::string request_id; bool continuation = false;}`;
  - services `pci_trigger_identified` and `pci_replan_identified`, with the semantics of `pci_trigger` and `pci_replan`;
  - topic `command_path_identified`, QoS 1 transient-local;
  - `statusJson(state, stamp_ns, reason, const PlanIdentity&)` adds `session_id` and `request_id`.
- The Trigger services keep their behaviour and clear the identity.

- [ ] **Red tests.** A fake `mggplanner` service and subscription capture traffic.

```cpp
// PciIdentity.ForwardsIdentityToPlanner
EXPECT_EQ(planner_req.session_id, "s1"); EXPECT_EQ(planner_req.request_id, "7"); EXPECT_TRUE(planner_req.continuation);
// PciIdentity.PublishesIdentifiedPath
EXPECT_EQ(ipath.request_id, "7"); EXPECT_EQ(ipath.goal_id, planner_res.goal_id); EXPECT_EQ(ipath.poses.size(), path.poses.size());
// PciIdentity.DropsSupersededResponse: an s1 response delayed past an s2 trigger.
EXPECT_EQ(count_published_with_session("s1"), 0);
// PciIdentity.RetryKeepsLatestIdentity: a backoff retry after an empty plan.
EXPECT_EQ(retry_req.request_id, "7"); EXPECT_FALSE(retry_req.continuation);
// PciIdentity.LegacyTriggerUnchanged
EXPECT_TRUE(planner_req.session_id.empty()); EXPECT_EQ(command_path_count, 1);
```

- [ ] **Run red:** `mt off mgg_pci test_pci_identity 'PciIdentity.*'`.
- [ ] **Implement:**
  - Store the identity under `mutex_` before `planAndPublish`. `requestPlan` copies it into the request.
  - A response whose `session_id` differs from the current identity is discarded before publication.
  - `publishPath` publishes `command_path` and, when a session is set, also `command_path_identified`.
  - Retries and timer-driven plans reuse the latest identity with `continuation=false`.
- [ ] **Run green:** the new test plus `mt off mgg_pci test_pci_deadlock 'Pci*'`.
- [ ] **Commit** after the M gates: `feat(pci): identified drone requests and paths`.

### Task 5: ROS driver with typed, identified status (M)

**Files:** Create `ros2/src/mgg_ros/include/mgg_ros/drone_selector_driver.h`, `ros2/src/mgg_ros/src/drone_selector_driver.cpp`, `ros2/src/mgg_ros/test/test_drone_selector_driver.cpp`. Modify `ros2/src/mgg_ros/CMakeLists.txt`, `ros2/src/mgg_ros/include/mgg_ros/planner_node.h`, `ros2/src/mgg_ros/src/planner_node.cpp`.

**Interfaces:**
- **Consumes:** C1/C1a/C2a, Task 3.
- **Produces:**
  - `SelectorRequest{std::string session_id; std::string request_id; bool continuation;}`;
  - `DroneSelectorDriver(rclcpp::Node&, const std::string& planning_frame, const DroneSelectorParams&, const RollingWindowParams&)`, which owns the `RollingVoxelMap`;
  - callbacks `onScanPoints(sensor_msgs::msg::PointCloud2::ConstSharedPtr)`, `onScanOrigin(geometry_msgs::msg::PointStamped::ConstSharedPtr)`, `onOdometry(nav_msgs::msg::Odometry::ConstSharedPtr)`;
  - `tick(const rclcpp::Time&)`;
  - `setExclusions(const NoGoZones& scouting, const NoGoZones& no_go)`;
  - `answer(const StateVec&, const SelectorRequest&, const rclcpp::Time&) -> SelectorAnswer`.
- **Publishes:** `mgg_msgs/msg/LocalPlannerStatus` on `viewpoint_selector/status` (resolving to `/<robot>/mgg/viewpoint_selector/status`). The status carries the latest accepted `session_id`/`request_id`.

- [ ] **Red tests.**

```cpp
// DroneSelectorDriver.ScanPairing: each case starts from an empty map.
EXPECT_EQ(unpaired.map_revision, 0u); EXPECT_EQ(wrong_frame.map_revision, 0u);
EXPECT_EQ(unpaired.status, "waiting_for_map"); EXPECT_NE(wrong_frame.reason.find("frame"), std::string::npos);
EXPECT_GT(paired.map_revision, 0u);
// DroneSelectorDriver.LiveExclusions: through PlannerNode::onScoutingExclusions, then TTL lapse via refreshScoutingExclusions.
EXPECT_FALSE(after_callback.goal); EXPECT_EQ(status.reason, "commitment_invalidated");
EXPECT_EQ(status.session_id, "s1"); EXPECT_EQ(status.request_id, "3");
// DroneSelectorDriver.SessionReset
EXPECT_FALSE(after_s2.report.commitment); EXPECT_EQ(status.session_id, "s2");
```

- [ ] **Run red:** `mt off mgg_ros test_drone_selector_driver 'DroneSelectorDriver.*'`.
- [ ] **Implement:**
  - **Scans:** pair by exact stamp, queue depth 10, drop after 0.5 s; reject a wrong frame. Scans are queued and integrated inside the timed 100 ms cycle.
  - **Odometry:** missing or stale odometry gives waiting.
  - **Construction and locking:** construct only for aerial v2. Lock order is planner mutex, then driver mutex; the timer never takes the planner mutex.
  - **Sessions:** a new `session_id` calls `resetSession`.
  - **Exclusions:** `PlannerNode` calls `setExclusions(scouting_zones_, no_go_)` after accepted changes in `onScoutingExclusions`, `refreshScoutingExclusions`, `onNoGoZones` and `onNoGoDiscs`.
  - **Status:** invalidation publishes immediately, keeping its original stamp while the reason persists; heartbeat at 1 Hz.
- [ ] **Run green:** the same command.
- [ ] **Commit** after the M gates: `feat(ros): typed session-scoped drone selector driver`.

### Task 6: v2 drone plan requests and temporary far chains (M)

**Files:** Create `ros2/src/mgg_ros/src/drone_plan_request.cpp`, `ros2/src/mgg_ros/test/test_drone_plan_request.cpp`. Modify `ros2/src/mgg_ros/CMakeLists.txt`, `ros2/src/mgg_ros/include/mgg_ros/planner_node.h`, `ros2/src/mgg_ros/src/planner_node.cpp`, `ros2/src/mgg_ros/test/test_planner_node.cpp`.

**Interfaces:**
- **Consumes:** Tasks 4–5; the existing `onPlanRequestImpl`, `refreshTour`, `runGlobalPlanner`, `connectStateToGraph`, `addFlownBreadcrumbs`, and `kStatusNotReady`/`kStatusNoPath`/`kStatusComplete`.
- **Produces:**
  - `PlannerNode::answerDronePlanRequest(const std::shared_ptr<mgg_msgs::srv::PlannerSrv::Request>&, std::shared_ptr<mgg_msgs::srv::PlannerSrv::Response>&) -> bool`;
  - `PlannerNode::exportSelectorFrontiersTick() -> void`.
- Every response echoes `session_id`/`request_id`. `goal_id` comes from the driver's one counter, used for both local and far answers.

- [ ] **Red tests.** Use the existing non-ROS-map `PlannerNodeTest` fixture and a MOLA fixture with no snapshot.

```cpp
// DronePlanRequest.LocalWithoutGlobalMap
EXPECT_EQ(res.status, FORWARD); EXPECT_EQ(res.path.size(), 2u);
EXPECT_EQ(res.session_id, req.session_id); EXPECT_EQ(res.request_id, req.request_id); EXPECT_GT(res.goal_id, 0u);
// DronePlanRequest.FarChain: a 45 m observed graph/trail route.
EXPECT_NEAR(route_length_m, 20.0, 0.25); EXPECT_GT(res.path.size(), 2u);
// DronePlanRequest.UnavailableCoverage
EXPECT_NE(res.status, PlannerNode::kStatusComplete); EXPECT_EQ(status.status, "no_local_target");
// DronePlanRequest.V2Bypass
EXPECT_EQ(lattice_builds, 0); EXPECT_EQ(lifted_targets, 0); EXPECT_EQ(reach_rejects, 0);
// DronePlanRequest.VerticalProgress
EXPECT_TRUE(vertical_2m_is_progress); EXPECT_FALSE(vertical_0_1m_is_progress);
```

- [ ] **Run red:** `mt on mgg_ros test_drone_plan_request 'DronePlanRequest.*'`; `mt on mgg_ros test_planner_node 'PlannerNodeTest.DroneV2*'`.
- [ ] **Implement:**
  - **Branch:** the v2 aerial branch comes after the existing flight/odometry readiness checks in `onPlanRequestImpl`.
  - **Local answer:** `[pose, viewpoint]`.
  - **No local goal (pending or not):**
    - try a far chain: the existing tour/global graph/trail route, truncated by interpolation at 20 m;
    - with no route, waiting returns `kStatusNotReady` and anything else `kStatusNoPath`.
  - **Frontier export:** every 2 s, export validated viewpoints as own frontier vertices: 3 m merge radius; gain `max(visible * unknown_voxel_gain, tour.min_cluster_gain)`. Unlinkable exports stay pending.
  - **v2 bypasses:** v2 only bypasses lifted targets, `capTourCostsByReach`, `biasAerialTourCosts`, `aerialFleetFront`, the exploration lattice and volumetric gain.
  - **Done:** counts are unavailable, so the response is never `kStatusComplete`.
  - **Progress:** aerial v2 uses 3D endpoint progress. D3 objective routing is unchanged.
- [ ] **Run green:** both commands; the legacy suites pass.
- [ ] **Commit** after the M gates: `feat(planner): identified v2 drone requests and temporary far chains`.

### Task 7: Activation and packaging, with a temporary lane pin (S)

**Files:** Modify `deploy/mgg/fleet.launch.py`, `deploy/mgg/robot.launch.py`, `deploy/docker/Dockerfile.mgg`, `deploy/docker/Dockerfile.sim`, `deploy/docker/Dockerfile.robot-ros2`, `deploy/compose/docker-compose.yml`, `tests/deployment/test_mgg_launch.py`. Create `tests/deployment/drone_selector_image_smoke.py`.

**Interfaces:**
- **Consumes:** C3 resolver; `DroneConfig`, `DWELL_CLEARANCE_M`, `SCOUT_BAND_MARGIN_M`; `adapters.ego_route.lookahead_distance_m`.
- **Produces:** `viewpoint_selector_overrides(drone) -> dict`.
- **C7a pin:** `MGG_REV` in the three Dockerfiles is set temporarily to the reviewed MGG lane-branch SHA containing Tasks 4–6, recorded in the commit message. Task 12 replaces it.

- [ ] **Red tests:**

```python
# test_selector_merged_activation, parameterized legacy/v2
assert drone["exploration_architecture"] == configured == ground["exploration_architecture"]
# test_selector_parameters
assert drone["viewpoint_selector.dwell_clearance_m"] == 1.0
assert drone["viewpoint_selector.band_low_m"] == pytest.approx(0.8 + 0.125 + 0.15)
assert drone["viewpoint_selector.band_high_m"] == pytest.approx(2.5 + 0.125 - 0.15)
assert drone["viewpoint_selector.handover_distance_m"] == lookahead_distance_m(cruise) + 0.5
assert ("scan_points", "/robot_4/scan/points_odom") in remaps
# test_selector_image_pins_match
assert len(set(mgg_revs)) == 1 and mgg_revs[0] != "9494a98c4e47bd341bb9859ab2d604c415aba1b8"
```

- [ ] **Run red:** `pt tests/deployment/test_mgg_launch.py -k selector`.
- [ ] **Implement:**
  - **Launch:** remove the aerial legacy override. Map the 20×20×8 m / 0.2 m / follow-vertical, band, clearance, cruise and yaw-rate parameters.
  - **MGG image:** add `COPY adapters/ego_route.py /app/adapters/` and the matching compose mount, as for `drone_config.py`.
  - **Smoke script:**
    - every image: imports `adapters.exploration_architecture`, `adapters.ego_route` and `adapters.drone_config`, plus `mgg_msgs.msg.LocalPlannerStatus`, `mgg_msgs.msg.IdentifiedPath` and `mgg_msgs.srv.PciIdentifiedTrigger`, and asserts that `PlannerSrv.Request` has `continuation`;
    - images with `/app/adapters/peer_coordination.py`: also imports `adapters.peer_coordination`;
    - images with `/app/deploy/mgg`: asserts that a v2 drone config yields planner parameter `v2`.
- [ ] **Run green:** the same command, then the image smoke from Task 12 against this pin.
- [ ] **Commit** after the S gates: `feat(deploy): activate and package drone selector (temporary MGG lane pin)`.

### Task 8: Adapter identified wire and session drop (S)

**Files:** Modify `adapters/exploration.py`. Create `adapters/test/test_drone_selector_wire.py`.

**Interfaces:**
- **Consumes:** Task 4 types; C3 resolver.
- **Produces:**
  - `MggExploration.identified: bool`, true for an aerial robot with resolved `v2`;
  - `MggExploration.session_id: str`, a fresh `uuid.uuid4().hex` in `start()`;
  - `MggExploration._identified_request(continuation: bool) -> PciIdentifiedTrigger.Request`, with `request_id` the decimal string of a counter monotonic per session (C2a/C6a wire type is `string` everywhere);
  - `MggExploration.on_identified_path(msg) -> None`.
- When identified, the start/replan clients use `pci_trigger_identified`/`pci_replan_identified` and the path subscription uses `command_path_identified`. The ground and legacy wire is unchanged.

- [ ] **Red tests:** use the existing fake-bridge rig from `adapters/test/test_drone_continuity.py`.

```python
# test_selector_old_session_is_dropped: Stop -> start -> new objective, then a delayed s1 path and status.
assert accepted_old_paths == 0 and ended_by_old_status is False
# test_selector_unissued_request_dropped
assert on_path_calls == 0
# test_selector_lookahead_marks_continuation
assert [r.continuation for r in sent] == [False, True] and int(sent[1].request_id) == int(sent[0].request_id) + 1
# test_selector_legacy_wire_unchanged
assert client_types == {"pci_trigger": "Trigger", "pci_replan": "Trigger"} and subscribed == "command_path"
```

- [ ] **Run red:** `pt adapters/test/test_drone_selector_wire.py -W error::pytest.PytestUnhandledThreadExceptionWarning`.
- [ ] **Implement:**
  - `on_identified_path` drops a foreign `session_id` or an unissued `request_id`, then calls the existing `on_path`.
  - `on_status` ignores JSON whose non-empty `session_id` differs.
  - `_lookahead_tick` sends `continuation=True`.
  - Update the `_fence_lookahead` docstring: the identity now travels on the wire. The producer cancel/drain fence is kept, because it stops stale planning work.
- [ ] **Run green:** the same command plus `pt adapters/test/test_drone_continuity.py`.
- [ ] **Commit** after the S gates: `feat(adapter): identified drone requests and old-session drop`.

### Task 9: Early handover with freshness and retries (S)

**Files:** Modify `adapters/exploration.py`, `adapters/adapter_sim/drone_bridge.py`, `adapters/test/test_drone_continuity.py`, `adapters/test/test_drone_bridge.py`, `docs/operations/drone-scout.md`.

**Interfaces:**
- **Consumes:** Task 8; C2a.
- **Produces:**
  - `MggExploration.on_selector_status(message) -> None`, with the retained invalidation key `(session_id, stamp)`;
  - `DroneBridge.lookahead_route(self, early: bool = False) -> EgoRoute | None`.
- Existing `_fence_lookahead`, `_on_lookahead_path`, `planner_path` and `follow_path(continues=)` stay authoritative.

- [ ] **Red tests:**

```python
# test_selector_retry_preserves_freshness: stale odom, then unavailable service, then recovery.
assert stale_requests == unavailable_requests == 0 and pending_invalidation is not None
assert recovered_requests == 1 and repeated_status_requests == 0
# test_selector_early_handover
assert continuations == 1 and cancels == [] and not held
# test_selector_l_corner
assert cut_distance_before_wall == pytest.approx(1.0, abs=0.1)
assert short_route_refused and not short_route_flown
```

- [ ] **Run red:** `pt adapters/test/test_drone_continuity.py adapters/test/test_drone_bridge.py -k selector -W error::pytest.PytestUnhandledThreadExceptionWarning`.
- [ ] **Implement:**
  - `early=True` bypasses only the final-leg, minimum-speed and distance triggers. `_speed_mps(now) is None` still refuses.
  - Check `replan_client.service_is_ready()` before consuming route eligibility.
  - Clear an invalidation only after a successful `call_async` or after supersession.
  - On a call exception, restore eligibility. On a failed reply, re-arm only after the cancel/drain fence completes.
  - Deduplicate by the original stamp.
  - Document the L-corner cut/refusal in `docs/operations/drone-scout.md`.
- [ ] **Run green:** the same command, including the service-exception, EGO-not-ready and failed-reply subcases.
- [ ] **Commit** after the S gates: `feat(adapter): retry-safe early drone handover`.

### Task 10: Native selector events, C4a (M + S)

**Files:** M: modify `ros2/src/mgg_ros/src/drone_selector_driver.cpp`, `ros2/src/mgg_ros/src/drone_plan_request.cpp`, `ros2/src/mgg_ros/test/test_drone_selector_driver.cpp`, `ros2/src/mgg_ros/test/test_drone_plan_request.cpp`. S: modify `adapters/exploration.py`, `adapters/test/test_exploration.py`.

**Interfaces:**
- **Consumes:** C4 `explorationEventLine`, `emit_event`, `capture_events`, `validate_event`.
- **Payloads** (required fields first, then optional extras):

| Kind | Required fields | Optional extras | Emitted by |
|---|---|---|---|
| `selector_cycle` | `duration_ms`, `outcome` (`goal` \| `no_goal` \| `waiting_for_map`), `goal_id` (null without a goal), `map_revision`, `session_id` | `request_id`, `measured_scope="scan_integration+frontiers+candidates+selection"`, `pending_regions`, `complete` | the driver, each timed cycle |
| `selector_status` | `status`, `reason`, `map_revision`, `session_id`, `request_id`, `stamp` | `coverage_available`, `scouting_available`, `reachability_available`, all `false` | the driver, with each status publication |
| `selector_request` | `request_id`, `session_id`, `continuation`, `pose{x,y,z,yaw}`, `stamp` | – | `answerDronePlanRequest`, before selection |
| `handover` | `goal_id` (`IdentifiedPath.goal_id`), `phase` (`started` \| `reached` \| `failed` \| `cancelled`), `route_length_m`, `session_id` | `outgoing_request_id`, `incoming_request_id`, `outcome` (`accepted` \| `rejected`) | the adapter, at route start and controller result |

- For aerial v2 the adapter emits `handover` instead of the legacy `goal`.

- [ ] **Red tests:**

```python
# test_selector_native_evidence
assert {e["kind"] for e in events} >= {"handover"} and all(validate_event(e) for e in events)
assert [h["phase"] for h in handovers] == ["started", "reached"] and handovers[0]["goal_id"] == ipath_goal_id
assert handovers[0]["route_length_m"] == pytest.approx(route_length)
# test_selector_v2_drone_has_no_goal_kind
assert [e for e in events if e["kind"] == "goal"] == []
# test_selector_legacy_no_native_events
assert [e for e in events if e["kind"] in SELECTOR_KINDS] == []
```

```cpp
// DroneSelectorDriver.NativeEvents
EXPECT_EQ(cycle["outcome"], "goal"); EXPECT_EQ(cycle["goal_id"], answer.goal_id);
EXPECT_EQ(cycle["map_revision"], measured_revision); EXPECT_DOUBLE_EQ(cycle["duration_ms"], timed_ms);
// DronePlanRequest.SelectorRequestEvent
EXPECT_EQ(event["request_id"], req.request_id); EXPECT_EQ(event["continuation"], req.continuation);
```

- [ ] **Run red:** `pt adapters/test/test_exploration.py -k selector -W error::pytest.PytestUnhandledThreadExceptionWarning`; `mt off mgg_ros test_drone_selector_driver 'DroneSelectorDriver.NativeEvents'`; `mt on mgg_ros test_drone_plan_request 'DronePlanRequest.SelectorRequestEvent'`.
- [ ] **Implement** through the p0 helpers only. Emit no `reachable_frontiers` and no free-text lines. `duration_ms` is the measured cycle itself, never a value copied from a throttled status.
- [ ] **Run green:** all three commands.
- [ ] **Commit** after the respective gates: `feat(evidence): native selector cycle, status, request and handover events`.

### Task 11: Selector replay runner and recorded inputs, C4b/C5 (M + S)

**Files:** M: create `ros2/src/mgg_ros/test/selector_replay.cpp`, `ros2/src/mgg_ros/test/test_selector_replay.cpp`; modify `ros2/src/mgg_ros/CMakeLists.txt` and `ros2/src/mgg_ros/package.xml` (`<test_depend>rosbag2_cpp</test_depend>`, `<test_depend>rosbag2_storage_mcap</test_depend>`). S: modify `tools/sim_trial_recorder.py` and `tests/deployment/test_replay_bundle.py`.

**Interfaces:**
- **Executable:** `mgg_selector_replay --manifest FILE --component selector --output FILE`, at `$MGG_WS/build/mgg_ros/mgg_selector_replay`.
- **Inputs:** bag topics; `selector_request` events in the order `export_replay_bundle` writes them (p0 Task 6b: by sim `stamp`, `(boot,seq)` only for same-process ties, stable archive order across processes); the runner never re-sorts.
- **Production path:** inputs are driven through Task 5's `DroneSelectorDriver` callbacks, `tick(bag_time)` and `answer`.
- **Records:** C5 cycle records and a summary carrying `load_ms`. `measured_scope="scan_integration+frontiers+candidates+selection+answer"`.
- **S:** aerial `replay_topics` adds `/<robot>/mgg/scouting_exclusions`, `/<robot>/mgg/no_go_zones` and `/<robot>/mgg/no_go_discs`.

- [ ] **Red tests:**

```python
# test_replay_topics_aerial_selector_inputs
assert {"/robot_4/scan/points_odom", "/robot_4/scan/origin_odom", "/robot_4/odom",
        "/robot_4/mgg/scouting_exclusions", "/robot_4/mgg/no_go_zones", "/robot_4/mgg/no_go_discs"} <= set(replay_topics("robot_4", aerial=True))
```

```cpp
// SelectorReplay.RequestDrivenSelection
EXPECT_EQ(answer_calls, recorded_selector_requests); EXPECT_NE(first_goal_id, continuation_goal_id);
EXPECT_EQ(digests_run1, digests_run2);
// SelectorReplay.ProtocolAndScope
EXPECT_TRUE(schema_valid); EXPECT_TRUE(summary.contains("load_ms")); EXPECT_EQ(consumed_input_ids, recorded_input_ids);
// SelectorReplay.MissingRequestsFail
EXPECT_NE(exit_code, 0); EXPECT_NE(stderr_text.find("selector_request"), std::string::npos);
// SelectorReplay.PendingIsIncomplete
EXPECT_FALSE(pending_record.complete);
```

- [ ] **Run red:** `pt tests/deployment/test_replay_bundle.py -k selector`; `mt off mgg_ros test_selector_replay 'SelectorReplay.*'`.
- [ ] **Implement:**
  - **Exclusions:** rebuild both `NoGoZones` from the recorded PoseArrays with the planner's rules (`z` is the reach; no-go radius plus half the body width from the manifest config). Apply the scouting TTL in bag time; that equivalence is disclosed in the record.
  - **Timing:** a 100 ms period includes every operation in it, cold allocations included. Deserialization counts toward `load_ms` only.
  - **Ordering:** a request that lands between ingestion and revalidation sees waiting; it is never reordered.
- [ ] **Run green:** both commands.
- [ ] **Commit** after the respective gates: `test(selector): recorded inputs and real-request replay`.

### Task 12: Merged pins and authorized acceptance (S + M + E)

**Files:** Modify `deploy/docker/Dockerfile.mgg`, `deploy/docker/Dockerfile.sim`, `deploy/docker/Dockerfile.robot-ros2`, `docs/operations/acceptance-log.md`.

**Interfaces:**
- **Consumes:** C4a exporter, C5 Orin harness, p0 scorer, C8 config, Tasks 1–11.
- **Pin:** `MGG_REV` moves from the Task 7 lane SHA to the reviewed merged MGG commit (p1a + p1b + required p0); `test_selector_image_pins_match` still holds. Record that SHA in the log. Any p1a Nav2 image pin is reconciled at merge.

- [ ] **Pin and gates:** update the pins; run `pt tests/deployment/test_mgg_launch.py -k selector` and all S/M/E gates.
- [ ] **Image smoke (no sim stack):**

```bash
docker build -f deploy/docker/Dockerfile.mgg -t swarmdeck-mgg:p1b-smoke .
docker build -f deploy/docker/Dockerfile.sim -t swarmdeck-sim:p1b-smoke .
docker build -f deploy/docker/Dockerfile.robot-ros2 -t swarmdeck-robot:p1b-smoke .
for image in swarmdeck-mgg:p1b-smoke swarmdeck-sim:p1b-smoke swarmdeck-robot:p1b-smoke; do
  docker run --rm --network none --entrypoint bash -v "$PWD/tests/deployment/drone_selector_image_smoke.py:/tmp/smoke.py:ro" "$image" -lc 'source /opt/ros/$ROS_DISTRO/setup.bash; for f in /opt/mgg/ros2/install/setup.bash /opt/swarmdeck-mgg-msgs/setup.bash; do test -f "$f" && source "$f"; done; PYTHONPATH=/app:$PYTHONPATH python3 /tmp/smoke.py'
done
```

Expected: exit 0 for all three images. These tags are for the smoke only; acceptance rebuilds the compose images through `--build`.

- [ ] **Authorized acceptance (C8):**

```bash
for n in 1 2 3; do
  RUN="sessions/sim-trials/p1b-acc-$n"
  python3 tools/sim_trial.py run --scenario configs/5robot_subt_drone_v2.yaml --build --minutes 15 --label "p1b-acc-$n"
  python3 tools/replay_bundle.py "$RUN" --robot robot_4 --output "$RUN/replay-robot_4"
  python3 tools/exploration_score.py "$RUN" --output "$RUN/exploration-score.json"
  python3 scripts/drone_run_report.py judge "$RUN" --drone robot_4 --ground robot_0 robot_1 robot_2 robot_3
done
# On the identified Orin, for each n:
python3 tools/orin_replay.py --manifest "$RUN/replay-robot_4/manifest.json" --runner selector="$MGG_WS/build/mgg_ros/mgg_selector_replay" --output "$RUN/orin-selector.json" --require-orin
```

Each run passes when, for robot_4:
- `score["start_departure_s"]["value"] <= 30`;
- `score["revisit_first_visit_60s"]["value"] <= 0.15`;
- there are 0 collisions and no teleop;
- the Orin selector maximum is ≤100 ms in every scenario.

Missing evidence counts as failure. The supervisor signs the amendment-aware acceptance; a failure blocks Task 13.
- [ ] **Commit** after review: `docs: pin merged selector images and record phase 1b acceptance`.

### Task 13: Delete the accepted legacy aerial exploration (M + S)

**Files:**
- M: modify `ros2/src/mgg_ros/include/mgg_ros/planner_node.h`, `ros2/src/mgg_ros/src/planner_node.cpp`, `ros2/src/mgg_ros/test/test_planner_node.cpp`, `ros2/src/mgg_ros/test/test_drone_plan_request.cpp`, `ros2/src/mgg_ros/src/conversions.cpp`, `ros2/src/mgg_core/include/mgg_core/tour_costs.h`, `ros2/src/mgg_core/src/tour_costs.cpp`, `ros2/src/mgg_core/test/test_tour_costs.cpp`, and, for the lifted-target structures, `ros2/src/mgg_core/include/mgg_core/graph_base.h`, `ros2/src/mgg_core/src/graph_manager.cpp`, `ros2/src/mgg_core/src/global_graph.cpp`, `ros2/src/mgg_core/test/test_global_graph.cpp`.
- S: modify `adapters/adapter_sim/drone_bridge.py`, `adapters/test/test_drone_bridge.py`, `adapters/exploration.py`, `adapters/test/test_drone_selector_wire.py`, `docs/operations/drone-scout.md`.

**Interfaces:**
- **Requires:** Task 12's signed acceptance.
- **Behaviour:** aerial robots run the selector whatever the legacy config says, and the aerial adapter always uses the identified wire (C6a); its Trigger/bare-Path branch is deleted. The ground switch is unchanged. The D3 symbols stay as phase-2 debt.

- [ ] **Red tests:** `DronePlanRequest.AcceptedAerialAlwaysSelector`: `EXPECT_TRUE(aerial_legacy_config_runs_selector);`. `test_selector_no_reach_publication`: `assert flight_reach_publications == []`. `test_selector_legacy_wire_unchanged` becomes `test_aerial_always_identified_wire`: with a legacy config, `assert client_types == {"pci_trigger_identified": "PciIdentifiedTrigger", "pci_replan_identified": "PciIdentifiedTrigger"} and subscribed == "command_path_identified"`; ground keeps `Trigger`/`command_path`. Keep the NAVIGATE/RETURN_HOME and D3 regressions.
- [ ] **Run red:** `mt on mgg_ros test_drone_plan_request 'DronePlanRequest.AcceptedAerialAlwaysSelector'`; `pt adapters/test/test_drone_selector_wire.py -k aerial_always_identified_wire`; `pt adapters/test/test_drone_bridge.py -k selector_no_reach_publication -W error::pytest.PytestUnhandledThreadExceptionWarning`.
- [ ] **Delete:**
  - **M:** the exploration lattice/gain/recovery/departure branch, lifted-target structures and readers, `capTourCostsByReach`, `biasAerialTourCosts`, `aerialFleetFront`, and the `onFlightReach` subscription.
  - **S:** `_publish_reach` and `_update_reach`, with their publisher.
  - Remove tests that cover only deleted behaviour.
- [ ] **Run green:** the focused commands and all gates. Then `rg -n 'capTourCostsByReach|liftedPeerFrontiers|lifted_peer_target|biasAerialTourCosts|aerialFleetFront|onFlightReach' ros2/src` in M should find no production match. Re-pin and re-run Task 12 on the deletion diff.
- [ ] **Commit** separately per repo: `refactor: remove accepted legacy aerial exploration`.

## Self-review

- **Coverage:**

  | Spec | Tasks |
  |---|---|
  | §5.1 | 1 (C1a) |
  | §5.2 | 1–2 |
  | §5.3 | 3, 6, 9 |
  | §5.4 | 6, 13, with D3 deferred |
  | §5.5 | 3, 6, 11–12, with D5 withholding done |
  | §3 driver and flight supervisor | 5, 8–9 |
  | §10 | 12–13 under D8 |
  | Contracts | C6a in 4/8; C4a in 10; C4b/C5 in 11; C7a in 7/12; C8 in 12; C9 in D8/12; C10 in 3 |

  Full unamended §5 completion is not claimed.
- **Steps:** every task has its files, interfaces, named assertions, red/green commands and a commit. Nothing was executed while planning.
- **Types:** `MapChange`, `DroneCluster`, `DroneViewpoint.dependency`, `SelectorReport.pending_regions`, `goal_id` (one counter: selector → `PlannerSrv` → `IdentifiedPath` → `handover`), `SelectorRequest`, `PlanIdentity` and `setExclusions(scouting, no_go)` are each spelled one way in every task.
- **Review Focus:** all five lines map to named tests.
- **Proportion:** 13 tasks of about 300 words each; contract prose is referenced by id, not copied.

## Changes in r2

- **F1/C6a:**
  - New Task 4 owns the drone wire: `PlannerSrv` identity fields, `PciIdentifiedTrigger`, `IdentifiedPath` and PCI forwarding. The atomic message is chosen over a companion topic and justified.
  - New Task 8 owns the adapter client.
  - The status now uses C2a, which includes `request_id`.
- **F2/C1a:** the units take `MapInterface` + `MapChange` with the exact `DroneFrontiers::update` signature; there are no cursors. The world-anchored `keyOf` requirement is pinned by `KeysMatchRollingMap`.
- **F3/C4a:** Task 10 has a payload table with p0's required fields, and `handover` carries the goal phases. Aerial v2 stops emitting `goal`.
- **F4/C4b:** the `selector_request` event (Task 10), the aerial exclusion replay topics and the rosbag2 `package.xml` test dependencies (Task 11). The runner moved to `mgg_ros` to drive the production driver.
- **F5/C8/C7a:**
  - the acceptance commands use the v2 config with `--build`, plus the exporter and scorer;
  - the smoke uses `--entrypoint bash`;
  - Task 7 adds a temporary lane pin, and Task 12 the merged pin.
- **F6/C10:** pending work blocks only exhaustion and dependent candidates. `PendingElsewhere` and `BudgetLeavesPending` cover this; scrolled-in space stays honest unknown.
- **F7/C9:** `revisit_first_visit_60s` and `start_departure_s ≤ 30` replace the earlier names.
- **F8:**
  - gain takes a yawed `StateVec` and the FOV params;
  - `GainEvaluation` defines the deadline slicing;
  - the pin test asserts that the pins are equal and differ from the base SHA.
- **F9:** tasks are now about 300 words each, by splitting the wire and adapter work and cutting prose.
- **r1 (kept):** shared map/status/resolver; retirement at `EGO_NO_REPLAN_M`; real exclusion callbacks; verified-only gain; D3/D5/D8 amendments.

The plan is ready for independent review; implementation is not yet authorized.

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
