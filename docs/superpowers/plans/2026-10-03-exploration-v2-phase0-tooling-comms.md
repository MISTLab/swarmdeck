# Exploration v2 Phase 0: Tooling and Communications Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build mesh communications, scoring, replay and closure-verification tooling for exploration v2:
- an ARGoS mesh medium that gates simulated robot-to-robot traffic and feeds the heatmap;
- a native exploration event stream with a run scorer;
- an Orin replay harness;
- Swarm-SLAM closure verification.

**Architecture:**
- **Mesh.** A registered `CMedium` in `libswarmdeck_argos` computes routes on every tick. The bridge forwards them, and one central relay applies a per-pair byte budget to every peer channel.
- **Events and replay.** Planners emit versioned events as log lines, which `sim_trial.py` already archives. Offline tools score the archives and replay recorded inputs through runners owned by each phase.
- **C-SLAM.** This plan adds evidence and a simulation-only injector. The solver is unchanged.

**Tech Stack:** C++17/ARGoS (`ARGOS_REF=90a4c804`), ROS 2 Jazzy/rclpy/rosbag2, GTSAM, Python/pytest, CMake/CTest/colcon, Svelte/TypeScript (Node 22), Docker.

**Spec:** `docs/superpowers/specs/2026-10-03-exploration-architecture-design.md` in SwarmDeck. This plan implements §9.1–9.5, §8.4 and the phase-0 row of §10. Other sections are used for interfaces only.

## Global Constraints

- "No third-party planner code is adopted or copied."
- **Mesh:**
  - It is an ARGoS medium. Its nodes are the robots plus `base_station`. The base sits near the deployment area by default and is configurable.
  - `range_m` defaults to 50; `unlimited` is an option.
  - Link rate falls from 300 Mbps close up to 2 Mbps at `range_m`. Path rate = the minimum link rate ÷ hops.
- **Gating:**
  - Only robot-to-robot traffic is gated: CoverageLink, `peer_poses` and Swarm-SLAM. Operator traffic is not (phase 4).
  - Bandwidth is capped per pair. No queueing or latency.
- **Swarm-SLAM/GNC** is verified, not replaced.
- **Switch:** `exploration_architecture: v2 | legacy`, default `legacy` (C3).
- **Timing** is measured on the Orin only, with no x86 scaling:
  - local planner p95 ≤ 300 ms;
  - selector ≤ 100 ms per cycle (a maximum, not a p95).
- An unknown measurement is `null` with a reason, never 0.
- **Lane process:** worktree, red/green tests, cross-family review, gates. Stage only the listed files.
- **C7a:** `adapters` remains a namespace package; never create `adapters/__init__.py`.
- Planning is read-only in repositories; containers, stacks, Orin and benchbot commands below are for authorized execution, not this revision.

## Review Focus

1. A clock rewind, reconnect or stale connectivity must fail closed, with no old routes or byte credit kept (Tasks 2–3).
2. Shared DDS topics and transient-local C-SLAM history must not bypass the gate (4c).
3. Truncated, escaping or hash-mismatched archives must not produce zero or passing metrics (6a, 7).
4. A gate-rejected closure has no GNC weight, and a first-link ambiguity is not shown as a rejection (10–11).
5. An x86 host, a missing runner or timed loading must not qualify Orin timing (8).

---

## Decisions (implementers do not revisit)

- **Medium:**
  - It is compiled into the existing `libswarmdeck_argos`, because the loop-function slot is taken.
  - ARGoS ignores `library` on media (`CSimulator::InitMedia` only calls `CFactory<CMedium>::New`). The medium registers because the controller and loop-function `library=` load the same module first. Every XML, test XML included, loads it that way.
  - Distance is 3-D.
- **Routing:**
  - Link rate = `300 − 298·d/range_m`.
  - Choose the fewest hops, then the maximum bottleneck rate, then the lexicographic node-ID order.
  - Path rate = bottleneck ÷ hops.
  - A self route has 0 hops, rate 300, and is never charged.
  - `unlimited` makes every pair 1 hop at 300 Mbps.
- **Base station:**
  - The ID `base_station` is reserved.
  - By default it sits at the first robot's surveyed start. `5robot_subt_drone.yaml` sets `[-18.0, 0.0, 0.15]`.
- **Switch:**
  - Gating is on iff the C3 resolver returns `v2`.
  - The budget is bypassed only when `unlimited: true` and `cap_bandwidth: false` are set together.
  - C8: p1a owns creation and the unconditional test of `configs/5robot_subt_drone_v2.yaml`, including `simulation.mesh: {range: unlimited, cap_bandwidth: false}`. Task 1 normalizes `range: unlimited` to the medium's `unlimited=true`; phase 3 compares mesh against unlimited.
- **Budget:**
  - It is per directional pair, shared by all channels, and counts serialized ROS bytes.
  - Credit starts at 0 and accrues `rate_mbps·125000` B per simulated second, capped at 1 s of credit. A message over budget is dropped whole.
  - Drop reasons:
    - `disconnected`;
    - `stale`: the route is more than 1 simulated second past its tick, or 2 s wall have passed since the last snapshot;
    - `budget`;
    - `oversize`: larger than 1 s of credit.
  - A new epoch or a disconnect clears the pair's credit.
- **Telemetry (C4):**
  - Each event is a line containing `SDEVT1 ` followed by compact JSON, ≤ 16 KiB, and parsed anywhere in the line.
  - Envelope: `{"v":1,"kind","robot_id","stamp","wall","boot","seq","payload"}`.
    - `stamp` is in sim seconds, or null. When it is null, the scorer maps `wall` through the recorder's wall→sim pairs.
    - `boot` is a uuid4 hex per process; `seq` counts from 0 per process.
- **Replay inputs:** one rosbag2 (`mcap`) per robot. Inputs outside the sim ROS domain arrive as C4 events.

## Cross-plan contracts (v1 as amended by v2)

Binding source: `docs/superpowers/plans/2026-10-03-exploration-v2-cross-plan-contracts.md`. Contract IDs replace duplicated prose; the following ownership is explicit.

| Contract | Owner/dependency |
|---|---|
| C1/C1a | p1a Task 1: shared `MapInterface`/`MapChange`, stable keys/centres, inclusive bounds, entering slabs; no consumer cursors. p0 does not modify maps. |
| C2/C2a | p1a status message adds `request_id`; Task 7 consumes only required fields. |
| C3 | Task 3 consumes p1a's `adapters/exploration_architecture.py::exploration_architecture(*configs)`; p1b lifts the aerial restriction. |
| C4/C4a | Tasks 6a/7 own the canonical payloads below, emitter/capture and scoring. No `tools.exploration_events` module. |
| C4b/C5a | Task 6b owns recorder/exporter; p1a's native-evidence/replay task extends ground topics, p1b's replay task extends aerial topics and adds its bag dependency. Ground scans require stamped TF, not nonexistent ground `points_odom`. |
| C5 | Task 8 owns harness/protocol; p1a owns `mgg_local_replay`, p1b the actual selector runner, phase 2 the global runner. |
| C6/C6a | Tasks 6b/7 preserve separate session/request identities. p1a owns ground transport; p1b owns PlannerSrv/PCI, identified command paths and adapter clients. |
| C7/C7a | Tasks 4a/6b/11 smoke-test images; Task 11 pins merged MGG, or a documented temporary lane SHA when messages are needed before merge. |
| C8 | p1a owns unconditional unlimited/uncapped config creation and test; Task 1 owns parsing only. |
| C9 | Task 7 owns metric names, geometry and persistence; p1b consumes them unchanged. |
| C10 | Ground/drone producer tasks own region-local pending semantics; p0 reports their statuses without substituting exhaustion. |

### Canonical payload Interfaces (Tasks 6a and 7; C4a)

All native planner payloads include `session_id`; producers may add optional fields. Required fields:

| Kind | Producer | Required fields |
|---|---|---|
| `local_plan` | p1a | `request_id`, `session_id`, `duration_ms`, `outcome` (`path` \| `no_path` \| `waiting_for_map` \| `blocked`), `path_length_m` (null without path), `map_revision` |
| `local_exec` | p1a | `route_id`, `session_id`, `phase` (`started` \| `reached` \| `failed` \| `cancelled`), `route_length_m` |
| `local_status`, `selector_status` | p1a / p1b | C2a: `status` (`moving`, `waiting_for_map`, `no_local_target`, `blocked`), `reason`, `map_revision`, `session_id`, `request_id`, `stamp` |
| `splice` | p1a | `route_id`, `session_id`, `outcome` (`accepted` \| `rejected` \| `broken` \| `deadline_missed`), `deadline_missed` (bool) |
| `selector_cycle` | p1b | `duration_ms`, `outcome` (`goal` \| `no_goal` \| `waiting_for_map`), `goal_id`, `map_revision`, `session_id` |
| `handover` | p1b | `goal_id`, `session_id`, `phase` (`started` \| `reached` \| `failed` \| `cancelled`), `route_length_m`; acceptance fields `outgoing_request_id`, `incoming_request_id`, `outcome` are optional, never terminal success |
| `selector_request` | p1b | `request_id`, `session_id`, `continuation` (bool), `pose`, `stamp` |
| `local_request` | p1a | `request_id`, `session_id`, `continuation` (bool), `pose`, `stamp` |

Request producers capture service-call inputs (including producer-defined mode/objective/guidance data), not service names alone. New-session requests convey Stop/start/new-objective boundaries; feedback is recorded on its topic. Missing inputs make replay incomplete.

**DAG:**
- 1 → 2 → 3 → 4a → 4b → 4c
- 3 → 5
- 3 → 6a → 6b → 8
- 6a → 7
- 9 → 10 → 11
- 4c, 6b and 7 → 11
- 3 also needs p1a's C3 resolver task; native replay acceptance needs both sibling producer/topic-extension tasks, not just 6b.

## Commands

Shell setup: `export PY=/home/beltrame/Projects/swarmdeck/server/.venv/bin/python PYTHONPATH="$PWD/server:$PWD/adapters:$PWD"`.

**S gates:**
- `"$PY" -m pytest -q`
- `"$PY" -m pytest -q tests/deployment autonomy/tests`
- `"$PY" -m pytest -q adapters/test -W error::pytest.PytestUnhandledThreadExceptionWarning`
- `black --check .`
- Task 10 only: `(cd ui && npm test && npm run check)`, on Node 22.

**M gates:**
- `flock /tmp/bb-mgg-gate.lock bash /home/beltrame/Projects/swarmdeck-lanes/_lanes/benchbot/bb-run.sh "$PWD" off test`
- `flock /tmp/bb-mgg-gate.lock bash /home/beltrame/Projects/swarmdeck-lanes/_lanes/benchbot/bb-run.sh "$PWD" on test`

**E gate:** run only when the 1b runner integrates; p0 makes no EGO changes.
`docker run --rm --network none --tmpfs /work:exec -v "$PWD:/src:ro" swarmdeck-drone-deps:jazzy bash -lc 'source /opt/ros/jazzy/setup.bash; cd /work; colcon build --base-paths /src/src --cmake-args -DBUILD_TESTING=ON && source install/setup.bash && colcon test && colcon test-result --verbose'`

**ARGOS:**
`docker build -f deploy/docker/Dockerfile.argos --target build -t swarmdeck-argos-phase0-build . && docker run --rm --network none --entrypoint bash swarmdeck-argos-phase0-build -lc 'ctest --test-dir /src/swarmdeck/argos-build --output-on-failure'`

**CSLAM:**
`docker build -f deploy/docker/Dockerfile.cslam -t swarmdeck-cslam-phase0 . && docker run --rm --network none -v "$PWD/deploy/cslam/tests:/tests:ro" --entrypoint bash swarmdeck-cslam-phase0 -lc 'source /opt/ros/jazzy/setup.bash; source /cslam_ws/install/setup.bash; cmake -S /tests/native -B /tmp/t && cmake --build /tmp/t -j3 && ctest --test-dir /tmp/t --output-on-failure'`

**Rules:**
- A red run must fail the named new assertion or missing symbol, not infrastructure. Green repeats Step 2 unless an additional command is given, with zero failures and no skipped mandatory tests.
- A pass means 0 failures. A missing image or dependency is BLOCKED, not PASS.
- Every Step 5 runs, in order: cross-family review; the S gates, plus M, ARGOS or CSLAM where they apply; `git diff --check`; `git add` of the listed files only; the commit message shown.

---

### Task 1: Mesh medium and scenario configuration

**Files (S):**
- Create:
  - `argos/media/mesh_graph.{h,cpp}`, `argos/media/mesh_medium.{h,cpp}`
  - `argos/tests/test_mesh_graph.cpp`, `argos/tests/test_mesh_medium.cpp`, `argos/tests/mesh_medium_test.argos`
  - `swarmdeck_ros/src/swarmdeck_sim/scenario/mesh_config.py`
- Modify:
  - `argos/CMakeLists.txt`
  - `swarmdeck_ros/src/swarmdeck_sim/scenario/make_argos_session.py::generate_argos_xml`
  - `swarmdeck_ros/src/swarmdeck_sim/test/test_make_argos_session.py`
  - `configs/5robot_subt_drone.yaml`. C8 leaves v2 config creation entirely to p1a, independent of merge order.

**Interfaces (Produces):**
- `struct MeshNode {std::string id; double x, y, z;};`
- `struct MeshRoute {std::string source, destination; bool reachable; uint32_t hops; double rate_mbps;};`
- `double link_rate_mbps(double distance_m, double range_m);`
- `std::vector<MeshRoute> compute_mesh_routes(const std::vector<MeshNode>&, double range_m, bool unlimited);` returns all ordered pairs, self included.
- `class CSwarmdeckMeshMedium : public argos::CMedium`:
  - registered as `mesh_medium`;
  - `Init/Reset/Update/Destroy`;
  - `const std::vector<MeshRoute>& Routes() const`;
  - `uint32_t Tick() const`.
- XML, with no `library` attribute: `<mesh_medium id="mesh" robots="robot_0,…" range_m="50" unlimited="false" cap_bandwidth="true" base_id="base_station" base_position="x,y,z"/>`.
- `mesh_config(config: dict, start_poses: dict[str, dict]) -> dict`:
  - returns `{"range_m","unlimited","cap_bandwidth","base_station":{"id","position"}}`, defaults merged with `simulation.mesh`; C8 `range: unlimited` sets `unlimited=true` (retain default `range_m=50`); reject conflicting `unlimited:false`;
  - raises `ValueError` on a nonfinite or ≤ 0 range, on `cap_bandwidth: false` without `unlimited`, on a malformed position, and on a robot named `base_station`.

- [ ] **Step 1: Write the failing tests.**
  - **CTest `mesh_graph`:**
    - `link_rate`: `(0,50)==300`, `(25,50)==151`, `(50,50)==2`; at 50.001 m, `!reachable`.
    - `multi_hop`: base (0,0,0), A (40,0,0), B (80,0,0). Base→B has `hops==2` and `|rate_mbps−30.8|<1e-9`.
    - `vertical_range`: a 51 m z separation is unreachable.
    - `unlimited`: every distinct pair is 1 hop at 300.
    - `route_tie`: equal-hop candidates choose greater bottleneck; `EXPECT_NEAR(route.rate_mbps,30.8,1e-9)`; equal bottlenecks use lexicographic traversal.
    - `permutation_invariance`: `EXPECT_EQ(routes(permuted),routes(original))`.
  - **CTest `mesh_medium`:** the XML loads the module through `<loop_functions library=…>`. Moving an entity changes `Routes()` on the next tick, and `Reset()` sets `Tick()` to 0.
  - **Pytest:**
    - `test_mesh_config_defaults_to_first_start`: `assert result["base_station"]["position"] == first_start_xyz`.
    - `test_mesh_config_c8_unlimited`: `assert result["unlimited"] is True; assert result["cap_bandwidth"] is False` for the C8 block; contradictory flags raise `ValueError`.
    - `test_mesh_config_subt_base_in_xml`: `'base_position="-18,0,0.15"'` is present, and the element has no `library=`.
    - `test_mesh_config_rejects_invalid_values`: parametrized over −1, nan, `cap_bandwidth:false` alone, and the `base_station` robot ID; each raises `ValueError`.
- [ ] **Step 2: Run red.** `"$PY" -m pytest -q swarmdeck_ros/src/swarmdeck_sim/test/test_make_argos_session.py -k mesh`, then ARGOS.
- [ ] **Step 3: Implement.**
  - Routing: BFS hop layers per source, then best-bottleneck propagation.
  - `Update` samples embodied-entity positions every tick. Do not compute a second graph in the loop function.
- [ ] **Step 4: Run green.** The same commands pass, and the existing ARGoS tests stay green.
- [ ] **Step 5: Commit.** `feat: add registered ARGoS mesh medium`

### Task 2: Versioned bridge connectivity stream

**Files (S):**
- Modify:
  - `argos/loop_functions/swarmdeck_bridge_loop_functions.{h,cpp}`
  - `swarmdeck_ros/src/swarmdeck_sim/nodes/swarmdeck_argos_bridge.py`
  - the other two SDB3 consumers: `argos/tests/test_command_polling.py` (its XML gains the medium) and `tests/integration/run_visual_test.py`
  - `swarmdeck_ros/src/swarmdeck_sim/test/test_argos_bridge_packets.py`
- Create: `swarmdeck_ros/src/swarmdeck_sim/test/test_argos_bridge_mesh.py`

**Interfaces:**
- **Consumes:** Task 1 `Routes()` and `Tick()`.
- **SDB4:** the SDB3 fields, then after the robot blocks `mesh_tick:u32, mesh_json_len:u32, mesh_json:utf8`. Little-endian, ≤ 1 MiB. SDCM2 is unchanged.
- **Bridge:** `ArgosBridge._read_mesh(self, sock, tick: int, ticks_per_second: int) -> dict`.
- **Topic:** `/swarmdeck/mesh_connectivity`, `std_msgs/String`, reliable, volatile, depth 1.
  - Payload: `{"version":1,"epoch":sensor_epoch,"tick","sim_s","range_m","unlimited","cap_bandwidth","base_station":"base_station","routes":[{source,destination,reachable,hops,rate_mbps}]}`.
  - All ordered pairs are present; `hops` is null when unreachable.
  - A v2 startup without the medium fails.

- [ ] **Step 1: Write the failing tests.**
  - `test_sdb4_mesh_after_sensor_blocks`: two robots with lidar and camera.
    - `published["sim_s"]==1.0` at tick 100;
    - base→`robot_1` has `hops==2` and `rate_mbps==pytest.approx(30.8)`;
    - `command_bytes[:5]==b"SDCM2"`.
  - `test_sdb3_is_rejected_not_misparsed`: `assert published == []; assert socket_closed`.
  - `test_mesh_reconnect_and_rewind_change_epoch`: no route from before the reset is published.
  - `test_mesh_rejects_nan_oversize_and_truncation`: nothing is published, and the socket closes.
- [ ] **Step 2: Run red.** `"$PY" -m pytest -q swarmdeck_ros/src/swarmdeck_sim/test/test_argos_bridge_mesh.py swarmdeck_ros/src/swarmdeck_sim/test/test_argos_bridge_packets.py`
- [ ] **Step 3: Implement.** Reuse the existing `sensor_epoch` fence.
- [ ] **Step 4: Run green.** Same command, then ARGOS.
- [ ] **Step 5: Commit.** `feat: publish versioned mesh connectivity from sim bridge`

### Task 3: Pair budget and adapter peer transport

**Files (S):**
- Create:
  - `adapters/mesh_transport.py`, `adapters/test/test_mesh_transport.py`
  - `swarmdeck_ros/src/swarmdeck_sim/nodes/swarmdeck_mesh_relay.py`, `swarmdeck_ros/src/swarmdeck_sim/test/test_mesh_relay.py`
- Modify:
  - `adapters/peer_coordination.py`: transport construction only
  - `adapters/adapter_sim/adapter_sim.py::RobotBridge`
  - `swarmdeck_ros/src/swarmdeck_sim/CMakeLists.txt`
  - `swarmdeck_ros/src/swarmdeck_bringup/launch/session.launch.py`
  - `deploy/compose/docker-compose.yml`

**Interfaces:**
- **Consumes:** C3 `exploration_architecture(*configs)` from `adapters/exploration_architecture.py`, returning `"legacy" | "v2"`; Task 2 snapshots.
- **`fresh_route(snapshot: dict | None, source: str, destination: str, sim_s: float, wall_s: float, received_wall_s: float) -> dict | None`:** returns None when the route is missing or stale.
- **`MeshGate(robot_ids: list[str])`:**
  - `.update(snapshot: dict, wall_s: float) -> None`
  - `.allow(source: str, destination: str, nbytes: int, channel: str, sim_s: float, wall_s: float) -> bool`
  - `.counters() -> dict`, shaped `{src: {dst: {channel: {offered_bytes, delivered_bytes, offered_msgs, delivered_msgs, drops: {reason: n}}}}}`
- **`mesh_topics(self_id: str, robot_ids: list[str], channel: str) -> tuple[str, list[str]]`:** returns `/swarmdeck/mesh/tx/<self_id>/<channel>` and `[/swarmdeck/mesh/rx/<self_id>/<peer>/<channel>, …]`.
- **Channels:** `peer_poses`, `intentions`, `exploration_reports` and `coverage_link`, all `std_msgs/String`. `coverage_link` is an opaque placeholder for phase 3.
- **`MeshRelay` node:** one `MeshGate` for every channel, C-SLAM included (4c). It counts `len(serialize_message(msg))`.
- **Modes:** legacy keeps `/swarmdeck/<channel>`; v2 fails closed until the first snapshot arrives.

- [ ] **Step 1: Write the failing tests.**
  - `test_pair_budget_shared_by_channels`: A→B at 2 Mbps, snapshots at sim/wall 0 and 1.
    - `allow(A,B,200000,"peer_poses",1,1)`
    - `not allow(A,B,50001,"cslam_inter_robot_loop_closure",1,1)`
    - `allow(…50000…)`
    - `not allow(…1…)`
  - `test_oversize_dropped_with_reason_oversize`: 250001 B at 2 Mbps gives `drops["oversize"]==1`.
  - `test_disconnect_clears_credit_and_no_queue`: `assert delivered_after_reconnect == []; assert not gate.allow(A,B,1,"peer_poses",2,2)` before fresh credit accrues.
  - `test_stale_rewind_and_duplicate_tick`:
    - an older epoch is ignored;
    - a duplicate tick adds no credit;
    - sim age 1.001 s, or 2.001 s wall, gives `stale`.
  - `test_unlimited_uncapped_bypass_is_explicit`: unknown IDs are still rejected.
  - `test_legacy_keeps_topics_and_v2_isolates_recipients`: B never receives A→C traffic, and self delivery is not charged.
  - `test_coverage_link_is_opaque`: `assert received.data == sent.data` for an unknown JSON schema; relay does not decode it.
  - `test_relay_routes_real_publish_receive`: fake-ROS publish and receive, not `allow` alone.
- [ ] **Step 2: Run red.** `"$PY" -m pytest -q adapters/test/test_mesh_transport.py swarmdeck_ros/src/swarmdeck_sim/test/test_mesh_relay.py`
- [ ] **Step 3: Implement.** Sim only; operator and local traffic are untouched. Clamp credit to the cap when the rate drops.
- [ ] **Step 4: Run green.** Same command, plus the adapters gate with thread warnings.
- [ ] **Step 5: Commit.** `feat: gate simulated peer channels with shared mesh budgets`

### Task 4a: C-SLAM message overlay in the sim image (C7)

**Files (S):**
- Create: `deploy/docker/build-cslam-msgs.sh` (modelled on `build-ego-msgs.sh`), `tests/deployment/test_cslam_msgs_overlay.py`
- Modify: `deploy/docker/Dockerfile.sim`, `swarmdeck_ros/src/swarmdeck_sim/package.xml`

**Interfaces:**
- The overlay `/opt/swarmdeck-cslam-msgs` is built from `cslam_interfaces` 0e6bb91411796db593c8ce680f382a1f242ab7d9 (`upstream.repos`), with the interface hunks of the `Dockerfile.cslam` patch chain applied in order.
- `Dockerfile.sim` sources it before building `swarmdeck_sim`. No optimizer goes into the sim image.

- [ ] **Step 1: Write the failing tests.**
  - `test_overlay_uses_pinned_revision_and_patch_order`: the revision equals the one in `upstream.repos`, and the patch list is the ordered interface-touching subset of `Dockerfile.cslam`'s `COPY deploy/patches/cslam-*.patch`.
  - `test_overlay_type_hashes_match_peer_image`: `ros2 interface show` gives identical output in both images for `InterRobotLoopClosure`, `PoseGraph`, `OptimizationResult` and `RobotHeartbeat`.
- [ ] **Step 2: Run red.** `"$PY" -m pytest -q tests/deployment/test_cslam_msgs_overlay.py`
- [ ] **Step 3: Implement** the script and the Dockerfile stage.
- [ ] **Step 4: Run green.** Same command, then the smoke test:
  `docker build -f deploy/docker/Dockerfile.sim -t swarmdeck-sim-phase0 . && docker run --rm --network none --entrypoint bash swarmdeck-sim-phase0 -lc 'source /opt/ros/jazzy/setup.bash; source /opt/swarmdeck-cslam-msgs/setup.bash; ros2 interface show cslam_common_interfaces/msg/InterRobotLoopClosure'`
- [ ] **Step 5: Commit.** `build: add C-SLAM message overlay to sim image`

### Task 4b: C-SLAM endpoint audit and directional topic patch

**Files (S):**
- Create:
  - `deploy/patches/cslam-mesh-endpoints.patch`, applied last
  - `deploy/cslam/mesh_endpoints.json`
  - `deploy/cslam/tests/check_mesh_endpoints.py`
  - `tests/deployment/test_cslam_mesh_endpoints.py`
- Modify:
  - `deploy/docker/Dockerfile.cslam`
  - `swarmdeck_ros/src/swarmdeck_peer/launch/peer.launch.py` (mesh parameters)
  - `deploy/cslam/README.md`

**Interfaces:**
- **Manifest entry:** `{message_type, logical_topic, channel, publisher_owner, subscriber_owners, qos, scope: "local"|"operator"|"peer"}`.
  - `channel` is a stable key such as `cslam_inter_robot_loop_closure`.
  - The C-SLAM robot index N maps to `robot_N`.
- **Patched `cslam/mesh_topics.h`:**
  - `std::string mesh_publish_topic(int local_robot, const std::string& logical_topic, bool enabled)`
  - `std::string mesh_receive_topic(int local_robot, int source_robot, const std::string& logical_topic, bool enabled)`
- **Use:** applied at every peer publisher and subscriber, dynamic neighbor subscriptions included.
  - Enabled: volatile QoS.
  - Disabled: byte-identical legacy topics and QoS.
- **Families audited:**
  - heartbeat and epoch fence;
  - descriptors and their request/response pairs, point clouds included;
  - inter-robot closures;
  - neighbors, election and rendezvous;
  - pose graphs;
  - optimization results.

- [ ] **Step 1: Write the failing tests.**
  - `test_manifest_covers_all_peer_endpoints`: every peer `create_publisher`/`create_subscription` in the patched sources has an entry and goes through a helper.
  - `test_audit_rejects_unknown_endpoint`: the failure message contains `file:line`.
  - `test_disabled_keeps_legacy_topics_and_qos`: `assert actual_topics == legacy_topics; assert actual_qos == legacy_qos`.
- [ ] **Step 2: Run red.** `"$PY" -m pytest -q tests/deployment/test_cslam_mesh_endpoints.py`
- [ ] **Step 3: Implement.** The Docker build runs `python3 /tmp/check_mesh_endpoints.py --source /cslam_ws/src/cslam --manifest /tmp/mesh_endpoints.json` and fails on any unknown endpoint.
- [ ] **Step 4: Run green.** Same command, then CSLAM.
- [ ] **Step 5: Commit.** `feat: give C-SLAM peer endpoints directional mesh topics`

### Task 4c: Typed C-SLAM routes through the relay

**Files (S):**
- Modify: `swarmdeck_ros/src/swarmdeck_sim/nodes/swarmdeck_mesh_relay.py`
- Create: `swarmdeck_ros/src/swarmdeck_sim/test/test_mesh_cslam_delivery.py`, with a `unittest` entry point

**Interfaces:**
- **Consumes:**
  - the 4b manifest's `scope=="peer"` entries, with types from `rosidl_runtime_py.utilities.get_message`;
  - the Task 3 `MeshGate`.
- A broadcast is copied to each reachable recipient and charged once per recipient.

- [ ] **Step 1: Write the failing tests.**
  - `test_every_cslam_family_is_disconnected`, parametrized over peer entries:
    - disconnected: `received==[]`;
    - connected: `received==[sent]` and `delivered_bytes==len(serialize_message(sent))`.
  - `test_transient_local_does_not_replay_disconnected_history`: `assert late_subscriber_received == []`.
  - `test_local_and_operator_streams_unchanged`: `assert received_local == sent_local; assert received_operator == sent_operator`.
  - `test_epoch_fence_still_rejects_stale_payload`: `assert adopted_old_epoch == []`.
- [ ] **Step 2: Run red.** `"$PY" -m pytest -q swarmdeck_ros/src/swarmdeck_sim/test/test_mesh_cslam_delivery.py`
- [ ] **Step 3: Implement** the typed routes.
- [ ] **Step 4: Run green.** This real-ROS run is mandatory and must not be skipped:
  `docker run --rm --network none -v "$PWD:/work:ro" -w /work -e ROS_DOMAIN_ID=231 -e SWARMDECK_TEST_REAL_ROS=1 --entrypoint bash swarmdeck-cslam-phase0 -lc 'source /opt/ros/jazzy/setup.bash; source /cslam_ws/install/setup.bash; PYTHONPATH=/work:/work/adapters:/work/swarmdeck_ros/src/swarmdeck_sim/nodes python3 swarmdeck_ros/src/swarmdeck_sim/test/test_mesh_cslam_delivery.py'`
- [ ] **Step 5: Commit.** `feat: route simulated C-SLAM peer traffic through the mesh`

### Task 5: Heatmap feed

**Files (S):**
- Modify:
  - `adapters/network_quality.py`
  - `adapters/adapter_sim/adapter_sim.py::RobotBridge` (today `network_iface: ""`)
  - `server/tests/test_network_grid.py`
- Create: `adapters/test/test_sim_mesh_network.py`

**Interfaces:**
- **Consumes:** Task 3 `fresh_route`.
- **`mesh_network_quality(snapshot: dict | None, robot_id: str, sim_s: float, wall_s: float, received_wall_s: float) -> dict`:**
  - `interface="mesh"`;
  - `quality_pct = 100·min(rate_mbps/300, 1)`, or 0 when disconnected;
  - `rssi_dbm = ping_to_rssi_dbm(quality_pct)`;
  - added keys: `connected_to_base`, `hops`, `rate_mbps`, `source="mesh_medium"`, `epoch` and `tick`.
- In v2, the sim `RobotBridge._network_quality(self, iface)` returns this, and `network_iface="mesh"`. Hardware and legacy are unchanged.

- [ ] **Step 1: Write the failing tests.**
  - `test_mesh_network_base_route_not_nearest_peer`: B reaches the base through A. `hops==2`, `rate_mbps==approx(30.8)` and `quality_pct==pytest.approx(10.2667, abs=1e-3)`.
  - `test_mesh_network_missing_and_stale_is_zero`: `(None,"robot_0",5,5,0)` gives `connected_to_base is False`, `hops is None` and `quality_pct==0.0`.
  - `test_mesh_network_does_not_probe_ping`: ping is patched to raise.
  - `test_network_grid_accepts_mesh_quality_unchanged`: 10.2667 then 0 at the same cell changes the stored value.
- [ ] **Step 2: Run red.** `"$PY" -m pytest -q adapters/test/test_sim_mesh_network.py server/tests/test_network_grid.py`
- [ ] **Step 3: Implement.** `NetworkGridAccumulator` is unchanged.
- [ ] **Step 4: Run green.** Same command.
- [ ] **Step 5: Commit.** `feat: derive simulation network state from mesh routes`

### Task 6a: Event envelope, emitter, transport and p0 producers (C4)

**Files:**
- **S Create:** `adapters/exploration_telemetry.py`, `adapters/test/test_exploration_telemetry.py`, `docs/operations/exploration-v2-events.md`
- **S Modify:**
  - `adapters/exploration.py`: `MggExploration._execute`, `_check_controller_result`, `on_status` and the `timing.finish` call sites
  - `adapters/adapter_sim/adapter_sim.py::_begin_tilt_retreat`
  - `swarmdeck_ros/src/swarmdeck_sim/nodes/swarmdeck_argos_bridge.py`: the rising edge of the aerial `/flight/collision`
  - `swarmdeck_ros/src/swarmdeck_sim/nodes/swarmdeck_mesh_relay.py`
  - `tools/sim_trial.py::Trial.save_logs` and `::analyze`
  - `tests/deployment/test_sim_trial.py`
- **M Create:** `ros2/src/mgg_ros/include/mgg_ros/exploration_event.h`, `ros2/src/mgg_ros/test/test_exploration_event.cpp`
- **M Modify:** `ros2/src/mgg_ros/CMakeLists.txt`

**Interfaces (Produces):**
- **Python API:**
  - `EVENT_PREFIX = "SDEVT1 "`;
  - `emit_event(kind: str, robot_id: str, payload: dict, stamp: float | None) -> None`, which writes one line to stdout, flushed and under a lock;
  - `parse_event_line(line: str) -> dict | None`;
  - `validate_event(event: dict) -> dict`;
  - `capture_events() -> ContextManager[list[dict]]`, the capture fixture, usable from any test directory.
- **C++:** `std::string mgg_ros::explorationEventLine(const std::string& kind, const std::string& robot_id, const nlohmann::json& payload, std::optional<double> stamp_s)`. The caller logs it with `RCLCPP_INFO`.
- **Kinds produced by p0:**
  - `goal` (legacy): `{goal_id: int (controller goal generation), phase: "started"|"reached"|"failed"|"cancelled", reason}`. `succeeded` maps to `reached` and `failed` to `failed`; every other finish is `cancelled`, with the outcome as `reason`.
  - `done`: `{declared: true, state: "complete"}`, from `on_status`.
  - `safety`: `{type: "tilt"|"collision", cause: "unknown"}`.
  - `mesh`: Task 3 `counters()`, every simulated second.
- **Native validation:** enforce the canonical C4a table above, including both request kinds; allow extra fields. Tests import only `adapters.exploration_telemetry`; exporter lives only in Task 6b's module.
- **Archive:** `analyze` extracts the `SDEVT1` lines from `logs/*.log` into `exploration_events.jsonl`, deduplicated by `(robot_id, boot, seq)`.
  - A conflicting duplicate is an error.
  - A truncated last line is counted with a warning; corruption anywhere else fails.

- [ ] **Step 1: Write the failing tests.**
  - `test_emit_and_parse_through_ros_and_docker_prefix`: `assert parse_event_line("2026-10-03T12:00:00Z [node] [INFO]: " + emitted_line)["kind"] == "goal"`.
  - `test_event_identity_and_conflicts`: `assert len(extracted_identical_duplicates) == 1`; conflicting `(robot_id,boot,seq)` raises `ValueError`.
  - `test_c4a_required_fields`: each canonical fixture passes; removing each required field raises `ValueError`; optional extras survive.
  - `test_oversize_event_rejected`: 16385 B raises `ValueError`.
  - `test_goal_events_from_controller_results`: the phases are `["started","reached"]`, collected through `capture_events()`.
  - `test_tilt_and_collision_emit_safety`: `assert [e["payload"]["type"] for e in captured] == ["tilt","collision"]`.
  - `test_archive_extracts_events_and_reports_truncated_tail`: `assert warning_count == 1; assert len(events) == 2`; middle corruption raises `ValueError`.
  - gtest `ExplorationEvent.LineParsesAsEnvelope`: `EXPECT_EQ(parsed["v"],1); EXPECT_EQ(parsed["payload"],input_payload)`.
- [ ] **Step 2: Run red.**
  - `"$PY" -m pytest -q adapters/test/test_exploration_telemetry.py tests/deployment/test_sim_trial.py`
  - M: `flock /tmp/bb-mgg-gate.lock bash /home/beltrame/Projects/swarmdeck-lanes/_lanes/benchbot/bb-run.sh "$PWD" off quick mgg_ros test_exploration_event 'ExplorationEvent.*'` (expect a nonzero test count; zero selected tests is a failure)
- [ ] **Step 3: Implement.** Planning behavior is unchanged.
- [ ] **Step 4: Run green.** Same commands, then the M gates and `"$PY" -m pytest -q tests/deployment/test_drone_run_report.py`.
- [ ] **Step 5: Commit.** S: `feat: versioned exploration event stream`. M: `feat: exploration event line helper`.

### Task 6b: Replay recording and bundle export (C4a/C4b)

**Files (S):**
- Modify: `tools/sim_trial_recorder.py`, `tools/sim_trial.py::Trial.start_recorder`, `deploy/docker/Dockerfile.sim`, `swarmdeck_ros/src/swarmdeck_sim/package.xml`
- Create: `tools/replay_bundle.py`, `tests/deployment/test_replay_bundle.py`

**Interfaces:**
- `replay_topics(robot: str, aerial: bool) -> list[str]` in the recorder, prefixing every relative topic with `/<robot>/`:
  - ground: `scan/points`, `tf`, `tf_static`, `odom` (C5a: sensor-frame scan plus stamped TF/origin);
  - aerial: `scan/points_odom`, `scan/origin_odom`, `odom`;
  - p1a's native-evidence task extends this function with `/<robot>/mgg/global_guidance`, `/<robot>/mgg/no_go_zones` (p1a's remap targets) and `/<robot>/mgg/local_planner/local_path_feedback`; p1b's replay task owns aerial extensions and its package bag-reader dependency (C4b).
- Record serialized messages/types/stamps in `recorder/replay/<robot>/` with `rosbag2_py.SequentialWriter`, `storage_id="mcap"`; transient-local TF/guidance must include initial latched values.
- `export_replay_bundle(run: Path, robot: str, output: Path) -> Path` writes Task 8's hashed manifest/bag/events. CLI: `python3 tools/replay_bundle.py <run> --robot R --output DIR`.
- Merge C4a events chronologically by sim `stamp`; resolve null stamps with recorder wall→sim pairs. Use `(boot,seq)` for same-process ties, stable archive order across simultaneous processes, never UUID order as chronology. Unmappable clocks fail export; resets stay separate sessions. Service inputs come from `local_request`/`selector_request`.

- [ ] **Step 1: Write failing tests.**
  - `test_replay_topics_per_robot_type`: `assert ground == expected_ground; assert aerial == expected_aerial; assert "/robot_0/scan/points_odom" not in ground` (use absolute expected paths).
  - `test_export_interleaved_processes_and_restarts`: `assert stamps == [1,2,3,4]; assert same_boot_seqs == [0,1]` despite reversed UUID lexical order.
  - `test_export_bundle_hashes_and_event_order`: `assert digest == sha256(bytes).hexdigest(); assert requests == recorded_requests` including continuation/new session.
  - `test_export_rejects_missing_bag`: raises `FileNotFoundError`.
  - `test_export_scenario_tags`: `assert tags == {"cold","steady","whole_window_invalidation","dense_frontier"}`.
  - `test_replay_latched_tf_and_missing_clock`: `assert captured_static_tf == initial_tf`; unmappable event raises `ValueError`.
- [ ] **Step 2: Run red.** `"$PY" -m pytest -q tests/deployment/test_replay_bundle.py`
- [ ] **Step 3: Implement.** Package `rosbag2_py`/MCAP support; preserve existing trajectory recording and wall/sim pairs.
- [ ] **Step 4: Run green**, then smoke without launching simulation:
  `docker build -f deploy/docker/Dockerfile.sim -t swarmdeck-sim-phase0 . && docker run --rm --network none --entrypoint bash swarmdeck-sim-phase0 -lc 'source /opt/ros/jazzy/setup.bash; cd /app; python3 -c "import adapters.drone_config, adapters.peer_coordination, adapters.exploration_telemetry, rosbag2_py; assert \"mcap\" in rosbag2_py.get_registered_writers()"'`
- [ ] **Step 5: Commit.** `feat: record replay inputs and export replay bundles`

### Task 7: Run scorer and il3 regression

**Files (S):**
- Create:
  - `tools/exploration_score.py`, `tools/exploration_map_metrics.py`
  - `tests/deployment/test_exploration_score.py`
  - `tests/deployment/fixtures/exploration_il3_excerpt.log`
  - `docs/operations/exploration-score.md`
- Modify: `tools/sim_trial.py::analyze`. It gains an `exploration_v2` key; old fields stay.

**Interfaces:**
- `tools/exploration_map_metrics.py::map_metrics(run: Path) -> dict`: attributed area/overlap metrics, null without provenance.
- **Scoring API:**
  - `score_run(run: Path, *, evidence_mode: Literal["trial","il3"] = "trial") -> dict`
  - CLI: `tools/exploration_score.py <dir> [--evidence-mode il3] --output FILE`
  - `normalize_legacy_logs(log_dir: Path) -> Iterator[dict]` yields `legacy_plan` events, for legacy and il3 archives only.
- **Metric format:** each metric is `{value, unit, source: "measured"|"proxy", complete, reason, sample_count}`.
- **Archive safety:** tar members are streamed. Reject `..`, absolute paths, links and hash mismatches.
- **Consumes:** canonical C4a payload Interfaces (Task 6a), C2a statuses, C6a session/request identity; optional fields are never required. Score sessions separately; `score` assertions below refer to one session's metrics.
- **Definitions/metric keys** (sim time; outputs are metric objects):
  - `area_m2_per_min`: per-robot attributed observed ground XY gain/minute; report aerial footprint/volume separately.
  - `revisit_fraction`: time in 4 m cells covered at an earlier revision / valid time; null without phase-2 coverage. C9 `revisit_first_visit_60s`: fraction of samples in cells first visited >60 s earlier, always `source="proxy"`.
  - `idle_s`: exploration requested without execution; `stopped_s`: executing below 0.05 m/s for ≥1 s; gaps >2 s unknown.
  - `goals_reached/failed/cancelled`: terminal goal/local_exec/handover phases, not handover acceptance. `no_path_ratio`, `median_path_length_m`: local_plan (exclude no-path lengths). `long_route_success`: reached/terminal for >10 m routes; `stops_per_100m`: stops/executing distance, null at zero distance.
  - `drone_lead`: maximum 3-D displacement/start divided by best ground displacement, at 600 s and whole run; null at zero ground progress. C9 `start_departure_s`: first sample continuously >4 m planar from first sample for ≥60 s, relative to that first sample. p1b acceptance is ≤30 s; cell exit is not equivalent.
  - `false_done`: done with certified reachable frontier at revision; null without phase-2 evidence; `suspected_done_with_frontiers` remains proxy.
  - `timing`: count/median/nearest-rank-p95/max by component; `mesh`: counter deltas (resets handled), bytes/messages/rates/drops by robot/pair/channel/reason.
  - `cell_overlap`: 4 m cells seen by ≥2 robots / union, ground/aerial separate; fused maps not independent.
  - `following_fraction`: 1 Hz, moving ≥0.05 m/s within 3 m behind a moving peer (velocity dot <0), headings within 30°, ≥5 s; union across peers/moving time.
  - `planner_tilt_count`, `collision_count`: safety events; tilt during v2 execution counts as planner-caused.

- [ ] **Step 1: Write the failing tests.**
  - `test_score_exact_synthetic_metrics`, on a 120 s fixture:
    - `assert score["area_m2_per_min"]["value"] == 16.0; assert score["revisit_fraction"]["value"] == .25`;
    - `assert [score[k]["value"] for k in ("goals_reached","goals_failed","goals_cancelled")] == [2,1,1]`;
    - `assert score["drone_lead"]["value"] == 1.5; assert score["cell_overlap"]["value"] == .25`;
    - `assert score["following_fraction"]["value"] == .10; assert score["start_departure_s"]["value"] == 30`; p95 `[1..5] == 5`.
  - `test_unknown_metrics_are_null`: on legacy data, revisit and false-done `value is None`.
  - `test_session_filtering`: a late `local_exec` from an old session never completes a route of the new session.
  - `test_c9_geometry_persistence_and_proxy`: brief 4 m exit/cell crossing gives `assert score["start_departure_s"]["value"] is None`; continuous radial exit gives `30`; `assert score["revisit_first_visit_60s"]["source"] == "proxy"`.
  - `test_handover_acceptance_is_not_completion`: `assert score["goals_reached"]["value"] == 0` until a `phase="reached"` event.
  - `test_archive_escape_and_hash_mismatch_rejected`: each raises `ValueError`.
  - `test_il3_excerpt_counts_are_exact`: `assert score["ground_requests"]["value"] == 3; assert score["zero_pose_requests"]["value"] == 1` for three excerpt requests.
  - `test_il3_full_evidence_regression`: opt-in through `IL3_EVIDENCE`; a skip does not count as a pass. Window 14:20:50–14:39:09Z. It pins:
    - ground requests 566, of which 222 have zero poses;
    - mode 13 poses (59), with 162 in 11–14;
    - 16 at 25 poses or more;
    - drone requests 442;
    - home unreachable 332 (230 + 99 + 3);
    - largest done frontier count 175;
    - revisit proxy 69/213 over 70 cells;
    - `assert score["start_departure_s"]["value"] == pytest.approx(66.902, abs=1e-3)` for drone; first exit diagnostic `approx(25.901, abs=1e-3)`. All counts assert on metric `["value"]`.
- [ ] **Step 2: Run red.** `"$PY" -m pytest -q tests/deployment/test_exploration_score.py`
- [ ] **Step 3: Implement.** Reuse `tools/sim_trial_metrics.py::parse_sdpg`, trial loaders and `scripts/drone_run_report.py::load_run`; retain the existing report's distinct metrics.
- [ ] **Step 4: Run green.**
  - The same command.
  - `IL3_EVIDENCE=/tmp/swarmdeck-lanes/explore-arch/evidence/il3 "$PY" -m pytest -q tests/deployment/test_exploration_score.py -k il3_full`
  - `"$PY" tools/exploration_score.py /tmp/swarmdeck-lanes/explore-arch/evidence/il3 --evidence-mode il3 --output /tmp/il3-score.json`
- [ ] **Step 5: Commit.** `feat: score exploration archives with explicit provenance`

### Task 8: Orin replay harness and runner protocol (C5)

**Files:**
- **S Create:** `tools/orin_replay.py`, `tests/deployment/test_orin_replay.py`, `docs/operations/orin-exploration-replay.md`
- **M Create:** `ros2/src/mgg_map_octomap/test/exploration_replay.cpp` (the legacy runner), `ros2/src/mgg_map_octomap/test/test_exploration_replay.cpp`
- **M Modify:**
  - `ros2/src/mgg_map_octomap/CMakeLists.txt` (`BUILD_TESTING`)
  - `ros2/src/mgg_map_octomap/test/nav_bench_scenarios.h`: overloads of `loadProduct` and `run` that take the recorded parameters. The Botman-default overloads stay unchanged.

**Interfaces (C5):**
- **Manifest v1:** `{version: 1, run, robot, robot_type, architecture, session_id, inputs: [{path, sha256, kind: "bag"|"events"|"map_product"}], config, scenarios: [{tag, start_s, end_s}], git: {swarmdeck, mgg}}`
- **Runner CLI:** `<runner> --manifest FILE --component <name> --output FILE`
- **Cycle record (JSONL):** `{component, measured_scope, session_id, input_seq, map_revision, duration_ms, complete, status, output_digest}`
  - `measured_scope` is required and non-empty, e.g. `"update+select"`.
- **Summary (last line):** `{summary: true, component, load_ms, cycles, failures, runner_version}`
  - `load_ms` covers loading and deserialization. It is never part of `duration_ms`.
- **Orchestrator:**
  - `run_replay(manifest: Path, runners: dict[str, list[str]], output: Path, require_orin: bool) -> dict`
  - CLI: `tools/orin_replay.py --manifest F --runner local=EXE … --output F --require-orin`
  - Runners are invoked with argv lists, never through a shell.
- **Report contents:**
  - board (`/proc/device-tree/model`), kernel, governor and power mode (null when unreadable, which makes the report incomplete), temperature, build flags, SHAs, input hashes;
  - at least 30 repetitions per scenario;
  - cold and steady results reported separately.
- **Runners:**
  - M `mgg_exploration_replay`: component `legacy`, `measured_scope: "legacy_lattice"`, `complete: false`. Baseline only.
  - C5: p1a `mgg_local_replay --manifest FILE --component local --output FILE`; p1b's selector runner with `--component selector` (it runs the actual selection); phase 2 with `--component global`.

- [ ] **Step 1: Write the failing tests.**
  - `test_replay_does_not_qualify_x86_or_missing_selector`: `qualified is False`, selector `status=="unavailable"`, `p95_ms is None`.
  - `test_record_without_measured_scope_rejected`: raises `ValueError`.
  - `test_runner_failure_or_incomplete_cycle_fails_qualification`: `assert report["qualified"] is False`.
  - `test_load_ms_excluded_from_timing`: `assert cycle["duration_ms"] == 10; assert summary["load_ms"] == 1000; assert report["p95_ms"] == 10`.
  - `test_replay_component_budgets`: local p95 300 passes, 300.001 fails; selector max 100 passes, 100.001 fails.
  - gtest `ExplorationReplay.RecordedOrderAndHash`: `EXPECT_EQ(input_order,recorded_order); EXPECT_FALSE(tampered.accepted)`.
  - gtest `ExplorationReplay.ColdResetAndWholeWindowInvalidation`: `EXPECT_EQ(cold,warm_reset); EXPECT_EQ(reused_invalid_edges,0)`.
- [ ] **Step 2: Run red.**
  - `"$PY" -m pytest -q tests/deployment/test_orin_replay.py`
  - M: `flock /tmp/bb-mgg-gate.lock bash /home/beltrame/Projects/swarmdeck-lanes/_lanes/benchbot/bb-run.sh "$PWD" off quick mgg_map_octomap test_exploration_replay 'ExplorationReplay.*'`
- [ ] **Step 3: Implement.** Reuse `nav_bench::loadProduct` and `nav_bench::run`.
- [ ] **Step 4: Run green.** The tests, then the M gates. Then, on an authorized Orin, with `$REPLAY` from Task 6b:
  `python3 tools/orin_replay.py --manifest "$REPLAY/manifest.json" --runner legacy="$MGG_WS/build/mgg_map_octomap/mgg_exploration_replay" --output "$REPLAY/orin-legacy.json" --require-orin`
- [ ] **Step 5: Commit.** S: `feat: Orin replay orchestration`. M: `feat: legacy exploration replay runner`.

### Task 9: Verify the GNC configuration and the pre-solve gate

**Files (S):**
- Create:
  - `deploy/patches/cslam-gnc-configuration-evidence.patch`
  - `deploy/cslam/tests/native/pose_graph_gnc_configuration.cpp`
  - `tests/deployment/test_cslam_gnc_configuration.py`
  - `docs/operations/cslam-gnc-verification.md`
- Modify:
  - `deploy/docker/Dockerfile.cslam`
  - `deploy/cslam/tests/native/CMakeLists.txt`
  - `deploy/cslam/include/cslam/back_end/closure_diagnostics.h`
  - `deploy/cslam/tests/closure_diagnostics.cpp`

**Interfaces:**
- A `gnc_configuration` diagnostics block for both the trusted solve (`gate_inter_robot_closures`) and the final solve. It contains:
  - solver, loss family, threshold mode and value, convergence settings;
  - known-inlier indices and kinds;
  - factor counts;
  - `frontend_min_inliers`: the `registration_min_inliers: 18` setting from `cslam_lidar.yaml`. This is TEASER's threshold, not a GNC inlier set.
- All values are read at runtime from `GncParams<LevenbergMarquardtParams>`.

- [ ] **Step 1: Write the failing tests.**
  - Native:
    - `GncConfiguration.BothSolvesProtectOdometryAndPriors`: `solver=="LM"` in both blocks; odometry and prior weights are `1.0`.
    - `GncConfiguration.InterClosuresRemainRejectable`: a redundant inconsistent closure is gate-rejected or has final weight < 0.5.
    - `GncConfiguration.FirstLinkIsNotIndependentEvidence`: `EXPECT_TRUE(first_link); EXPECT_FALSE(independently_verified)`.
  - Pytest: `test_gnc_configuration_not_confused_with_teaser`. The value 18 appears only as `frontend_min_inliers`.
- [ ] **Step 2: Run red.** `"$PY" -m pytest -q tests/deployment/test_cslam_gnc_configuration.py`, then CSLAM.
- [ ] **Step 3: Implement the fields and the report.** The report traces:
  - the gate, which filters what GNC sees;
  - first-link seeding;
  - PCM re-admission;
  - the adoption guard.

  il3 has no per-solve weights, so the report lists its causes as hypotheses and names the missing artifact.
- [ ] **Step 4: Run green.** Same commands. The existing native tests stay unchanged.
- [ ] **Step 5: Commit.** `test: verify GNC and inter-robot gate configuration`

### Task 10: Log and display every closure decision

**Files (S):**
- Create:
  - `autonomy/cslam_closures.py`, `autonomy/tests/test_cslam_closures.py`
  - `ui/src/lib/components/slam/closureStatus.ts`, `ui/tests/closureStatus.test.ts`
- Modify:
  - `autonomy/cslam_diagnostics.py`
  - `autonomy/slam_status.py::peer_status`
  - `server/tests/test_peer_slam_status.py`
  - `swarmdeck_ros/src/swarmdeck_peer/swarmdeck_peer/cslam_bridge.py`: `optimized` (around line 1416) collects the records, and the `peer_slam` dict (around line 1736) publishes them
  - `ui/src/lib/types/protocol.ts`
  - `ui/src/lib/components/slam/SwarmGraphPanel.svelte`
  - `ui/package.json` (`test:fleet`)

**Interfaces:**
- **`closure_records(diagnostics: dict, solution: dict) -> list[dict]`:** each record is `{id, from, to, solution_order, gate_decision, gnc_weight: float|None, trusted_weight: float|None, status, adoption_status, first_link: bool, sim_s}`.
  - `status` is one of:
    - `accepted`: final weight ≥ 0.5, display only;
    - `rejected_gnc`;
    - `rejected_gate`: `gnc_weight` is None;
    - `unknown`.
  - `id` combines the mission, the endpoints, the registration and the solve order.
- **`peer_slam`:** gains `closures` (the latest records, at most 100) and `closure_total: int`.
  - `peer_status` validates them and passes them on. That covers both of its callers: `navigation_display.py:161` and `fleet/registry.py:270`.
- **UI:**
  - `ClosureRecord` in `protocol.ts`;
  - `closureLabel(r: ClosureRecord) -> string`, one of "accepted", "rejected by GNC", "rejected by gate — not evaluated by GNC", "unavailable".

- [ ] **Step 1: Write the failing tests.**
  - `test_gate_rejection_has_no_fabricated_gnc_weight`: `assert record["gnc_weight"] is None; assert record["status"] == "rejected_gate"`.
  - `test_final_weights_and_adoption_are_independent`: weight 0.9 is `accepted` even with adoption rejected.
  - `test_closure_history_bounded_without_losing_archive`: panel 100, total 101, 101 persisted.
  - `test_peer_status_passes_closures`: `assert validated["closures"] == input_records`.
  - `test_peer_status_rejects_101_closures_or_bad_status`: either raises `ValueError`, matching existing validation; old peers without the optional field remain valid.
  - UI:
    - labels, with raw weights 0, 0.5 and 1;
    - an old `peer_slam` shows "unavailable".
- [ ] **Step 2: Run red.** `"$PY" -m pytest -q autonomy/tests/test_cslam_closures.py server/tests/test_peer_slam_status.py; (cd ui && npm test)`
- [ ] **Step 3: Implement.** Collect the records before the adoption early-returns, and respect the epoch fences.
- [ ] **Step 4: Run green.** Same commands, then the UI gate.
- [ ] **Step 5: Commit.** `feat: expose per-closure gate and GNC decisions`

### Task 11: False-closure injection and phase-0 acceptance

**Files (S):**
- Create:
  - `autonomy/cslam_injection.py`, `autonomy/tests/test_cslam_injection.py`
  - `deploy/cslam/tests/native/pose_graph_false_closure.cpp`
  - `docs/operations/exploration-phase0-acceptance.md`
- Modify:
  - `deploy/cslam/tests/native/CMakeLists.txt`
  - `tools/exploration_score.py` (a `closure_experiment` section)
  - `deploy/docker/Dockerfile.mgg`, `deploy/docker/Dockerfile.sim`, `deploy/docker/Dockerfile.robot-ros2`: set `MGG_REV` to merged 6a/8 SHA; C7a permits a documented temporary lane SHA before merge when updated messages are required. Rebuild images after pinning.

**Interfaces:**
- **Consumes:** the 4b `cslam_inter_robot_loop_closure` tx topic, the Task 10 IDs and the Task 7 maps.
- **`build_injected_closure(baseline: dict, translation_error_m: tuple[float, float, float], yaw_error_rad: float, experiment_id: str) -> dict`:** builds an `InterRobotLoopClosure` with the original endpoints and a fresh registration identity.
- **CLI:** `python3 -m autonomy.cslam_injection --manifest - --simulation --confirm-injection ID`. The manifest is read from stdin.
  - It runs in the C-SLAM peer container, which has rclpy, the messages and `autonomy/`.
  - It refuses unless the capture provider is simulation.
  - It publishes once, on the mesh tx topic.
- **Result:**
  - delivered and decision `sim_s`, the gate decision and weights;
  - latency in seconds and in solver rounds;
  - per-robot landmark displacement before and after (RMS and max), and adoption;
  - with no rejection within 60 s: the measured effect, and `rejected: null`.

- [ ] **Step 1: Write the failing tests.**
  - `test_injection_requires_simulation_and_matching_epoch`: nothing is published.
  - `test_injection_uses_mesh_and_is_idempotent`: `assert publish_count == 1; assert topic == expected_mesh_tx_topic`.
  - `test_closure_experiment_latency_and_map_effect`:
    - delivered at 10.0 and rejected at 12.0 give latency `2.0`;
    - a missing post-injection map gives `max_displacement_m is None` and `complete is False`.
  - Native:
    - `FalseClosure.RedundantWrongMeasurementRejectedOrQuantified`: +10 m and +20° is gate-rejected or has weight < 0.5.
    - `FalseClosure.FirstLinkAmbiguityQuantifiesMapDisplacement`: any retained displacement is greater than 0 and measured.
- [ ] **Step 2: Run red.** `"$PY" -m pytest -q autonomy/tests/test_cslam_injection.py`, then CSLAM.
- [ ] **Step 3: Implement.** The GNC thresholds stay unchanged.
- [ ] **Step 4: Run green, then authorized acceptance.**
  - Smoke test: `docker run --rm --network none --entrypoint bash swarmdeck-cslam-phase0 -lc 'source /opt/ros/jazzy/setup.bash; source /cslam_ws/install/setup.bash; cd /app; python3 -m autonomy.cslam_injection --help'`
  - Authorized capture (C8): `python3 tools/sim_trial.py run --scenario configs/5robot_subt_drone_v2.yaml --build --minutes 15 --label p0-acc-1`. Set `TRIAL` to its archive directory; phase-1 acceptance config is owned by p1a.
  - Export: `python3 tools/replay_bundle.py "$TRIAL" --robot robot_0 --output "$TRIAL/replay-robot_0"`.
  - During capture, inject: `docker exec -i "$PEER_CONTAINER" bash -lc 'source /opt/ros/jazzy/setup.bash; source /cslam_ws/install/setup.bash; cd /app; python3 -m autonomy.cslam_injection --manifest - --simulation --confirm-injection phase0-1' < "$TRIAL/injection.json"`.
  - Archive 60 s, then run `"$PY" tools/exploration_score.py "$TRIAL" --output "$TRIAL/exploration-score.json"`.
  - Acceptance requires all of:
    - the il3 regression from Task 7;
    - geometry agreement from Tasks 1–2;
    - a rejection, or a quantified effect.
- [ ] **Step 5: Commit.** `test: quantify injected inter-robot false closures`, after a whole-phase cross-family review.

## Self-review

1. **Spec coverage:**

   | Spec section | Tasks |
   |---|---|
   | §9.1 | 1–2 |
   | §9.2 | 3, 4a–4c |
   | §9.3 | 5 |
   | §9.4 | 6a, 6b, 7 |
   | §9.5 | 8 |
   | §8.4 | 9–11 |
   | §10, phase 0 | 1–2, 7, 11 |

   Excluded: line of sight, queueing, operator gating, hardware.
2. **Steps:** verified five checkbox steps per task, assertion cores for previously name-only tests, full benchbot command and isolated sim smoke entrypoints.
3. **Types:** checked canonical `request_id`, `phase`, `route_length_m`, `path_length_m`, `deadline_missed`; C2a statuses and C6a identities; C4a chronological ordering; C9 names; C5 `measured_scope`/`load_ms`. Sibling revisions must consume these, not r1 spellings.
4. **Review Focus:** items 1–5 are owned by tests in Tasks 2–3, 4c, 6a/7, 10–11 and 8.
5. **Proportion:** 14 independently gated tasks; approximately 300 words/task on average, with the scorer necessarily denser. No implementation bodies; canonical schema is shared once.

**Residual risks:**
- il3 lacks per-solve weights, coverage history and own-map provenance, so those metrics stay null or proxy.
- `notes.md` says the ≥ 25-pose count is 14, but the raw log gives **16** (robots 0–3, in the window). Task 7 pins 16.
- The Orin, benchbot and trial runs still await authorization.

## Changes in r2

| review-r1 finding | Resolution |
|---|---|
| P1-1 | Canonical C4a table; C2a request ID; validator/scorer tests; accepted handover is not terminal success. |
| P1-2 | Only `adapters.exploration_telemetry` and `tools.replay_bundle`; executable exporter command. |
| P1-3 | Task 6b adds TF static/latched capture, named sibling topic owners, service request events, chronological inter-process/restart test; C5a ground scan contract. |
| P1-4 | C9 exact names, radial 4 m/60 s departure, proxy provenance and metric-object assertions. |
| P1-5 | C1a map owner and C6a split ground/drone wire ownership recorded; no p0 map/transport duplication. |
| P1-6 | Both sim smoke commands override entrypoint; Task 6b imports namespace modules and verifies MCAP without launching the sim. |
| P2-7 | C8 config owned unconditionally by p1a; Task 1 tests `range: unlimited` normalization, no conditional modification. |
| P2-8 | Full benchbot path; assertion cores added for opaque messages, conflicts, replay and other previously name-only tests. |
| C7a/C10 | Namespace/pinning constraints and owner boundaries explicit; no new pending-work policy in scorer. |

Previous version: `plan-r1.md`. No implementation, containers, simulation stacks, SSH or repository writes were performed for this revision. Review is required before execution.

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
  - p1a's `test_planner_node` runs with OctoMap on (`mtest_on`).
- **Image smoke tests:** every image runs a sourced `--entrypoint bash -lc` with an explicit `PYTHONPATH`.
- **p1b Task 13:** deletes the aerial legacy wire too.
- **Stale field and ordering:** the leftover `dirty_halo_m` is removed. Replay consumes the exporter's order as is.

## Changes in r3b (supervisor, after `plan-contracts/crosscheck-r3.md`)
- **p1b `test_drone_plan_request`:** it is registered inside the OctoMap conditional and runs with `mt on`.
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
