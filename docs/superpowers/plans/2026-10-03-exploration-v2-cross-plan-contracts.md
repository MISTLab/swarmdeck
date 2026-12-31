# Cross-plan contracts for exploration v2, phases 0, 1a and 1b (supervisor decision, binding)

These contracts resolve the cross-plan conflicts found in review-r0 of plan-p0, plan-p1a and plan-p1b. Each plan must adopt them **verbatim** in its Interfaces blocks.

## C1. One rolling voxel map: `mgg::RollingVoxelMap`, owned by p1a
- **Location:** `mgg_map_octomap`. There is one class and one implementation; p1b consumes it and must not define its own.
- **It must serve both uses.** p1a's params struct `RollingWindowParams` includes:
  - window size x/y/z;
  - a `follow_vertical` flag: the drone sets it, and the window then recenters in z on the vehicle; ground robots leave it unset;
  - voxel size.

  The API includes everything p1b needs: `insertScan`, voxel state queries, dirty regions with a configurable halo, and recenter/reset.
- **The 2.5D ground layer** (`GroundLayer`) is a separate p1a class that consumes the map's dirty regions. The drone doesn't use it.
- **p1b deletes its own map class** and builds its frontier, cluster and viewpoint code on `RollingVoxelMap`. Any API p1b still needs is added as an explicit p1a requirement in p1a's task for this map, listed in p1b's cross-plan section.

## C2. Status, owned by p1a
- **C++ enum** `mgg::LocalStatus {kMoving, kWaitingForMap, kNoLocalTarget, kBlocked}`, in `mgg_core/include/mgg_core/local_planner_status.h`, which p1a creates.
- **ROS message** `mgg_msgs/LocalPlannerStatus`, created by p1a, with:
  - the status (string constants `moving`, `waiting_for_map`, `no_local_target`, `blocked`, plus a test that the C++ enum and the message match);
  - `reason`, `map_revision`, `session_id`, `stamp`.
- **Topics:**
  - ground: `/<robot>/mgg/local_planner/status`;
  - drone: `/<robot>/mgg/viewpoint_selector/status`, using the **same message type**.

## C3. The architecture switch
- **Names:**
  - MGG param `exploration_architecture` = `"legacy" | "v2"`, default `"legacy"`;
  - the SwarmDeck config key of the same name;
  - one resolver, `exploration_architecture(*configs)`, in a SwarmDeck module that is packaged into every image that needs it (p1a fixes the Nav2-image packaging, review-p1a #8).
- **Phasing:**
  - In 1a, v2 applies to ground robots only. p1a forces aerial robots to `"legacy"` and documents that.
  - **p1b owns lifting that restriction** for aerial planners, with a merged-launch test that the drone's planner gets `"v2"` when configured.

## C4. Telemetry: p0 owns the envelope; phases emit native events
- **p0 Task 6 owns the format.** It defines the versioned event envelope and **all** of the following:
  - the emitter API: one Python function, e.g. `emit_event(kind, robot_id, payload, stamp)`, plus a C++ helper if MGG emits directly;
  - the transport: a fixed log-line prefix in container logs, which `sim_trial.py` already archives;
  - the capture fixture for tests;
  - the exporter `export_replay_bundle(run, robot, output)`;
  - the recorder changes that add `/<robot>/scan/points_odom`, `/<robot>/scan/origin_odom` and `/<robot>/odom`, plus the topics p1a's local replay needs.
- **No scraping:** p1a and p1b emit p0 events natively. Event kinds:

  | Phase | Kinds |
  |---|---|
  | p1a | `local_plan`, `local_exec`, `local_status`, `splice` |
  | p1b | `selector_cycle`, `selector_status`, `handover` |

  Each phase defines its payload schema in its own Interfaces block. **No log scraping of free-text lines.**
- **Scorer:** p0's scorer (Task 7) consumes these kinds. p0 lists the payload fields it needs for the §9.4 metrics and the phase acceptance metrics; 1a and 1b must provide them.

## C5. Replay runners: p0 owns the harness and protocol; each phase owns its runner
- **p0 Task 8** defines:
  - the manifest;
  - the runner CLI (`--manifest --component <name> --output`);
  - the per-cycle record schema, with `measured_scope` required;
  - the summary line schema, including `load_ms`.
- **Runners:**
  - p1a creates `mgg_local_replay` (component `local`);
  - p1b creates the selector runner (component `selector`). It must run the actual selection, not only the map and frontier updates (review-p1b #9).

## C6. Session identity
- Every planner output and status, on both the ground and drone paths, carries the session/request id given by the adapter.
- The adapter drops outputs from any other session.
- Tests cover delayed outputs across Stop → restart → new objective (review-p1a #6).

## C7. Deployment packaging
- Each plan includes the tasks to package whatever it adds into the images that need it (MGG image, Nav2 image, sim image), plus an image-level import/launch smoke test.
- Acceptance tasks pin the merged MGG SHA in the Dockerfiles before acceptance runs.

---
# Contracts v2 (supervisor decision after the r1 re-reviews; binding; amends v1)

## C1a. Shared map API (owner: p1a Task 1)
- `MapChange` and the dirty-region helpers live in `mgg_core/include/mgg_core/dirty_region.h`.
- `GroundLayer`, `LocalPlanner` and p1b's drone classes take `const MapInterface&` plus `const MapChange&`, never `RollingVoxelMap&`. That avoids an `mgg_core` ↔ `mgg_map_octomap` cycle.
- `RollingVoxelMap` is built unconditionally.
- It also provides stable integer voxel keys, `keyOf(Eigen::Vector3d) -> VoxelKey` and `centerOf(VoxelKey) -> Eigen::Vector3d`, with inclusive window bounds.
- `insertScan` returns a `MapChange` that includes the slab entering the window on recenter.
- **No per-consumer cursors.** Consumers take the `MapChange` returned by the call that the driver makes. p1b's `DroneFrontiers::update(const MapInterface&, const MapChange&, double, std::function<bool()>)`.

## C2a. Status fields (owner: p1a's `mgg_msgs/LocalPlannerStatus`)
- **Fields:** `status` (the four constants), `reason`, `map_revision`, `session_id`, `request_id`, `stamp`.
- **Extensions:** producers may add optional extra fields (e.g. p1a's `guidance_sequence_id`), and consumers must not require them.

## C4a. Canonical event payloads (owner: p0 Task 6/7)
p0's field names are canonical, and producers may add optional fields.

| Kind | Producer | Required fields |
|---|---|---|
| `local_plan` | p1a | `request_id`, `duration_ms`, `outcome` (`path` \| `no_path` \| `waiting_for_map` \| `blocked`), `path_length_m` (null without path), `map_revision` |
| `local_exec` | p1a | `route_id`, `phase` (`started` \| `reached` \| `failed` \| `cancelled`), `route_length_m` |
| `local_status`, `selector_status` | p1a / p1b | the C2a fields |
| `splice` | p1a | `route_id`, `outcome` (`accepted` \| `rejected` \| `broken` \| `deadline_missed`), `deadline_missed` (bool) |
| `selector_cycle` | p1b | `duration_ms`, `outcome` (`goal` \| `no_goal` \| `waiting_for_map`), `goal_id`, `map_revision` |
| `handover` | p1b | `goal_id`, `phase` (`started` \| `reached` \| `failed` \| `cancelled`), `route_length_m`. Handover acceptance (`outgoing_request_id`, `incoming_request_id`, `outcome`) is optional extra. |
| `selector_request` | p1b, new | `request_id`, `session_id`, `continuation` (bool), `pose`, `stamp`. Replay needs these, because requests are service calls, not topics. |
| `local_request` | p1a, new | the same fields, for the mode/objective requests and guidance updates the local replay needs that aren't on topics |

- **Modules:**
  - emitter: `adapters/exploration_telemetry.py::emit_event(kind, robot_id, payload, stamp)`;
  - exporter: `tools/replay_bundle.py::export_replay_bundle(run, robot, output)`, with CLI `python3 tools/replay_bundle.py <run> --robot R --output DIR`.
  
  No other module names.
- **Ordering:** events are merged chronologically by `stamp` (sim time), with `(boot, seq)` breaking ties within one process. Test this with interleaved processes and restarts.
- **Scorer:** returns metric objects `{value, unit, ...}`, and tests assert on `score[name]["value"]`.

## C4b. Recorded replay topics (owner: p0 Task 6 owns the recorder code; each phase's task extends the table)
- **Ground (p1a):** `scan/points`, `tf`, `tf_static`, `odom`, plus p1a's guidance and no-go topics.
- **Aerial (p1b):** `scan/points_odom`, `scan/origin_odom`, `odom`.
- Service-call inputs come in through C4a request events.
- p1a and p1b each add their topics to `tools/sim_trial_recorder.py::replay_topics` in a named task. p1b adds the bag-reading dependency to `package.xml`.

## C5a. Ground scan input (owner: p1a)
- The p1a local planner node transforms `scan/points` into its odometry frame using TF at the scan stamp. The scan origin is the sensor frame origin from TF. This applies in sim and on hardware.
- Ground robots have no `scan/points_odom`.

## C6a. Identity: two fields
- **`session_id`:** the adapter's execution session; it changes on Stop/start and on a new objective.
- **`request_id`:** per request.
- **Ground (p1a):** both travel through `SetLocalPlannerMode`, `LocalPath` and the status message.
- **Drone (p1b):** p1b owns the wire.
  - It extends `mgg_msgs/srv/PlannerSrv` with `session_id`, `request_id` and `continuation`, plus the PCI forwarding.
  - Path identity on `command_path` comes through a p1b-defined identified path message, or a companion identity topic. p1b decides which and owns it.
  - p1b also owns the adapter client changes.
  - The existing comment "Trigger/Path have no shared wire ID" is resolved by this.

## C7a. Packaging (correction)
- **`adapters` stays a namespace package:** never add `adapters/__init__.py`.
- **MGG image:** `COPY adapters/exploration_architecture.py /app/adapters/` (and `adapters/ego_route.py` for p1b), like `drone_config.py`.
- **Sim and robot-ros2 images:** unchanged, since they already copy `adapters/` and have `/app` on the path.
- **Nav2 image:** a namespace directory without `__init__.py`, on `PYTHONPATH`.
- **Smoke tests:**
  - also import `adapters.drone_config` and `adapters.peer_coordination`;
  - on the sim image, use `--entrypoint bash`, because its entrypoint launches the sim.
- **Pins:** a task that needs merged MGG messages before acceptance pins a temporary MGG SHA of the lane branch in the Dockerfiles, and says so.

## C8. Configs and acceptance commands (owner: p1a creates them)
- **Config:** `configs/5robot_subt_drone_v2.yaml`, `exploration_architecture: v2`, with a mesh block that unconditionally sets `range: unlimited` and no cap for phase 1 acceptance (comms impact is phase 3). A test checks it.
- **Acceptance runs:** `python3 tools/sim_trial.py run --scenario configs/5robot_subt_drone_v2.yaml --build --minutes 15 --label <phase>-acc-N`, then the exporter and scorer.

## C9. Metric names (owner: p0)
- `revisit_first_visit_60s`: p0's definition, always reported as a proxy.
- `start_departure_s`: the first sample after which the robot stays more than 4 m (planar) from its first sample for at least 60 s.
- 1b "leaves the start area within 30 s" means `start_departure_s ≤ 30`. p1b uses these exact names.

## C10. Pending semantics (ground and drone)
- Pending map work blocks only:
  - done or exhaustion (`no_local_target`);
  - candidates or paths whose own dependency regions are pending.
- It never blocks goal or path selection elsewhere.
- Test, for both ground and drone: an unobservable pending region plus a valid candidate elsewhere gives a goal or path with status `moving`, never `no_local_target`.

## C11. Ground local target policy (2026-10-05)

The operator's P1a simplification replaces local gain and turn-state routing
with one Dijkstra search and nearest-reachable-to-guidance ranking. The detailed
policy is the ground plan's 2026-10-05 amendment and spec §4.3. No global target or useful route
means waiting (`blocked`), not local exhaustion. Unknown or disconnected goals
can produce certified partial progress, which never claims final arrival.
The standing-disk exception for an unobserved root and nearby unobserved aim
allows departure only to observed, fully certified support; observed roots
and distant goals retain the progress rule.
Ground gain-viewpoint telemetry is unset. C1–C10 map, execution and safety
contracts remain in force; P1b's viewpoint selector remains independent.

Ground execution ends on current-session, sequence-validated global COMPLETE,
with immediate motion fencing. It does not wait for local-exhaustion cycles.
Coordinated robots report `locally_exhausted`; fleet completion remains separate.
