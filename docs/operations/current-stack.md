# Current stack

This page describes the interfaces and commands that are current on
`planning-refactor`. The architecture, invariants and open gates are in
[the plan](../plan.md); dated trials are in the
[acceptance log](acceptance-log.md). Run the commands below from the repository
root. They describe the checked-in launcher and Compose files; physical robot
profiles have additional sensor, ROS-domain and calibration requirements.

## MGG terrain authority (sd-integ2)

The adapter's terrain segment veto is removed by operator decision: MGG is the
terrain authority for the paths it sends. This depends on MGG's sent-path
terrain certifier (one sliding-window step-and-grade rule at native spacing,
lane mgg-integ2), pinned here at MGG
`9494a98c4e47bd341bb9859ab2d604c415aba1b8`. Never deploy this adapter with an
MGG older than that. The phase-0 images retain this published pin: p0's MGG
changes add telemetry/replay helpers and tests, not messages. The supervisor
will pin the merged, published MGG SHA in all three consumers (`Dockerfile.mgg`,
`.sim`, `.robot-ros2`) and the pin-coherence test at integration, before v2
acceptance builds. EGO remains at
`d4d31d858da71a7c69eca506858c3aa5582160ab`.

Drone NAVIGATE never borrows the floor under the drone for an unmapped endpoint.
An explicit 3-D goal altitude may be submitted to MGG for goal-body certification;
a 2-D goal without ground at its own xy is refused with a plain explanation.
Shared-map observed-free-column lookup is a follow-up, not implemented here.

## Select a mode

| Mode | Start command | Map/planner authority |
| --- | --- | --- |
| Mock UI | `docker compose -f deploy/compose/docker-compose.yml --profile mock up --build -d` | Synthetic adapter; no ROS or simulator |
| ARGoS drift | `./scripts/sim-up --drift` | Peer Swarm-SLAM, native MOLA, MGG, and synthetic odometry |
| ARGoS estimator | `./scripts/sim-up --fast-livo2` | Peer Swarm-SLAM, native MOLA, MGG, and Fast-LIVO2 |
| ARGoS development fleet | `./scripts/sim-up --dev` | Three robots, DRI rendering, drift odometry, MOLA |
| Physical operator stack | `make up-deploy` | Hardware adapters, peer Swarm-SLAM and MOLA |

The drift run is a development workload. It exercises sensor, peer, MOLA, and
adapter integration but cannot reproduce estimator failures. The estimator run
adds Fast-LIVO2 explicitly. Physical MGG sidecars can use MOLA when their peer
capture provenance, calibration, and mission configuration are qualified; the
server remains the operator and replica endpoint.

Custom scenario files are supported with `--scenario path/to/config.yaml` when
they define literal scalar `fleet.robot_count` and `fleet.robot_prefix` values;
the launcher validates the prefix before creating peer services.

## Onboard MOLA/MGG trial

The launcher is preferred because it selects the matching peer count, starts
the reset supervisor, and persists the exact Compose service set for `--status`,
`--logs`, and `--down`:

```bash
./scripts/sim-up --scenario bistro --drift
./scripts/sim-up --status
./scripts/sim-up --down
```

The mapping worker is persistent and native. The launcher sets
`SWARMDECK_MOLA_PLANNER_MAPS=true`. The
folded base Compose file also sets the simulation capture provider to
`simulation`, creates a fresh mission/domain epoch, and keeps a reset
supervisor for lifecycle recovery. MGG reads the native MOLA planner product
directly; no separate map-query service is started.
A sparse cold-start scan cannot certify the whole robot body volume, and
unknown or stale terrain remains subject to the planner's safety gates.

In MOLA mode, MGG reads the coherent native planner grid directly through
`MapInterface`. Occupied-only collision queries
use measured surface heights, with full voxel bounds when measurements are
missing. Strict queries retain full voxel bounds and unknown occupancy. The
independent raw-cloud/depth mapper path is disabled.
Hardware MOLA use remains an overlay that requires qualified peer capture
provenance, calibration, and frame ownership.

In simulation the peer-body mask is on (`SWARMDECK_PEER_BODY_MASK=true`
whenever the launcher knows each robot's platform, from the scenario's
`fleet.robot_type` and `fleet.robot_types`): each peer bridge drops the lidar
returns inside another robot's body at the capture stamp, so no robot is
written into another's persistent map and left there as a ghost where it
stood. Peer poses come from `/robot_N/ground_truth` in the `world` frame,
joined within `SWARMDECK_PEER_MASK_POSE_TOLERANCE_S` (0.05 s) and inflated by
`SWARMDECK_PEER_MASK_MARGIN_M` (0.15 m); the bridge status reports
`peer_body_mask_points_dropped` and `peer_body_mask_peers_skipped_stale`.
Hardware leaves the mask off: no hardware deployment guarantees a peer pose
in a frame shared with the capture.

Nothing that keeps robots apart reads the masked captures. MGG's local
planner plans on its own rolling map of the raw scan (`/<robot>/scan/points`),
where another robot is an obstacle while the lidar sees it; Nav2 consumes the
live unmasked planar navigation scans, and EGO the live unmasked
odometry-frame lidar cloud. MGG receives no peer-body discs or cylinders.
`/swarmdeck/peer_poses` serves the separation monitor, giving way, the tilt
retreat and drone landing clearance.

Where the mask is off (hardware) or misses a return, a moved robot's old
voxels persist until three later qualified lidar rays traverse them at the
measured surface height (or below the clearing tolerance). Retirement removes
occupied cells and their terrain samples. There is no time-based bound:
unobserved/occluded locations can remain occupied indefinitely.

MGG's `MolaMap` is the only reader of the MOLA product. It verifies the
`mola/source.json` and `mola/index.json` pair, keeps a compatible predecessor
in service while a successor decodes, and confirms an unchanged product by
stat of that pair rather than by re-reading and re-hashing the grid. Corrupt
or incompatible products fail closed; a changed product undergoes the full
bounded read, hash and validation again.

The pinned MGG source is the `ros2` branch of MGGPlanner, unpatched. Known
occupancy, steps, drops and geofences remain refusals.

ROS apt dependencies come from signed snapshots rather than historical Docker
cache layers: Jazzy 2026-06-18 and Humble 2026-07-02. The helper also downgrades
newer ROS packages inherited from a base image. HTTP transport is intentional
because the snapshot endpoint's TLS certificate does not match; apt still
verifies the vendored signing key, release signatures and package hashes.
Ubuntu security updates and mutable base/Python dependencies mean this is not
a bit-for-bit OS lock.

Use `make docker-ps`, `curl -fsS http://localhost:8080/api/config`, and the UI
status panels to check the services. For an onboard run, confirm the mission,
component, graph revision, geometry revision, navigation frame, and source
timestamp agree before interpreting a planner result. Rejected or stale
authority must not be repaired by relabeling a grid frame.

The normal ARGoS launcher composes peer Swarm-SLAM, MOLA, indexed query, MGG,
and the controller as one stack. MOLA consumes peer snapshots and does not
optimize poses or publish competing TF edges. MGG consumes an exact,
mission-pinned map authority. A missing or stale shared transform blocks the
dependent operation rather than assuming that two local frames coincide.

## Frames and ownership

Adapters capture points in a sensor frame and associate them with a pose at the
capture timestamp. The navigation frame is the robot's continuous odometry
frame. Peer Swarm-SLAM corrections are data, not TF edges. The same correction
identity and map revision flow into the MOLA product and indexed query. MGG
plans in that frame; Nav2 handles trajectory tracking and local obstacles, and
the adapter owns the final command boundary.

The server stores replicas, events, keyframes, and catalogue metadata for the
operator. It receives peer and MOLA revisions as replicas without becoming the
authority for an onboard planner. Browser overlays are therefore diagnostic
unless their component and frame metadata are valid.

Each peer frontend launch claims a durable robot map epoch within the same
fleet mission. Its run UUID is the keyframe `session_id`, distinct from the
replica envelope's mission `session_id`. The target-only Reset map operation
retires the old run across peers and server replicas, preserves unrelated
peers, and anchors a fresh Home at the reset location. Moving commands carry
mission, robot epoch and `map_run_id` fences; stop/cancel remain unconditional.
See [reset operations](simulation-reset.md) for UUID replay, the 60 s deadline,
automatic frontend restart and the unsupported-hardware boundary.

The UI keeps map transforms when a raster grows, rejects stale or malformed
patches, projects poses with their full SE(3) XYZ values in 3D, and samples
rendered routes to at most 1,024 points while preserving both endpoints. The
top-down 2D layer keeps the selected map-frame transform and uses XY for
display, so a path does not slide or acquire visually exaggerated Z jumps when
a new revision arrives.

The simulation terrain admission settings are 0.15 m for Bunker and Scout and
0.30 m for Spot. These are simulator parameters, not hardware guarantees.
Camera-colorized point clouds require synchronized images, camera/lidar
calibration, and capture-time poses; RGB-D depth is useful for correspondence
and occlusion handling but is not required for every colorized capture.
Gaussian splatting is an optional fixed-pose reconstruction workflow and is not
launched merely by selecting a UI layer. MGG reads MOLA's immutable native
planner grid directly. Independent raw-cloud mapping is disabled;
`mola_snapshot` is the only persistent planner backend.

## Dashboard map membership

The 2D raster and all 3D rendering modes share one Global scope: the largest
verified component (then raster area and name break ties), falling back to the
deployment composite. Selecting a robot does not switch Global to its smaller,
disconnected component; use that robot's Local view instead. Both dimensions
use the same enabled, scope-qualified robot list. Over a live replica the
once-a-second live-frame poll only registers each robot: its mission,
component, map-epoch run, frame revision and, in the deployment composite, its
placement. The robot and its routes are drawn from its own `robot_state`, and
it is hidden in both dimensions when that telemetry is more than 3 s old
(`live_mapping.telemetry_age_s` plus the time since that `robot_state`
arrived) or no longer matches its registration. A slow or
abandoned live-frame poll keeps the last verified registration until a newer
frame, a selection change or a robot map reset replaces it. The server answers
that poll from its last verified registration while it re-verifies it in the
background, waiting at most 0.2 s for the new one
(`server/swarmdeck_server/api/replica_live.py`).
A raster that cannot place an otherwise qualified robot still names it under
**Not on this raster** rather than guessing its position.

Explicit read-only or historical replica selections have no robot overlays in
either dimension until **Live map** is restored. The raster follows the selected
current-mission component where available; historical replicas have no matching
current raster. A dimension switch alone does not return to live mode.

## Dashboard robot state

The server sends each dashboard (`WS /ws`) a full snapshot when it connects: a
`fleet_change` message with every robot's complete `robot_state`, then the
session, settings, review and alert state (`gui_snapshot` in
`server/swarmdeck_server/api/gui_socket.py`). After that, the 5 Hz state loop
in `server/swarmdeck_server/api/state.py` sends a robot's `robot_state` only
when it has changed, plus a keep-alive of the
unchanged state once a second per robot (`STATE_KEEPALIVE_S`). Change detection
ignores clocks (`t_mono`, `t_wall`, `t_sess`, `unattended_s`,
`live_mapping.authority_age_s` and `live_mapping.telemetry_age_s`) and float noise (floats are compared rounded
to six decimal places). Routes are sent only as the top-level `planned_path`,
`global_planned_path` and `local_planned_path`; `live_mapping` does not repeat
them. The UI uses the same rules to decide whether a merged update needs the
maps redrawn (`ui/src/lib/stores/robotStateMerge.ts`). With no dashboard connected nothing
is sent, but alerts are still evaluated.

For a robot that reports in its own navigation frame, `robot_state` sends the
pose, goal and routes in the shared world frame, and `navigation_transform`
names the placement applied: `x`, `y`, `yaw` and the placement height `z`. The
browser treats a missing `z` (an older server) as 0.

`live_mapping.telemetry_age_s` is how old the robot's mapping authority is when
the server sends the message: the robot's own `authority_age_s` plus the time
since the server received it. A parked robot resends an identical authority and
the keep-alive repeats a silent robot's stored one, so only this age tells the
browser which robot is current. A browser that gets no `telemetry_age_s` (an
older server) uses `authority_age_s` from when the message arrived.

## Hardware boundary

The operator stack communicates with physical adapters over the configured
backend and robot profiles. Drivers, localization, TF, MGG, and Nav2 remain on
the robot. Start with [hardware bring-up](hardware-bringup.md), then verify a
short manual drive, fresh keyframes, a clear-space navigation goal, and
stop-all before enabling autonomous motion. The hardware profiles are not
interchangeable with ARGoS configs; robot IDs, frames, ROS domains, and sensor
calibration are platform-specific.

## Validation scope

Native MOLA insertion, correction/replacement, serialization, snapshot
coherence, and bounded indexed queries have focused tests. Simulation tests
cover the current ARGoS scenarios and selected MGG contracts. Server fan-out
serializes each JSON publication once, writes to clients concurrently with a
bounded timeout, and preserves publication order; it does not build an
unbounded per-client queue. A local synthetic benchmark with four clients and
a 2,000-point route measured a median reduction from about 17.9 ms to 4.9 ms
for fan-out encoding and delivery; this is a workload sample, not a universal
network guarantee.

This does not qualify every physical platform, long-duration resource budget,
terrain, or multi-host recovery path. Measured trials are in the
[acceptance log](acceptance-log.md); exact historical settings and the debug
chronology stay in [the archive](../archive/README.md).
