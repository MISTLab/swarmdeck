# Simulation timing and performance

Use `make up-sim RENDER=software ODOMETRY=drift` for a portable development
fleet. Use `ODOMETRY=fast_livo2` to exercise sensor-driven odometry. Synthetic
drift avoids the external estimator's CPU cost, but does not test estimator
convergence or geometric degeneracy. See [simulation architecture](../architecture/simulation.md)
for rendering backends, scenarios, calibration, and launch configuration.

## Where the work runs

| Stage | Responsibility | Main cost |
|---|---|---|
| ARGoS | Physics, camera/depth and LiDAR rendering | Scene complexity, sensor resolution, render rate, robot count |
| ARGoS ROS bridge | Decode packets; publish truth, odometry/TF, RGB-D, cloud, planar and proximity scans | Socket bytes, point projections, ROS serialization |
| Fast-LIVO2 link and estimators | Separate sensor socket; publish estimator inputs; return estimated poses | Per-robot estimation; optional image processing |
| `adapter_sim` | Capture-time pose lookup, keyframe gating, RGB projection, detections, cloud/map uploads | Point processing, detection inference, image encoding, network |

Ground truth is published separately for evaluation. It is not substituted for
an unconverged estimator. Odometry profile selection and TF ownership are defined
in `adapters/protocol/swarmdeck_protocol/odometry.py`; do not enable another
publisher for the same `odom → base_link` transform.

## Timestamp contract

The ARGoS observation protocol carries an exchange tick and individual odometry,
LiDAR, and camera ticks. The C++ loop function forwards those fields from the
sensor readings. The ROS bridge uses:

| Output | Timestamp |
|---|---|
| `/clock`, ground truth, IMU | Exchange tick (the IMU packet has no separate timestamp) |
| Odometry and its TF | Estimator tick; an unchanged estimate is not republished |
| Point cloud, planar scan, proximity scan | Same LiDAR capture tick, including the projection into `base_link` |
| RGB image, depth image, camera info | Same camera capture tick |

Ticks are converted with integer arithmetic. RGB-D and odometry frames with
future or non-increasing ticks are withheld. Zero is a valid initial tick.
LiDAR retains its existing compatibility fallback: if the capture tick is in the
future or more than one simulation second old, use the exchange tick and warn
once. Investigate that warning; this fallback cannot recover the true pose of
an incorrectly timestamped scan.

Duplicate camera and LiDAR packets are fully read from the socket before being
skipped, so subsequent robots remain aligned. Empty LiDAR packets produce
all-infinite planar/proximity scans without disconnecting the bridge. A bridge
reconnection or clock rewind clears its sensor deduplication state. This is not
a reset of the estimator or SLAM graph: start a fresh stack/session for a fresh

Capture-time TF checks and the keyframe yaw-rate gate remain necessary even with
correct stamps: a delayed transform or a rolling scan during a fast turn can
still be unsuitable for reconstruction. See [keyframe timing](keyframe-yaw.md).

The separate **AEBR external-estimator input protocol** has only the exchange
tick, not individual camera/LiDAR capture ticks. The Python Fast-LIVO2 link
cannot recover timing that this protocol does not transmit. Correcting that
contract requires coordinated changes to the ARGoS fork and estimator bridge;
observation-bridge timestamp fixes alone do not establish estimator accuracy.
A Fast-LIVO2 `Path` is a pose fallback and cannot erase measured twist from an
odometry message at the same timestamp.

## Tuning

| Setting | Effect and tradeoff |
|---|---|
| `RENDER=software`, `dri`, or `gpu` | Software Vulkan is portable but uses CPU; choose a supported hardware renderer to free CPU for estimation. |
| `ODOMETRY=drift` / `fast_livo2` | Development speed versus exercising the real estimator. |
| Scenario robot count and sensor configuration | Fewer robots, lower resolution, or less frequent rendering reduce work at the source. Keep estimator sampling and calibration consistent. |
| `SWARMDECK_ESTIMATOR_CHANNELS` | Compose defaults to `imu,lidar,wheels`. Camera rendering for the dashboard does not require forwarding images to the estimator. |
| `IMG_EN` | Compose defaults to `0`. Visual estimation also requires camera data forwarded through the estimator channel configuration. |
| `ADAPTER_DELAY` | Defaults to 60 seconds for startup ordering; lowering it is not a throughput optimization. |
| `SWARMDECK_DETECTION_PERIOD_S` | Adapter detection interval defaults to 1 second; increasing it reduces inference load but delays detections. |
| `SWARMDECK_KEYFRAME_VOXEL_M` | Defaults to 0.05 m. Larger voxels reduce keyframe size at the cost of detail. |
| `SWARMDECK_KEYFRAME_MAX_YAW_RATE_DEG` | Defaults to 8 degrees/s. An integrity gate, not a performance setting to disable to increase map updates. |

Environment settings must reach the process/container that reads them. Inspect
the resolved Compose configuration when adding overrides. A two-second minimum
keyframe interval and bounded upload queue already limit downstream work.

Fast-LIVO2 raw image channel conversion and PNG encoding now run only when the
corresponding publisher has subscribers. Standard PNG bytes preserve RGB;
the raw estimator image remains BGR. A new subscriber receives the next frame.
Camera calibration continues to publish independently.

## Reproduce CPU measurements

From the repository root, with development dependencies installed, the
focused regression tests cover the adapter and bridge hot paths:

```sh
server/.venv/bin/python -m pytest -q adapters/test swarmdeck_ros/src/swarmdeck_sim/test swarmdeck_ros/src/swarmdeck_bringup/test
```

Stack-level CPU and cadence reports come from `scripts/profile_stack.py`; see
[performance.md](performance.md).

For end-to-end evaluation, record the scenario, robot count, rendering backend,
odometry profile, sensor rates, and container revisions. Compare simulation-time
advance against wall time, CPU/GPU utilization, capture-to-TF age, keyframe
acceptance, and trajectory/map error against ground truth. Check turns as well
as straight motion. Historical real-time factors in the architecture document
are specific to their measured configurations.

Packet tests cover delayed/duplicate frames, empty scans, reconnects, clock
rewinds, RGB channel order, and odometry fallback precedence. They do not replace
a live ROS/ARGoS trajectory comparison. The Fast-LIVO2 link's single-callback
non-lockstep polling and lockstep timeout behavior also warrant profiling under
large fleets before changing executor scheduling.

## Clocks: what each timer counts

**Rule.** Every timer that judges a robot's behaviour counts the simulated
time the adapter itself saw advance (`adapters/seen_clock.py`), so a stall
or a jump is never mistaken for a robot standing or not moving. On it: the
local executor's 120 s idle limit, 10 s no-way-on limit, 3 s give-way wait,
15 s turn timeout and the 2 s commanded-motion window, and the 30 s route
progress watchdog. Also on simulated time: the motion fence, the adapter's
periodic callbacks (`adapters/clock_timers.py`: run as its clock moves, never
on the executor's timers), the server's departure interval, MGG's coverage
(`kTargetStalledS`, `route_retry_s`), guidance, graph and PCI timers, and
`sim_trial.py`'s `--minutes`, `--home` and `--drive-timeout`.

**The simulation holds one factor.** `simulation.realtime_factor` in the
scenario (1 unless set; 0.6 in `6robot_subt_drone.yaml`) is held by the
ARGoS bridge, which never runs above it to make up lost time
(`argos/loop_functions/realtime_pacer.h`). `sim_trial.py` records the
factor and reports the one the run made by simulated minute and every
executor tick that came more than 1 s late. A run is spoiled, and flagged
"rerun", when a minute ran more than 5 % off the factor or a tick came more
than 2 s late.

**Timers that still count wall seconds.** Anything timed with
`time.monotonic()`, `asyncio.sleep`, `create_wall_timer` or `WallRate`
counts wall seconds: at a held factor f a timer of X s runs out after f x X
simulated seconds, the same in every minute of every run. Read from the
code (2026-11-14, 2026-11-17), not each measured. Two of them still judge
motion against the rule above, both inside a recovery manoeuvre and stepped
by the wall-clock state loop rather than the executor: the wedge escape's
2.5 s stall and the tilt retreat's 3 s without progress.

| Timer | Value (wall s) | At factor 0.6 (simulated s) | Where |
|---|---|---|---|
| Local controller recovery: backoff, deadline for MGG's next path | 0.25 / 15 | 0.15 / 9 | `adapters/local_execution.py` `controller_replan_*` |
| Session restart after a failure | 5 | 3 | `adapters/continuous_exploration.py` `RESUME_DELAY_S` |
| Peer separation: close settle, yield hold, peer freshness; peer speeds are per wall second | 4 / 2 / 3 | 2.4 / 1.2 / 1.8; speeds read 0.6 of true | `adapters/peer_separation.py`, `peer_coordination.py` |
| Reservation settle, lease and authority freshness | 0.15 / 3 | 0.09 / 1.8 | `adapters/peer_coordination.py` |
| Terrain no-go zone lifetime | 600 | 360 | `adapters/terrain_exclusions.py` `TTL_S` |
| Wedge escape timeout / stall; tilt retreat timeout / no progress | 15 / 2.5; 20 / 3 | 9 / 1.5; 12 / 1.8 | `adapters/adapter_sim/adapter_sim.py`, `adapters/tilt_retreat.py` (stepped by the 5 Hz wall state loop) |
| Return Home objective probe | 30 | 18 | `adapters/objective_planning.py` `objective_timeout_s` |
| Drone flight supervisor holds and retries | 45 / 20 / 3 | 27 / 12 / 1.8 | `adapters/adapter_sim/drone_bridge.py`, `flight_supervisor.py` |
| MGG local plan period and budget | 0.5 / 0.3 | a plan every 0.3; the budget is CPU time | `mgg_ros/src/local_planner_node.cpp` `create_wall_timer` |
| Nav2 controller, velocity smoother, local costmap | 20 / 20 / 5 Hz | 33.3 / 33.3 / 8.3 per simulated second | upstream `WallRate` / `create_wall_timer` |
| Server: offline after, unattended alert, stop confirmation | 4 / 45 / 5 | 2.4 / 27 / 3 | `server/swarmdeck_server/fleet/registry.py`, `api/state.py` (alerts and liveness only) |

## Six robots: where a tick goes, and holding real time

Measured 2026-11-14 on the workstation (20 threads, RTX 4070), 5 ground robots
and a drone in SubT, 3-minute smokes, `--render gpu --odometry drift`. ARGoS's
tick is one serial chain: its main thread waits in turn on rendering, on the
readback of the sensor images, and on the ROS-side bridge reading the
observation, so the chain's total, not any one core, sets the speed.

| Share of wall time (main thread) | Baseline, RTF 0.55 | Readback patch, 0.85 | No camera, 1.00 |
|---|---|---|---|
| Waiting for the readback thread (`reshapeImageImpl`, float atlas page) | 24 % | 25 % | 15 % |
| Waiting for the render driver thread / GPU, nothing running | 12 % / 11 % | 4 % / 6 % | under 3 % / 3 % |
| Waiting for the render worker (scene sync, submit) | 9 % | 11 % | 12 % |
| Blocked sending the observation to the bridge (`sendto`) | 26 % | 34 % | 28 % |
| Physics, control, sensing (worker threads) | 3 % | 3 % | 3 % |
| Running (packing the observation) | 5.5 % | 6.5 % | 3.6 % |
| Sleeping to hold real time | 0 | 0 | 27 % |

- Scans and odometry arrived at 10.00 Hz of simulated time for all six robots
  in every run, with no gap over 0.10 s.
- Not the limit: ARGoS worker threads and Jolt (physics under 2 % of ARGoS's
  CPU), preemption (threads waited under 2 % for a core; pinning would gain
  nothing), the GPU (31-32 % busy).
- `SWARMDECK_CAMERA_MODALITIES=none` is the trial setting: nothing that plans
  reads the camera, and with no camera the float page holds only lidar faces.
- `deploy/patches/argos/apply_due_rows_readback.py` is the fix for runs that
  keep the cameras; it needs a rebuilt ARGoS image.
- Off ARGoS's path but large: `swarmdeck_mesh_relay.py` runs one thread at
  57-67 % of a core with six robots (3 % with one).

## Six robots driving: the machine, not one process

The 1.00 above was measured with four of five ground robots standing. With
all six moving (`simclock-diag`, 2026-11-17, integ3 build, cameras off, 6
minutes) the workstation itself runs out: an i5-13600K has 6 fast cores (12
threads) and 8 slow ones, and the stack asked for 1580-1740 % of its
"2000 %" at load 20-25.

| Simulated s | Robots driving | ARGoS | sim | MGG | C-SLAM peers | mapping | Total % | Load | RTF |
|---|---|---|---|---|---|---|---|---|---|
| 130 | 2 | 80 | 197 | 393 | 231 | 29 | 972 | 5 | 1.00 |
| 220 | 5 | 89 | 233 | 606 | 312 | 39 | 1347 | 11 | 1.00 |
| 280 | 6 | 92 | 252 | 623 | 419 | 90 | 1617 | 19 | 0.92 |
| 345 | 6 | 97 | 258 | 720 | 519 | 91 | 1742 | 20 | 0.99 |
| 375-415 | 6 | 80-84 | 227-242 | 568-600 | 582-609 | 114-146 | 1690-1721 | 25 | 0.85-0.88 |

- MGG: five local planners at 64-94 % of a core each (their plan period is
  0.5 wall seconds with a 0.3 s budget, so they run back to back), the
  planner nodes 120-170 % together.
- C-SLAM peers grow with the map: 39 % per robot at two minutes, about 100 %
  at six.
- Threads waited 5-17 % of the time for a core (under 2 % with four robots
  standing), and ARGoS's serial chain slowed with them. No single process
  was at its limit: the adapter's ROS thread ran at 50 %, the bridge's two
  threads at 25 % each, `swarmdeck_mesh_relay.py` at 75 %.
- The adapter's ROS thread spends a third of its time fusing the drone's
  scans (`DroneBridge._on_scan_origin`). A burst above 100 % of that thread
  is the one condition found that silences the executor's timers (measured
  off line, `adapters/test/test_clock_timers.py`); that such bursts set off
  the stalls of `fleet6-integ3-r1` is inferred, not observed.

Nothing cheap removes 400 % of load, so the six-robot scenario is paced
(`simulation.realtime_factor` in `configs/6robot_subt_drone.yaml`). At 0.7,
on the integ4 build:

- `simclock-verify`, 8 simulated minutes: 0.70 in every minute, the executor
  ticks of every robot at 5-9 a second with no gap over 0.4 s, total CPU
  1270-1430 % at load 13-31 once all six drove.
- `fleet6-integ4-r1`, 20 minutes: 0.70 to minute 14 (0.698 in three), then
  0.689, 0.688, 0.680, 0.679, 0.684, 0.685; no tick more than 1 s late. MGG
  made 23 local plans per simulated second in minutes 5-15 and 31 in minutes
  15-20 (median 133 and 157 ms). No per-container CPU was recorded.

So 0.7 has no margin over twenty minutes and the scenario is set to 0.6,
which a twenty-minute run has yet to confirm.

## Several stacks at once

`tools/sim_slot.sh COMMAND...` runs COMMAND in a free simulation slot (0-2)
and `tools/sim_slot.sh --all COMMAND...` takes all three for a run of three
or more robots. `SWARMDECK_SIM_SLOT` moves the stack's host ports (slot 0's
plus 100 per slot: server 8080, 8180, 8280) and its reset directory
(`sessions/simulation-reset-slot<N>`); slots 1 and 2 get `-slot<N>` appended
to `COMPOSE_PROJECT`. Each Compose project already has its own network and
IPC namespace, so ROS discovery and shared memory do not cross stacks;
`SWARMDECK_HOST_NETWORK` therefore runs in slot 0 only. Slot 0 also holds the
old `/tmp/swarmdeck-sim.lock`. The dashboard's video assumes slot 0's ports.
Two single-robot stacks have run side by side at real time (the integrator's
runs, 2026-11-14); three at once have not been measured.

A trial that started its stack removes that stack's Compose network and
volumes when it tears it down (`sim_trial.py`, after `sim-up --down`),
unless the project is the operator's `swarmdeck` (in any slot), the trial
attached to a running stack, or `--keep-stack` kept it. Each project and
slot otherwise leaves one network behind, and Docker's address pools ran out
at thirty-six of them (2026-11-18).

## Bistro terrain and deployment

Bistro configurations deploy the fleet on a two-metre grid near `(-13, 5)`,
facing south. The 0.15 m initial anchor height lets bodies settle onto uneven
pavement. Custom start poses can specify `z`; indoor defaults use 0.02 m.

Keep these geometry contracts when changing scenario generation:

- World and target collision meshes use `y_up="false"` and the same transform
  as their visual props. The visual +90° roll already converts glTF Y-up into
  ARGoS Z-up; enabling Jolt's automatic conversion applies it twice.
- Bistro uses its mesh as ground. An additional infinite plane would create
  invisible surfaces. Indoor scenarios need that plane because their collision
  asset excludes the floor slab.
- Target placement samples pavement across the rotated footprint at 5 cm
  spacing, compensates for the model's bottom, and adds 5 mm clearance. Missing
  pavement is a generation error.
- ARGoS composes Euler rotations as `Rx * Ry * Rz`. For Y-up target models,
  use `orientation="0,yaw_degrees,90"` to apply world yaw without tipping them.
- Blocks, spools, disc cones, and foam noodles are nonblocking perception
  targets. RGB-D and LiDAR still see them; large ducks remain collidable.

The simulation step limit is 15 cm for Bunker/Scout and 30 cm for Spot, shared
by MGG and the ARGoS contact helper. These are simulation settings, not hardware
ratings. Traversal requires full-body clearance and static-support checks.
Navigation may still avoid low obstacles seen by its conservative proximity scan. Internal-edge correction prevents false Jolt
contacts at road/manhole seams. See the [physics patch guide](../../deploy/patches/argos/README.md)
for implementation and native regression commands.

Rebuild the ARGoS and simulation images after geometry changes and start a fresh
mapping session. XML transforms, spawn spacing, and assets have regression tests
in the simulation suite. To check rendering with locally built ARGoS plugins:

```sh
server/.venv/bin/python tests/integration/run_visual_test.py \
  --config configs/4robot_bistro.yaml --ticks 60 \
  --outdir /tmp/swarmdeck-bistro-check
```

This short spawn-area check does not validate every curb or the full street.
See [robot visual assets](../../argos/assets/robots/README.md) for regeneration.

## Missing local maps

A running SLAM Toolbox process may still be inactive after a lifecycle service
timeout. Check its state inside the simulation container:

```sh
docker exec swarmdeck-sim-1 bash -c \
```

If configured but inactive, activate it with
Check Nav2 lifecycle states too: a missing map can leave downstream nodes
inactive. Activate only nodes confirmed inactive. Startup staggering and longer
client timeouts reduce contention but cannot recover every lost response.

An active mapper with a **0×0 map** may have initialized its laser model from an
unrendered ARGoS scan (`MaxRange=0`). The bridge drains these packets and withholds
scans until the range is finite and above the minimum. Empty scans with valid
metadata still publish. For an already affected empty mapper, deactivate,
clean up, configure, and activate that node after valid scans arrive. Cleanup
discards its map; do not use this recovery on a working trajectory.

## Keyframe density and loop closures

Capture periods apply in both sensor time and monotonic wall time before cloud
processing. This bounds observation density in slow simulation and processing
cost during replay. Profiles with a physical height band compute scan novelty
above the ground, keeping street returns from hiding changes in nearby walls.
The novelty threshold is 0.25 m; full 3D geometry still uploads. Timestamp,
yaw-rate, and registration gates remain independent checks.


| Signal | Interpretation |
|---|---|
| `queued=0` with increasing keyframes | The ingest worker is keeping up. |
| `accepted_closures` | Accepted scan-pair constraints, including same-robot pairs; not independent revisits or surviving graph factors. |
| `inter_robot_closures` | Connections between robots. Proximity alone does not guarantee valid correspondences. |
| SLAM `/status` → `verification.intra` / `verification.inter` | Cumulative geometric verification outcomes, including convergence, inliers, error, translation, yaw, and degeneracy. |

Inter-robot recall remains a limitation. Same-robot scans can fill the descriptor
shortlist, but reserving peer slots previously caused a false merge in the
disjoint-building regression. Validate recall improvements against false merges
before relaxing thresholds or changing candidate selection.

Adapter changes require a process restart. The simulation entrypoint exits when
its adapter child exits, so use a coordinated simulation restart instead of
killing that child during an active session.
