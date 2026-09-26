# Drone scout

The simulated drone scout (design: `docs/superpowers/specs/2026-09-25-drone-scout-design.md`).

## Pins

| Component | Repository | Branch | Pin |
|---|---|---|---|
| EGO-Planner-Swarm | https://github.com/MISTLab/ego-planner-swarm (fork of ZJU-FAST-Lab/ego-planner-swarm `ros2_version`) | `swarmdeck` | `EGO_REV` in `deploy/docker/Dockerfile.drone` |
| ARGoS | https://github.com/beltrame/argos3 | `drone-scout` | `ARGOS_REF` in `deploy/docker/Dockerfile.argos` and `deploy/compose/docker-compose.yml` |

EGO-Planner-Swarm is GPL-3.0. It runs in the `drone` container as separate ROS
nodes and exchanges only topics with SwarmDeck.

## Building

    docker build -f deploy/docker/Dockerfile.drone -t swarmdeck-drone:local .

The fork's own tests run on tuf in the `deps` stage (`swarmdeck-drone-deps:jazzy`)
with `docker run --rm`, `MAKEFLAGS=-j3` and one colcon worker.

## Measurements

| Date | Revision | What | Result |
|---|---|---|---|
| 2026-09-25 | SwarmDeck `0950428`, `EGO_REV` `7d2e98a` | Jazzy build of ego_planner (planner packages + quadrotor_msgs) | builds; 1 mechanical fix (`cv_bridge/cv_bridge.h` → `cv_bridge.hpp`) |
| 2026-09-25 | SwarmDeck `e6208bb`, `EGO_REV` `7d2e98a` | FastDDS probe, 60 s, perfect tracker (run 1) | rate_hz 99.99, gap_p99_s 0.0103, age_p99_s 0.00049, bspline_rate_hz 1.02, legs 6; healthy |
| 2026-09-25 | SwarmDeck `e6208bb`, `EGO_REV` `7d2e98a` | FastDDS probe, 60 s, perfect tracker (run 2) | rate_hz 99.98, gap_p99_s 0.0103, age_p99_s 0.00047, bspline_rate_hz 1.02, legs 6; healthy |
| 2026-09-25 | SwarmDeck `e6208bb`, `EGO_REV` `7d2e98a` | FastDDS probe, 60 s, perfect tracker (run 3) | rate_hz 99.98, gap_p99_s 0.0103, age_p99_s 0.00042, bspline_rate_hz 1.00, legs 6; healthy |

## Setpoint interface

EGO-Planner's `traj_server` publishes `quadrotor_msgs/PositionCommand` on
`/<robot>/flight/position_cmd` at about 100 Hz. In simulation the setpoint
bridge (`swarmdeck_sim/nodes/drone_setpoint_bridge.py`, in the `drone`
container) forwards either those commands (source `ego`, led along the
command's velocity by `SWARMDECK_DRONE_LEAD_S`) or the adapter's own
setpoints (source `adapter`, on `/<robot>/flight/adapter_setpoint`, for
take-off, landing and hover) to the ARGoS bridge's `/<robot>/flight/target_pose`;
the adapter selects the source on `/<robot>/flight/setpoint_source` and arms
the drone on `/<robot>/flight/arm`. If commands stop for 0.5 s the drone holds
the last commanded position and `/<robot>/flight/setpoint_status` reads `lost`.

On hardware (interface only; built when drone hardware exists) the same
`PositionCommand` and the same source, arming and status topics are served by
a MAVROS bridge to PX4 offboard instead of this node; nothing upstream of it
changes.

## Scripted flight check

`swarmdeck_sim/nodes/drone_flight_check.py` flies the simulated drone through
a fixed script in the SubT hangar and prints a JSON report. It exits 0 when
every gated check passes and 2 otherwise. It needs the `drone_subt` scenario
(`configs/1drone_subt.yaml`): the drone alone at world (-14.5, 0), facing the
gate and the tunnel. Nothing else may fly the drone or send EGO a goal while
it runs.

What it does, in order:

1. Records the subscriptions of `/<robot>/ego/ego_planner` (the same list as
   `ros2 node info`) in `ego_inputs`. EGO must read `/<robot>/scan/points_odom`
   and `/<robot>/odom`, or the check fails.
2. Arms, takes off to 1.2 m on adapter setpoints, and hovers for 5 s. Gated:
   the take-off height is reached; hover drift is at most 0.2 m; the height's
   standard deviation is at most 0.05 m.
3. For each `--speeds` value, flies a 24 m straight line of PositionCommands
   from odom (2, 0) through the gate into the tunnel. The bridge is in `ego`
   mode with its configured lead, `SWARMDECK_DRONE_LEAD_S`. The check waits
   for the bridge to report `waiting` before it sends commands. Gated: the
   bridge reached `ego` status. Reported, not gated: the mean, p95 and maximum
   tracking error.
4. Flies into the hangar wall (world y = 5.5) at 1 m/s, toward a setpoint at
   world y = 7. Gated: the wall counts as hit when ARGoS reports a contact on
   `/<robot>/flight/collision`, or when ground truth shows a stall.
   - The stall: world y at least 4.5, with |dy/dt| below 0.05 m/s for 1
     simulated second.
   - The stall is needed because the contact flag reports penetration only,
     and Jolt holds a drone resting on a wall at zero separation. See the
     ARGoS fork's `drone_mesh` tests.
   - Ground truth must also come within reach of the wall (y ≥ 4.5) and never
     pass y = 5.55.
   - The report has `contact` and `stalled` separately.
5. Descends, disarms, and checks it is disarmed within 0.05 m of its start
   height.
6. Gated throughout: the sensor rates per simulated second. Odometry, IMU
   and lidar must be at least 9 Hz; the camera at least 4.5 Hz.

### Running it

On the sim host (tuf), once per lead, first with no lead and then with 1.0 s:

    cd ~/swarmdeck-ws/swarmdeck
    SWARMDECK_DRONE_LEAD_S=0 ./scripts/sim-up --scenario drone_subt --render gpu --odometry drift
    docker logs swarmdeck-sim-1 2>&1 | grep "ARGoS connected"
    # Real time: 10 Hz of /clock (ros2 topic hz /clock in the sim container).
    docker exec swarmdeck-drone-1 bash -lc 'source /opt/ros/jazzy/setup.bash \
      && source /opt/ego/install/setup.bash \
      && python3 /app/swarmdeck_ros/src/swarmdeck_sim/nodes/drone_flight_check.py \
         --robot robot_0 --speeds 3 5' | tee /tmp/drone-check-lead0.json
    ./scripts/sim-up --down

Repeat with `SWARMDECK_DRONE_LEAD_S=1.0` into `/tmp/drone-check-lead1.json`.

To choose the lead, compare the p95 tracking error at 5 m/s. Above 0.5 m is
too large: that is the drone's width and EGO's clearance
(`optimization/dist0`). The lead with the lower 5 m/s p95 becomes the
default of `SWARMDECK_DRONE_LEAD_S` in the `drone` service of
`deploy/compose/docker-compose.yml`. Until then the default is a 0.0
placeholder.

### Results

Pending: not yet run. The live runs on tuf are deferred until the tuf window
before the run-8 deploy. Record one row per run:

| Date | SwarmDeck | `ARGOS_REF` | Lead (s) | What | EGO inputs | Take-off | Hover drift (m) | Wall max y (contact / stall) | Landed | 3 m/s mean / p95 / max (m) | 5 m/s mean / p95 / max (m) | odom / imu / lidar / camera (Hz) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
