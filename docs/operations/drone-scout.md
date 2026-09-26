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
| 2026-09-26 | SwarmDeck `8e6eaf2`, `EGO_REV` `be1048a` | probe on the SwarmDeck interface: goals on `/robot_0/ego/goal`, 60 s, perfect tracker, FastDDS | rate_hz 100.00, gap_p99_s 0.0102, age_p99_s 0.00058, bspline_rate_hz 1.00, legs 6; `planning/fsm_state` gave `EXEC_TRAJ`, `REPLAN_TRAJ`, `GEN_NEW_TRAJ`, `WAIT_TARGET`; `cancel` took it from `EXEC_TRAJ` to `WAIT_TARGET`; a goal at z 2.5 was flown at z 2.50 |
| 2026-09-26 | `EGO_REV` `3e5a5e3` | `swarmdeck_fsm_check.py` (7 scenarios, real planners, perfect trackers) | all pass. An early goal is flown from the first odometry; before the fix the planner aborted with `std::length_error`. Cancel publishes a stop at the pose, and a peer conflict afterwards makes no replan. Two drones staggered: drone 1 (goal before its odometry) reaches EXEC_TRAJ 0.04 s after its odometry, and drone 0 (goal in WAIT_TARGET) reaches it immediately. With drone 1 up before drone 0, drone 1 flies 0.02 s after drone 0's odometry. A lone drone 1 flies 10.02 s after its odometry (timeout). fsm_state max gap 1.00 s, idle and while planning fails |
| 2026-09-26 | SwarmDeck `44c6564`, `EGO_REV` `3e5a5e3` | probe on the SwarmDeck interface, 60 s, perfect tracker, FastDDS | rate_hz 99.98, gap_p99_s 0.0104, age_p99_s 0.00073, bspline_rate_hz 1.02, legs 6; cancel took EXEC_TRAJ to WAIT_TARGET |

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

## EGO-Planner interface

Each drone's planner runs in `/<robot>/ego` (`deploy/drone/drone.launch.py`).

- `goal` (`geometry_msgs/PoseStamped`, odom frame): any finite x, y and z,
  taken in any state. A goal that arrives before the drone's first odometry is
  kept, and a newer one replaces it; it is planned from the first odometry.
- `cancel` (`std_msgs/Empty`): a real stop. EGO sends traj_server its
  emergency-stop trajectory at the current pose, which is a hover there, and
  shares it with the other drones. It then waits for a goal. Without a goal it
  never replans, not even for another drone's conflicting trajectory.
- `planning/fsm_state` (`std_msgs/String`, transient-local, depth 1): the FSM
  state on every change and once a second from its own timer.
- **Startup handshake.**
  - Drone k announces itself on `/ego/drone_<k>_planning/swarm_trajs`
    (transient-local) with a hover at its pose, goal or no goal. It does this
    once it has odometry and the announcement of drone k−1 (drone 0: odometry
    only).
  - A drone's first goal waits in `SEQUENTIAL_START` until the drone has
    announced itself.
  - If drone k−1 is not running, drone k waits `fsm/sequential_start_timeout_s`
    (default 10 s) after its first odometry. It then logs "No startup
    trajectory from drone k−1 … starting without it" and announces itself
    anyway, so the chain never deadlocks.

The fork's `src/planner/plan_manage/test/swarmdeck_fsm_check.py` checks all of
this against real planner processes with perfect-tracker drones. Run it in an
isolated container (`--network none`, a private `ROS_DOMAIN_ID`) after sourcing
the fork's install.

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

    cd ~/swarmdeck-ws/drone-scout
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
`deploy/compose/docker-compose.yml`. It is 1.0 s (Results below).

Initial arming is retried for at most 10 s, stopping as soon as armed feedback
arrives. An unexpected disarm after that aborts flight commands and exits 2;
the check never re-arms in response to a later disarm.

Run the check once per freshly started stack. The setpoint bridge ignores
trajectory ids it has already seen, and the check numbers its lines from 1, so a
second run on the same stack never engages `ego`. That run fails on
`ego_engaged`.

### Results

Chosen lead: **1.0 s**. At 5 m/s its p95 is 5.96 m, against 7.02 m with no
lead. Both are far above the 0.5 m "too large" bound; see the notes below.

All runs were on tuf (RTX 4070, `--render gpu`, `--odometry drift`) from the
`~/swarmdeck-ws/drone-scout` worktree, with images built at `ARGOS_REF`
`335a2ce2` and `EGO_REV` `7d2e98a`. `/clock` ran at 10 Hz, which is real time.
Each check covered 107 s of simulated time in about 108 s of wall time.

| Date | SwarmDeck | `ARGOS_REF` | Lead (s) | What | EGO inputs | Take-off | Hover drift (m) | Wall max y (contact / stall) | Landed | 3 m/s mean / p95 / max (m) | 5 m/s mean / p95 / max (m) | odom / imu / lidar / camera (Hz) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 2026-09-26 | `dbc88df` | `335a2ce2` | 0.0 | scripted check, SubT hangar/tunnel | both | yes | 0.001 | 5.23 (yes / yes) | yes, -0.002 m | 4.74 / 5.14 / 5.17 | 6.57 / 6.97 / 7.08 | 10.0 / 10.0 / 10.0 / 5.0 |
| 2026-09-26 | `dbc88df` | `335a2ce2` | 1.0 | scripted check, SubT hangar/tunnel | both | **no**: the single arm message was lost; the drone never armed | — | — | — | invalid | invalid | 10.1 / 10.1 / 10.1 / 5.0 |
| 2026-09-26 | `743acd5` | `335a2ce2` | 1.0 | scripted check, SubT hangar/tunnel | both | yes | 0.001 | 5.23 (yes / yes) | yes, -0.001 m | 2.06 / 2.64 / 2.86 | 5.15 / 5.78 / 5.93 | 10.0 / 10.0 / 10.0 / 5.0 |
| 2026-09-26 | `743acd5` | `335a2ce2` | 0.0 | scripted check, SubT hangar/tunnel | **none listed** (discovery race) | yes | 0.001 | 5.24 (yes / yes) | yes, -0.002 m | 4.73 / 5.12 / 5.16 | 6.57 / 6.97 / 7.11 | 10.1 / 10.1 / 10.0 / 5.0 |
| 2026-09-26 | `04e6fc1` | `335a2ce2` | 0.0 | scripted check, SubT hangar/tunnel | both | yes | 0.001 | 5.21 (yes / yes) | yes, -0.001 m | 4.76 / 5.18 / 5.23 | 6.63 / 7.02 / 7.11 | 10.0 / 10.0 / 10.0 / 5.0 |
| 2026-09-26 | `04e6fc1` | `335a2ce2` | 1.0 | scripted check, SubT hangar/tunnel | both | yes | 0.001 | 5.24 (yes / yes) | yes, -0.001 m | 2.11 / 2.80 / 3.02 | 5.32 / 5.96 / 6.14 | 10.0 / 10.0 / 10.0 / 5.0 |

The `04e6fc1` rows are the reference runs; both exit 0. Hover height
standard deviation was 0.023–0.024 m in those reference runs. "Landed" gives the
height relative to the start.

- **EGO inputs.** `/robot_0/ego/ego_planner` subscribes `/robot_0/odom` and
  `/robot_0/scan/points_odom`. The `743acd5` lead-0 run listed no
  subscriptions: a node's name is discovered before its endpoints, and a
  `ros2 node info --no-daemon` taken at the same time also showed none.
  `04e6fc1` waits for the inputs, not only for the name.
- **The wall.** Every valid run reports both a contact on
  `/robot_0/flight/collision` and a ground-truth stall. The drone stops at
  world y 5.21 to 5.24, never past the wall at 5.5.
- **Tracking is far worse than the 0.5 m bound, with either lead.** At a
  steady 3 m/s with the 1.0 s lead (a separate time-series probe, not the
  check), the drone flies at the commanded speed but 1.9 m behind the command.
  Its setpoint, `/robot_0/flight/target_pose`, correctly runs 3 m ahead of
  the command.
  - A proportional position loop with a 1 s lead should close that gap to
    about zero. A constant 1.9 m (about 0.63 s) therefore means the Jolt
    controller acts on a setpoint that is older than the one published.
  - A step in the adapter setpoint first tilts the drone about 0.3 s later in
    simulated time.
  - At 5 m/s the line starts at full speed from rest and lasts only 4.8 s. The
    acceleration transient dominates the p95 there, and the lead cannot
    shorten it: the flight system caps horizontal speed at 5.5 m/s.
  - EGO's own trajectories are limited to 3 m/s², so this line is harsher than
    what EGO flies.
- `/robot_0/ground_truth` twist is NaN while the drone hovers still. It was NaN
  in 98 of 100 messages. The ARGoS bridge's finite-differenced angular velocity
  comes from `ToAngleAxis` of an identity rotation. The check reads positions
  only, so it is unaffected.
