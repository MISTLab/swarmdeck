# Drone scout

The simulated drone scout (design: `docs/superpowers/specs/2026-09-25-drone-scout-design.md`).

## Pins

| Component | Repository | Branch | Pin |
|---|---|---|---|
| EGO-Planner-Swarm | https://github.com/MISTLab/ego-planner-swarm (fork of ZJU-FAST-Lab/ego-planner-swarm `ros2_version`) | `swarmdeck` | `EGO_REV` in `deploy/docker/Dockerfile.drone`; `Dockerfile.sim` builds the adapter's `traj_utils` messages from the same `EGO_REV` (kept equal by `tests/deployment/test_drone_image.py`) |
| ARGoS | https://github.com/beltrame/argos3 | `drone-scout` | `ARGOS_REF` in `deploy/docker/Dockerfile.argos` and `deploy/compose/docker-compose.yml` |
| MGG | https://github.com/MISTLab/MGGPlanner | `ros2` | `MGG_REV` `d033f6c` in `deploy/docker/Dockerfile.mgg`, `Dockerfile.sim` and `Dockerfile.robot-ros2` |

EGO-Planner-Swarm is GPL-3.0. It runs in the `drone` container as separate ROS
nodes and exchanges only topics with SwarmDeck.

**The MGG pin, `d033f6c`, carries drone scout Tasks 16–18** (MGGPlanner
`drone-hooks`, merged onto the `ros2` run-11 fixes; the same pin the ground
robots use, `docs/operations/mgg-exploration.md`).
They add the exploration region (`set_exploration_region`), the battery reach
(`flight_reach_m`), speed-costed bids (`TourBid` `speed_mps`, `reach_m`,
`home`, `leaving`), `leave_fleet`, the `flight_state` home anchor
(`aerial_home_height_m`) and the refusal of `PlanningParams.v_max` <= 0. Every
MGG participant must be rebuilt together (the `TourBid` message changed), and
the drone adapter needs the new `mgg_msgs` services at start: an older pin
stops it.

**It also carries `PlannerConfigState`**
(the published planner configuration of the Task 19 fix round 2 contract,
`.superpowers/sdd/2026-09-25-drone-scout/planner-config-state-contract.md`,
with its Amendment 1: the wall-clock `incarnation` and
`last_plan_generation`). The drone adapter imports
`mgg_msgs/msg/PlannerConfigState` at start and reconciles against it; with a
pin without it the adapter does not start, and with an MGG that never
publishes it "Explore here" and leaving the fleet never count as applied.

## Take-off clearance

Both take-off commands and readiness telemetry check lidar returns from more
than 0.3 m above the ground through `takeoff_height_m + 0.5` m. No scan means
not clear. The horizontal radius is derived from the climb, not fixed at 2 m:

```
radius = takeoff_height_m + 0.5 - (base_height_m + lidar_z) + 0.1
```

The +/-45° lidar first sees a ceiling at a horizontal distance equal to its
height above the sensor. The radius covers a ceiling at the band's top plus
0.1 m margin, while farther walls are beside the climb. The drone's lidar is
below its base: `lidar_z = -0.080` m, `base_height_m = 0.125` m, so its grounded
sensor height is 0.045 m and the default 1.2 m climb needs **1.755 m** clearance.
A wall at 1.64 m therefore still blocks take-off; the earlier ~1.5 m radius
estimate was incorrect.

The SubT pad is now (-18.0, -3.0), yaw 0, spawn z 0.05, with 2.0 m to the
back wall and 2.5 m to the nearest side wall. The test bounds each ground
robot's body by its spec's half-diagonal, `hypot(length, width) / 2`, and
requires the centre-to-pad gap minus that allowance to exceed 1.755 m.
The Spot's allowance is 0.604 m (the Bunker's is 0.643 m); the Spot leaves
about 0.14 m of margin after that conservative bound. This replaces
(-18.0, -2.75), which failed the spec-derived allowance check. The earlier
live scan at that old pad does not validate fixtures at the new position;
a live trial has not yet verified the new pad.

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
| 2026-09-26 | `EGO_REV` `4018fbd` | `swarmdeck_fsm_check.py` (11 scenarios, real planners, perfect trackers) | all pass. A 30 s old retained handshake is refused against live peer trajectories, and the drone passes both live hovers at 1.05 m and 0.93 m; before the fix it flew through both at 0.20 m. A start outside the map with a failing first plan stays in GEN_NEW_TRAJ with 0 trajectories and 0 commands; before the fix it went to EMERGENCY_STOP and traj_server flew it. A replacement goal in SEQUENTIAL_START does not restart the 10 s timeout (EXEC_TRAJ 10.02 s after odometry). After a cancel in SEQUENTIAL_START the handshake still completes and the next goal flies at once. When drone 0 restarts after the handshake, drone 1 keeps flying and both fly new goals |
| 2026-09-26 | SwarmDeck `549dec3`, `EGO_REV` `4018fbd` | probe on the SwarmDeck interface, 60 s, perfect tracker, FastDDS | rate_hz 99.98, gap_p99_s 0.0104, age_p99_s 0.00080, bspline_rate_hz 1.00, legs 6; cancel took EXEC_TRAJ to WAIT_TARGET |
| 2026-09-26 | `EGO_REV` `3c69edd` | `swarmdeck_fsm_check.py` (11 scenarios) plus memory checks | all 11 pass. With `-fsanitize=undefined`, all 11 pass with 0 runtime errors. Under valgrind memcheck (`--track-origins=yes`), early_goal, blocked_start, two_drones_staggered and handshake_keeps_live_peers pass with 0 errors in every planner. Before the peer-odometry guard, memcheck flagged one uninitialised read in BroadcastBsplineCallback (odom_pos_ before the first odometry) |
| 2026-09-26 | SwarmDeck `f32ec41`, `EGO_REV` `3c69edd` | probe on the SwarmDeck interface, 60 s, perfect tracker, FastDDS | rate_hz 100.00, gap_p99_s 0.0103, age_p99_s 0.00047, bspline_rate_hz 1.00, legs 6; cancel took EXEC_TRAJ to WAIT_TARGET |
| 2026-09-26 | `EGO_REV` `13cb46a` | `swarmdeck_fsm_check.py` (12 scenarios) and memcheck | all 12 pass. New `idle_peer_learned_after_odometry`: drone 1 announces itself once, after its timeout, while drone 0 has no odometry, and stays idle; drone 0 merges that broadcast on its first odometry, 2 s after it arrived. At `3c69edd` drone 0 never learned drone 1. valgrind memcheck: early_goal, two_drones_staggered and idle_peer_learned_after_odometry pass with 0 errors in every planner |
| 2026-09-26 | SwarmDeck `441f2f8`, `EGO_REV` `13cb46a` | probe on the SwarmDeck interface, 60 s, perfect tracker, FastDDS | rate_hz 100.00, gap_p99_s 0.0103, age_p99_s 0.00044, bspline_rate_hz 1.02, legs 6; cancel took EXEC_TRAJ to WAIT_TARGET |
| 2026-09-26 | `EGO_REV` `1a7bec4` | rolling-map gtests and FSM checks on tuf | 15 gtest cases pass (5 window, 9 occupancy/inflation plus timing); all 13 FSM scenarios pass. Idle peer after 20 s: 1.30 m clearance (before fix: 0.20 m); no idle refresh reaches traj_server |
| 2026-09-26 | SwarmDeck `d464e74`, `EGO_REV` `1a7bec4` | rolling-map probe, 60 s, perfect tracker, FastDDS | rate_hz 99.98, gap_p99_s 0.01026, age_p99_s 0.00041, bspline_rate_hz 1.02, legs 6; no failures |
| 2026-09-26 | `EGO_REV` `a20da68` | rolling-map gtests and FSM checks on tuf | 24 gtest cases pass (7 window, 17 grid map). The inflation oracle now includes an obstacle at z index 0, whose inflation crosses the z modulo seam; with the seam's second fill disabled, the z and diagonal oracle tests fail. The < 20 ms mean timing gate is opt-in (`EGO_ASSERT_RECENTER_TIMING`) and passes when set: mean/max x 4.14/4.95, z 12.17/17.44, diagonal 15.27/18.46 ms. All 13 FSM scenarios pass |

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
- **Idle visibility.** With odometry and no active trajectory, the planner
  broadcasts a fresh stationary hover at its current pose every second on
  `/ego/broadcast_bspline`, including after cancel. It uses the startup
  announcement builder and never sends these refreshes to traj_server or
  repeats the startup chain.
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
  - A handshake received later than a peer's own broadcast trajectories never
    replaces them: its entries only fill a missing peer or one with an older
    trajectory (by start time).
  - The announcement hover is a message of its own, built from the odometry,
    not the drone's flown trajectory. Until its first successful plan nothing
    is flown, so the safety check and emergency stop stay off; a drone whose
    first plan keeps failing stays in `GEN_NEW_TRAJ` and sends traj_server
    nothing. Peer broadcasts received before the drone's first odometry are
    kept (the newest per peer) and merged on it, so an idle peer that announced
    itself early is not lost.
  - After a drone has announced itself it ignores the chain: a predecessor
    that restarts later does not hold it back.

**The adapter's side** (`adapters/ego_link.py`, `adapters/ego_route.py`).
Nothing on `goal`, `cancel` or `fsm_state` says which goal a state is about,
and the two command topics have no order between them. In run drone-3mps
(diag-drone3 §1.2) EGO kept planning a goal for 10 s after the adapter
had moved on, then applied a newer goal and an older cancel after it; the
next two routes were failed on that and exploration was blocked. So:

- A route's goal sent while EGO is still planning (`GEN_NEW_TRAJ`,
  `REPLAN_TRAJ`, `EMERGENCY_STOP`) counts EGO's planning as its own only
  once EGO's state has changed after the send; until then EGO has not
  taken it.
- A goal EGO has not taken, or has dropped (`WAIT_TARGET` after taking it,
  short of arrival), is re-sent every 3 s (`plan_timeout_s`), at most
  `MAX_GOAL_RESENDS` (3) times per goal; the adapter logs "EGO has not
  taken or has dropped its goal … re-sending it". A goal still not taken
  6 s after its last sending fails as "did not take the goal" (15 s in
  all, inside the 20 s stall window). Re-sends never send a cancel: a
  cancel could overtake them.
- A scouting route arrives where EGO stops short (diag-drone4 §1.2): EGO's
  B-spline has a free end held by a soft terminal cost, and a leg shorter
  than `fsm/thresh_replan_time` (1 s) is never replanned, so EGO went to
  `WAIT_TARGET` 0.5-1.4 m short and every re-send stopped short again
  (74 re-sends in run drone-r2, about 4 min of hovering). `WAIT_TARGET`
  for the route's final goal, taken and attributed to it, within EGO's
  `fsm/thresh_no_replan_meter` (1 m, `EGO_NO_REPLAN_M`), with the drone
  slower than 0.2 m/s (`EGO_SETTLED_MPS`), is arrival. Only with
  `ego_commands: ordered`: a legacy link's attribution is a state-change
  heuristic, so its scouting routes keep 0.5 m (review r0 #4). Operator
  goals and the way home still arrive within `EGO_ARRIVAL_M` (0.5 m). EGO's
  clearance is unchanged; the next scouting plan starts from wherever the
  drone stopped.
- `fleet.drone.ego_commands: ordered` switches to lane ego-exec's ordered
  commands (the fork's `src/planner/plan_manage/test/README.commands.md`):
  one reliable keep-all `traj_utils/PlannerCommand` publisher on `command`
  (`sequence`, `command` GOAL=1 or CANCEL=2, `goal`), goals and cancels
  from one strictly increasing sequence. The issued high-watermark is kept
  in `$SWARMDECK_ADAPTER_STATE_DIR/<robot>-ego-sequence` (default
  `/app/sessions/adapter-state`, the host's `sessions/adapter-state`). It is
  written durably a block of 10^6 ahead of use, and a restart starts at the
  larger of it and the wall clock in nanoseconds. So neither a crash nor a
  clock rollback makes an adapter restart reuse a sequence a surviving EGO
  has applied (review r0 I4). And
  `traj_utils/CommandState` on `planning/command_state` (reliable,
  transient-local: `command_sequence` applied, `goal_sequence` applied,
  `state`). A state counts for a goal only when its goal sequence is the
  goal's, it is not `INIT`, and no cancel sent after the goal has been
  applied (`command_sequence` at or past it). A command sequence that falls
  (EGO restarted) is a new session, which holds none of the adapter's
  goals: the adapter drops the route and resumes its objective from a
  fresh plan (EGO health, below); nothing is replayed to the new EGO.
  Launch sets `fsm/ordered_commands` then.
  `ordered` is the default since `EGO_REV` `2f5afcc`, and
  `configs/5robot_subt_drone.yaml` names it. `legacy` stays for sessions
  whose EGO takes goals from a tool on the old topics:
  `configs/1drone_subt.yaml`, for `drone_flight_check.py --ego`, which
  refuses to fly when EGO subscribes only `command`. With ordered commands
  EGO has no `goal` or `cancel` subscription, so a tool publishing there is
  ignored. An adapter on `ordered` facing an EGO launched with
  `fsm/ordered_commands: false` still sees `CommandState` (EGO publishes it
  in either mode) but never an acknowledgement of its own sequences; an
  older EGO without the interface publishes none at all. Either way EGO
  never takes its goals and the routes fail as not taken. The
  adapter's `traj_utils` is a messages-only build of the same revision in
  the sim image (`deploy/docker/build-ego-msgs.sh`), with the drone image's
  type hashes. The sequence directory is under the sim service's
  read-write `sessions` mount. On hardware no drone adapter exists yet
  (setpoint interface only, above): whatever runs one must install the same
  messages and give it a writable, persistent
  `$SWARMDECK_ADAPTER_STATE_DIR`.
- An occupied-start retreat starts only on an `OCCUPIED_START` that is
  the current goal's by the same attribution; one already under way (owned
  by its goal generation) goes on. A stale one for the previous goal used to
  start a retreat whose cancel cancelled the new goal (review r0 I5).
- Whenever the adapter stops EGO (a route's end, a cancelled route, an
  occupied start), its hold and the relay's switch to the adapter's
  setpoints go first, the cancel after: EGO applies a cancel only once its
  current optimizer attempt returns.

`tests/integration/ego_ordered_commands.sh` checks the ordered path end to
end on tuf, outside the pytest gate: EGO from both images' pinned revision,
launched by `drone.launch.py` from `configs/5robot_subt_drone.yaml`, and the
adapter's own `_create_ego_link` in the sim image. It replays diag-drone3
§1.2 (goal B, the cancel meant for A and goal C while EGO grinds an
unreachable goal A: C is taken, a late copy of the cancel and a legacy
cancel are dropped, every `CommandState` names its goal) and restarts the
adapter twice against the same EGO, once with its clock set back:

    EGO_IT_DRONE_IMAGE=swarmdeck-drone:<tag> EGO_IT_SIM_IMAGE=swarmdeck-sim:<tag> \
      tests/integration/ego_ordered_commands.sh

Its `respawn` phase (lane ego-health) kills EGO with SIGKILL mid-goal: the
launch must respawn it, and the adapter's `EgoHealth`, fed as the bridge
feeds it, must see it down, the new session and its heartbeat back, after
which a fresh goal is applied and flown.

## EGO health (lane ego-health)

Run drone-r5 (diag-drone7): EGO-Planner grew to 20.8 GB in a replan storm,
the host's global OOM killer killed it, nothing restarted it, and the
adapter retried exploration 3 times and the way home 40 times over 290 s
before landing away. Three defences:

- **Respawn.** `drone.launch.py` starts `ego_planner` and `traj_server`
  with `respawn=True`, `respawn_delay` 2 s (`EGO_RESPAWN_DELAY_S`).
- **The fix itself.** `EGO_REV` `7f89de2` (lane ego-oom) bounds one
  replan's initial path and backs off a `REPLAN_TRAJ` that keeps failing
  (20 ms doubling to 0.5 s) instead of replanning every 10 ms tick.
- **Memory bound.** The compose `drone` service has `mem_limit` and
  `memswap_limit` `${SWARMDECK_DRONE_MEM_LIMIT:-4g}`: a runaway EGO, the
  container's largest process by far, is killed by the container's own
  OOM killer, and the launch respawns it; the sim, MGG and the adapter's
  websocket keep their memory. EGO runs at about 176 MB RSS and 1.0 GB VSZ
  (tuf, the integration harness), traj_server 47 MB, the setpoint bridge
  about 90 MB. A per-process `ulimit -v` was not used: EGO's normal
  virtual size (1.0 GB, threads and DDS mappings) is unrelated to what it
  uses and grows with threads, so a virtual-memory bound tight enough to
  matter risks failing a healthy allocation. With several drones in one
  container the 4 GB still leaves room (about 0.3 GB each); raise
  `SWARMDECK_DRONE_MEM_LIMIT` for many. No hardware drone deploy exists
  (setpoint interface only); one must bound EGO the same way (its own
  cgroup, e.g. a container or a systemd `MemoryMax=` with `MemorySwapMax=0`)
  and respawn it.
- **The adapter's watch** (`adapters/ego_health.py`, the drone bridge and
  `adapters/flight_supervisor.py`). EGO publishes its state at least once
  a second from its planning thread, idle and while planning fails. No
  heartbeat for 5 s is EGO down: its node gone from the ROS graph (read
  only while a beat is late) is a dead process, its node still listed a
  stall (a hung planning loop, drone-r5's replan 8399). A new session (the
  command sequence falling, or the state back to `INIT`) is an outage too,
  however fast the respawn; from then on no goal of the route is sent and
  no route accepted, before the flight tick has acted. A route commanded
  for 60 s (`EGO_STALL_S`) without the drone getting 1 m from where it
  was, heartbeat alive (stuck in `REPLAN_TRAJ`, planning failing again and
  again), is a stall too; breaks between routes up to 10 s are bridged, a
  longer one resets it, and it never runs while EGO has no goal. 60 s is
  above the longest such stretch of a healthy EGO in runs drone-r3 to r5
  (24.8 s replaying r3-r5 through this detector), and such a stall ends only with a new EGO
  session. EGO is back once heartbeats received span 2 s, none more than
  2.5 s apart; one beat then silence is no recovery. An outage within 30 s
  of the last recovery keeps the landing grace of the first.
  Every such event (a timeout found by anyone, telemetry included, a
  stall, a restart, an outage's end) bumps an invalidation generation
  under the monitor's lock; every route captures it when `follow_path`
  is entered, and a goal is published only under that same lock while
  EGO is up and the generation is still its route's. Recovery never
  resets it: a route planned before an outage or restart is never sent,
  even if EGO came back meanwhile, and the supervisor, seeing the
  generation moved, drops the route and resumes with a fresh submission. A FSM that
  does not change state (idle in `WAIT_TARGET`) is no stall.
  While flying or returning (not holding over the pad) the critical alert
  `ego_down` is raised, the route dropped and
  the drone held; every route is refused, exploration does not start, the
  blocked-exploration retries and the route-home retries pause and a
  failed route home is not counted. Still down after
  `fleet.drone.ego_down_land_s` (default 20 s), the drone lands at the
  nearest safe site (the land-away site with its peer and foreign-pad
  checks), alerting `landing_away` ("trajectory planner down"); with no site
  it holds and the battery paths and the emergency landing stay. Holding
  over an unusable pad needs no planner and lands on a home site as soon as
  one appears; past the grace it lands at the safe site nearby instead of
  waiting for one. Back
  before that (`ego_recovered`, info, 30 s), exploration resumes if it was
  exploring (or held for a blocked retry), and a return resumes with a
  fresh route and attempt count. An operator task is broken off and an
  operator goal dropped; neither resumes, nor anything after an operator
  stop. The judge (`scripts/drone_run_report.py`) reports each `ego_down`
  period while airborne, its length and how it ended, and flags them.

The fork's `src/planner/plan_manage/test/swarmdeck_fsm_check.py` checks all of
this against real planner processes with perfect-tracker drones. Run it in an
isolated container (`--network none`, a private `ROS_DOMAIN_ID`) after sourcing
the fork's install.

## No-plan watchdog and no-route landing

```yaml
fleet:
  drone:
    no_plan_return_s: 90
    no_plan_land_s: 30
```

Both bounds are finite, positive **monotonic seconds**, not simulation time.
An active exploration session is not proof of an executable route: `waiting`
behind MGG's repeated “no path” replies counts. After `no_plan_return_s`
without an accepted flight path, the drone alerts `no_plan` (warn) and uses
the existing persistent return. The clock spans subsequent blocked holds and
automatic restarts. An executable path, operator takeover or EGO outage
resets it. Existing return/landing tasks are not interrupted.

The 90 s default leaves at least 30 s beyond the longest recovered r3–r6
wait: r4 had 58.15 recording seconds in `waiting`, and up to 59.15 s between
active-route samples. A 60 s bound had too little sampling/jitter headroom.
The return continues retrying refused routes. Once refusal persists for
`no_plan_land_s` after the first refusal, the drone lands at a qualified
nearby site (`landing_away`); an executable return path clears this clock.
The per-tick away-site search is requested only after refusal (or the
existing battery/EGO conditions); the existing once-per-second fallback
budget probe remains unchanged.

**No route and no qualified site:** check the point directly under the drone.
It must pass `landing_check` (at least 90% of the footprint cells observed,
height range no more than 0.10 m), have its ground strictly below the
underside, and be clear of fresh peers and other robots' pads. No lateral
approach, home tolerance or relaunch/take-off clearance is required. If it
passes, begin a controlled vertical landing immediately, without waiting
for battery depletion: `landing_away`, reason **`no route and no site:
vertical descent`**. It is not an emergency landing and authorizes no
recharge. The normal descent/touchdown controller and peer/pad rechecks
remain in use.

If any check fails, hold between return retries and raise **critical
`no_landing_site`**, requesting operator intervention. Each directly-under
refusal is logged and included in the alert with its check and measured
values: unobserved fraction/footprint height range, ground and underside
heights, or peer/pad position, distance and required clearance. Unknown or
uneven ground and peer/pad refusals are never waived. The critical-battery
emergency landing remains the last resort, unchanged. The normal away-site
search already tries the directly-under point first, so this independent
fallback will usually agree with it; it cannot make the unknown r6 refusal
safe merely by changing policy.

EGO health owns outages: respawn, then the existing grace/landing policy.
No-plan escalation cannot land while EGO is down. If EGO recovers during a
no-plan return, the return reason survives; retries and the refusal grace
start afresh. This also covers a restart observed only as a generation
change between ticks.

Every fresh MGG session has a first-path deadline: drones use
`no_plan_return_s`; ordinary ground sessions use `FIRST_PATH_WAIT_S` (60 s)
in `adapters/exploration.py`. A repeated `waiting` message cannot extend it.
Controller recovery and pad-retry pauses own their own deadlines and are
exempt, preserving the ground robots' no-go windows and 10/20/40/60 s pad
retry ladder.

The run report records no-plan periods even for old logs. It credits a
return escalation only with `no_plan`/`blocked_return`, and a landing only
with an explicit no-plan or vertical-fallback `landing_away` reason. A
later low-battery return or critical emergency landing is not credited to
this watchdog. `flight.no_plan_s` exposes the tracked wait on new adapters.

## Rolling lidar map

EGO's `plan_env` stores a drone-centred rolling window, not a whole-mission
box. Launch sets `grid_map/window_size_{x,y,z}` to 24 × 24 × 8 m and
`grid_map/resolution` to 0.1 m: 4,608,000 cells, about 51 MB of voxel arrays
(float log-odds and inflation/raycast bookkeeping), independent of mission
size. The legacy `map_size_*` parameters are declared but ignored.

Odometry recentres the window on voxel crossings. Global voxel indices wrap
into fixed storage; entering cells start unknown and departed occupancy is
forgotten. Inflation is refreshed only in entering slabs and affected edge
bands. Outside the window is blocked; unknown cells inside remain free for
planning. The window contains the planning horizon horizontally; vertically,
consecutive EGO goals must lie within 3.5 m of the drone's height. The route
adapter must subdivide climbs and descents accordingly. The window's edges
fall on 0.1 m voxel boundaries, so this leaves 0.4–0.5 m of margin above and
0.5–0.6 m below. A goal beyond the window can make planning fail; it is not
permission to plan across its blocked edge.

The mapper consumes only lidar: `grid_map/cloud` maps to
`/<robot>/scan/points_odom`, and `grid_map/cloud_origin` maps to
`/<robot>/scan/origin_odom` (`geometry_msgs/PointStamped`). Both must be in the
robot's odometry frame and carry **exactly the same timestamp**. Rays start
at that sensor origin, not at the drone pose. Only hits inside the window are
fused; returns outside it carve free-space misses up to the nearer of the
window edge and `max_ray_length`. This is the Task 10 review's deliberate
change from the original spec's "only lidar points inside the window" rule,
which discarded useful clearing rays. The sensor timeout starts on the first
odometry even if no cloud/origin pair ever arrives. Upstream depth-image inputs are removed. The DDS probe publishes
both members of the pair.

At EGO `1a7bec4`, tuf's default-window benchmark (0.25 m inflation, boundary
wall, 100 alternating one-cell x shifts) measured 4.18 ms mean / 4.96 ms max;
a later full-suite run measured 4.37 ms mean / 7.21 ms max.
Recentring runs on odometry callbacks, but no storage work is done until the
voxel index changes (30–50 crossings/s along one axis at 3–5 m/s). This is
not a worst-case multi-axis or real-flight latency guarantee.

At `c5dd468`, stronger benchmarks populate an entire boundary plane (40 m
rays, rather than an 8 m lidar disc), with 100 alternating one-cell shifts:

| Shift | Mean (ms) | Maximum (ms) |
|---|---:|---:|
| x, dense wall | 4.21 | 6.11 |
| z, dense ceiling | 12.54 | 16.86 |
| x/y/z diagonal, dense ceiling | 16.35 | 27.51 |

Inflation now iterates only the clear-box intersection and fills contiguous
z spans (splitting at the modulo seam). These tests always print the
measurement; they gate mean < 20 ms (not a 10 ms deadline) only when
`EGO_ASSERT_RECENTER_TIMING` is set, as the margin is small for slower or
loaded runners. Vertical/diagonal recentering can still delay planner timers
in the single-threaded executor; real-flight latency remains to be measured.

## Scripted flight check

`swarmdeck_sim/nodes/drone_flight_check.py` flies the simulated drone through
a fixed script in the SubT hangar and prints a JSON report. It exits 0 when
every gated check passes and 2 otherwise. It needs the `drone_subt` scenario
(`configs/1drone_subt.yaml`): the drone alone at world (-14.5, 0), facing the
gate and the tunnel. Nothing else may fly the drone or send EGO a goal while
it runs.

What it does, in order:

1. Records the subscriptions of `/<robot>/ego/ego_planner` (the same list as
   `ros2 node info`) in `ego_inputs`. EGO must read `/<robot>/scan/points_odom`,
   `/<robot>/scan/origin_odom`, and `/<robot>/odom`, or the check fails.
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

Chosen lead: **1.0 s**, reselected after the lag fix: 5 m/s p95 **4.01 m**
versus **5.80 m** with no lead. The original discontinuous-start check still
exceeds the 0.5 m bound. The steady-state bias is fixed; start-up dynamics and
10 Hz observation age remain. See "Lag investigation" below.

The historical runs below were on tuf (RTX 4070, `--render gpu`, `--odometry drift`) from the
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
- The historical steady 3 m/s error was about 1.9 m despite fresh setpoints.
  **The inference that all of this was transport delay was incorrect.** The
  dominant error was biased attitude derivative feedback in Jolt, below.
- Historical stationary ground-truth twist contained NaNs. This is now fixed
  in SwarmDeck's finite-differenced angular velocity, below.

### Lag investigation (2026-09-26)

Flight-check revision `59cb6a9`, ARGoS **`90a4c804`**. Only the ARGoS image
was rebuilt; the existing drone image was retained. These are scripted
PositionCommands, not EGO-generated flights. Every check used a fresh stack
in `~/swarmdeck-ws/drone-scout`, GPU rendering and drifting odometry, followed
by `sim-up --down`.

| Lead | 3 m/s mean / p95 / max (m) | 5 m/s mean / p95 / max (m) | Hover z std (m) | Wall max y (contact / stall) | Landed height (m) |
|---|---|---|---|---|---|
| 0 | 3.313 / 3.503 / 3.511 | 5.434 / 5.802 / 5.844 | 0.02471 | 5.225 (yes / yes) | -0.00218 |
| 1.0 | 0.522 / 1.589 / 2.103 | 3.114 / 4.012 / 4.201 | 0.02494 | 5.226 (yes / yes) | -0.00199 |

Both exit 0: EGO inputs present, take-off, hover, wall and landing gates pass.
Hover drift is below 0.001 m; odom/IMU/lidar/camera rates are approximately
10/10/10/5 Hz. Exact hover z std is slightly above the historical
0.023/0.024 m, still below the 0.05 m gate; the altitude controller is unchanged.
Steady real-time factor from exchange timestamps is 1.000 before and after
(the independent `/clock` probes including startup give 1.001 and 1.004).
All 2,600 monitored ground-truth twists are finite, including at rest.

**Where the lag was.** Same-host monotonic traces correlated ROS callbacks,
command packets, ARGoS receipt and the controller's `SetTargetPosition`:

| Stage | Before median / p95 (ms) | After, lead 1 median / p95 (ms) |
|---|---|---|
| ROS publish → callback | 0.273 / 0.453 | 0.286 / 0.489 |
| Latest callback → packet | 16.56 / 17.19 | 4.48 / 5.36 |
| Packet → ARGoS receipt | 99.77 / 100.68 | 11.98 / 16.65 |
| Receipt → SetTargetPosition | 12.28 / 15.85 | 0.156 / 0.274 |
| Selected setpoint publish → SetTargetPosition | 128.79 / 132.66 | 16.85 / 22.56 |

The latest sample is selected at each 10 Hz exchange; these ages do not count
samples superseded before selection or the subsequent 100 ms hold interval.
QoS/executor backlog was **not** the dominant cause; neither was changed.
A rare 334 ms callback-age outlier occurred in the lead-0 run, not a sustained
queue. Commands now drain every 100 Hz simulator tick in streaming mode;
sensor exchange bandwidth and lockstep behavior are unchanged.

The larger error was in Jolt's roll/pitch target-rate feedforward. At 3 m/s,
10 Hz position commands jump by 0.3 m. The 1 ms physics step differentiates
the corresponding pitch jump to about +92 rad/s, clipping it to +3, but
retains the approximately -0.917 rad/s derivative between commands. This
asymmetry produces a DC bias equivalent to roughly **0.5 s / 1.5 m**, not
an old setpoint. A native no-ROS staircase regression measured **1.614 m**
steady error. Derivative on measured angular velocity, with roll/pitch gains
50/10 to separate the attitude and velocity bandwidths, reduces that to
**0.178 m** (max 0.179 m), the remaining sample-and-hold error. Yaw is unchanged.
The fast corridor test now returns to commanded y=0 rather than remaining
friction-wedged near y=0.4; its 0.3 m tolerance and safety gates are unchanged.
All 85 Jolt/drone tests pass. Instrumented native flights stay below torque
and thrust limits: peak 0.273/0.5721 Nm and 13.266/15 N; at 5 m/s,
0.0543 Nm and 8.353 N.

**Remaining dynamics, not a claim of universal physical impossibility.**
The corrected native model, even with zero ROS transport, has 3 m/s p95
0.925 m over the check's t>1 s window: at t=1 s it has moved only 1.514 m
against a 3 m command. Live steady tracking is around 0.48 m in the 10 Hz
reported odometry (some of that is observation age), rather than about 2 m.
At 5 m/s, the live drone reaches about 5.5 m/s at 1.5 s, already about 4 m
behind; only 0.5 m/s spare speed remains to recover before the 4.8 s line ends.
The 0.5 m whole-line target is not achieved with the prescribed lead choices
and this start-from-rest script. This does not prove it impossible with other
trajectories or controllers.

An additional fresh-stack diagnostic used an acceleration-limited start at
EGO's configured **3 m/s²**, lead 1.0, without changing the reference check:

| Speed | Whole-line mean / p95 / max (m), including start | Settled mean / p95 / max (m) |
|---|---|---|
| 3 m/s | 0.474 / 1.081 / 1.307 | 0.384 / 0.509 / 0.515 |
| 5 m/s | 0.869 / 1.556 / 1.756 | 0.643 / 0.853 / 0.875 |

"Settled" starts 3 s after the acceleration ramp ends; errors use the latest
10 Hz odometry as the original check does. All other flight gates pass. The
3 m/s mean steady error is below 0.5 m, but whole-line p95 is still above
0.6 m. No further gain or lead tuning was done. Real EGO flights and clearance
validation remain necessary before claiming 0.5 m tracking in tunnels.

**Stationary twist.** The actual failure is `acos(w)` in `ToAngleAxis` when
roundoff puts a near-identity delta quaternion's w slightly above 1 with a
nonzero vector part (exact identity is already guarded upstream). The bridge
now uses `2*atan2(norm(vector), w)`, with a zero-vector guard and shortest-angle
folding. Unit tests cover near identity, identity, quaternion sign and signed
turns. This prevents angular NaNs spreading into base-link linear velocity.

**Tracing again.** Set `SWARMDECK_FLIGHT_TRACE=1` on `sim-up`. Both `sim` and
`argos` emit `FLIGHT_TRACE stage robot monotonic_ns ...`. Callback records
carry wall-clock publication age and odom x; packet records carry observation
tick, world x and odom x; exchange/controller records carry packet/current
tick and home x. `position`/`velocity` records give contemporaneous home-frame
x / world-frame vx. Tracing is off by default and does not change the protocol.

The arming safety fix was also checked live: an external disarm after armed
acknowledgement makes the check exit 2, and no later True arm command appears.

## EGO in the stack

`drone_flight_check.py --ego` has EGO-Planner fly the drone, instead of the
scripted lines and the wall run.

**Sequence:**
1. Take-off and hover on adapter setpoints, as in the scripted check.
2. The bridge switches to `ego`, and the check sends two odometry-frame goals
   on `/<robot>/ego/goal`, at cruise height: through the gate into the tunnel
   to (26, 0), then back to (2, 0).
3. The adapter takes over again, holds, and lands.

**Gates:**
- **Legs:** both reached, within 0.5 m horizontally and within 60 s each.
- **Collisions:** none, from `/<robot>/flight/collision`.
- **traj_server's commands:** at least 90 Hz, gap p99 at most 30 ms and age
  p99 at most 20 ms.
- **EGO's replanning:** at least 0.5 Hz of `planning/bspline`.
- **The scripted check's other gates**, except the lines and the wall.

**Failure path.** It covers everything from the switch to `ego` until the
handover back to the adapter. A leg timeout, a collision, an exception or
Ctrl-C there stops the goals. Then:
1. It cancels EGO.
2. It switches to the adapter and holds at the current pose.
3. It lands vertically in place.
4. It disarms only after fresh odometry confirms touchdown, or after the 30 s
   landing deadline.

Ctrl-C is deferred during recovery, and every stage runs even if an earlier
one fails. The report's `ego.failure` and `ego.recovery` describe what
happened, and the check exits 2.

On tuf, one fresh stack per speed:

    cd ~/swarmdeck-ws/drone-scout
    SWARMDECK_DRONE_SPEED_MPS=3 ./scripts/sim-up --scenario drone_subt --render gpu --odometry drift
    sleep 120
    docker exec swarmdeck-drone-1 bash -lc 'source /opt/ros/jazzy/setup.bash \
      && source /opt/ego/install/setup.bash \
      && python3 /app/swarmdeck_ros/src/swarmdeck_sim/nodes/drone_flight_check.py \
         --robot robot_0 --ego' | tee /tmp/drone-ego-3.json
    docker stats --no-stream --format '{{.Name}} {{.MemUsage}}' swarmdeck-drone-1
    ./scripts/sim-up --down

Repeat with `SWARMDECK_DRONE_SPEED_MPS=5`.

The results below are from tuf (RTX 4070, `--render gpu`, `--odometry drift`), with images built at the pins. `/clock` ran at real time. The bridge lead was the default 1.0 s. DDS was FastDDS with `deploy/dds/fastdds_large_data.xml`. In each run, EGO's `manager/max_vel` was read back from the running planner (3.0 or 5.0), with `max_acc` 3.0.

| Date | SwarmDeck | `EGO_REV` | `ARGOS_REF` | Lead (s) | What | Legs reached | Collisions | Commands: rate (Hz) / gap p99 (ms) / age p99 (ms) | Replan rate (Hz) | Drone container memory | DDS |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 2026-09-26 | `6e7acce` | `a20da68` | `90a4c804` | 1.0 | EGO through the SubT gate, speed 3 (run 1) | 2 of 2 | none | 100.00 / 10.3 / 0.45 | 1.00 | 291 MiB | FastDDS |
| 2026-09-26 | `6e7acce` | `a20da68` | `90a4c804` | 1.0 | EGO through the SubT gate, speed 5 | 2 of 2 | none | 100.00 / 10.6 / 0.63 | 1.06 | 351 MiB | FastDDS |
| 2026-09-26 | `6e7acce` | `a20da68` | `90a4c804` | 1.0 | EGO through the SubT gate, speed 3 (run 2, `max_vel` read back) | 2 of 2 | none | 100.00 / 10.6 / 0.52 | 0.97 | 347 MiB | FastDDS |

- **Result.** All three checks exit 0, with no failures and no recovery.
  - `states_seen`: `EXEC_TRAJ`, `GEN_NEW_TRAJ`, `REPLAN_TRAJ`, `WAIT_TARGET`.
  - Both flights lasted about 26 s at 3 m/s and 17 s at 5 m/s, for about 50 m.
- **The rest of each check:**
  - hover drift 0.001 m, and the height's standard deviation 0.024 m;
  - landed and disarmed within 0.002 m of the start height;
  - odometry, IMU and lidar at 10 Hz, and the camera at 5 Hz.
- **In-stack FastDDS.** The command stream from traj_server matches the
  isolated probe: 100 Hz, gap p99 about 10 ms and age p99 below 1 ms. The
  measured lag does not appear on FastDDS, so CycloneDDS was not needed.
- **Memory.** The drone container stayed at 0.3–0.35 GiB. That is well under
  1 GiB with the rolling map.
- **Failure path.** It did not trigger in these flights. It is covered only by
  unit tests and by fake-drone ROS runs of timeout, collision and Ctrl-C
  (Task 11 fix rounds).
- **Collisions.** "None" is ARGoS's contact flag, which reports penetration
  only (see "Scripted flight check"). A stall at a wall would also have
  failed the leg.

## Adapter smoke test in SubT

The drone adapter (`DroneBridge`), driven through the server: registration,
the flight commands, Explore on EGO routes, and Return Home. One fresh stack on tuf:

    cd ~/swarmdeck-ws/drone-scout
    ./scripts/sim-up --scenario drone_subt --render gpu --odometry drift --build

Checks, all through the server:
- `GET /api/fleet` for registration and `robot_state.flight`;
- `POST /api/robot/robot_0/goal` for navigate goals (odometry-frame x, y, optional z);
- GUI-socket messages (`flight_command`, `start_explore`, `return_home`, `stop_all`), sent from a small client inside the `server` container;
- ROS topics in the `drone` container: `/robot_0/ego/goal`, `/robot_0/ego/planning/fsm_state` and `/robot_0/flight/setpoint_source`.

The stack was up for 13 minutes.

| Date | SwarmDeck | `EGO_REV` | `ARGOS_REF` | Registration | Navigate while landed | Take-off | Explore | Return Home | Land at the pad | UI |
|---|---|---|---|---|---|---|---|---|---|---|
| 2026-09-27 | `eee5bcd` | `a20da68` | `90a4c804` | pass: `flight` and `battery` capabilities, `flight.state` `landed`, `takeoff_ready` true | pass (qualified): "the drone is landed; take off first" | pass: `taking_off` → `flying` in about 8 s, `height_m` 1.2 | pass (qualified): about 60 s of MGG paths flown by EGO; collision alert | **fail**: MGG refuses the home goal | pass by the manual path: landed, disarmed, recharge counting down | pass: bundle served on :5173; card data present |
| 2026-09-27 (re-run) | `76b5d2b` | `a20da68` | `90a4c804` | pass | pass: a plannable goal is refused with "the drone is landed; take off first" | pass: `height_m` 1.2 | pass, qualified: about 60 s of routes. No contact in the hangar, but two contacts in the tunnel beyond the gate, and the drone flew 0.61–3.37 m high | pass from the hangar: MGG plans over the global graph to the pad at take-off height, then the drone lands on the pad; **fail from the tunnel** (MGG) | pass: landed on the pad, recharge counting down | pass |

**Registration.** Capabilities `battery, camera, estop, explore, flight, map,
navigate, plan_objective, project_pixel, reset`. The flight telemetry was
`landed`, battery 100 %, `needed_home_s` 122, `takeoff_ready` true and
`takeoff_reason` null.

**Navigate while landed.** A goal 2 m ahead in the odometry frame was planned,
and the adapter refused it with "the drone is landed; take off first". The
refusal applies only once MGG has planned a path: goals MGG cannot link from
the pad failed first with MGG's own reason ("goal cannot be linked to the
global graph").

**Take-off.** The `flight_command` `takeoff` went through the GUI socket. The
drone climbed from z 0.12 to 1.32 m in about 8 s, including the 2 s hold.
`takeoff_reason` then read "already flying".

**Explore.** `start_explore` started exploration. EXPLORE ran for 55 s:
- EGO received 30 goals;
- `planning/fsm_state` showed EXEC_TRAJ, GEN_NEW_TRAJ, REPLAN_TRAJ,
  WAIT_TARGET and EMERGENCY_STOP ("Suddenly discovered obstacles" once);
- `setpoint_source` alternated `ego` for each route and `adapter` between
  routes;
- `nav_status` cycled between active and succeeded, and the exploration status
  between exploring and waiting.

Two problems:
- **Collision.** A critical `collision` alert was raised about 3 s into the
  first route. That route's first EGO goal was at world y ≈ −4.8, about 0.7 m
  from the hangar wall. The alert stays set until touchdown, and even after
  it (see "What failed").
- **Height.** The height above the take-off ground went down to 0.4 m. That is
  below the height band's 0.8 m, over ground the band clamp had not observed.

**Return Home.** `return_home` put the drone in `returning`. MGG then refused
every attempt: "objective RETURN_HOME refused … goal 0.95, −0.03, 0.06 … goal
cannot be linked to the global graph". The home goal is the pad at ground
height, which the drone's aerial graph cannot link. After the bounded retries
the drone hovered in `return_failed`. The home-route probe fails the same way,
so `needed_home_s` falls back to the straight line.

**Landing at the pad.** Done by hand:
1. `stop_all` put the drone back to `flying`. The HTTP
   `/api/robot/robot_0/stop` sends `cancel_goal` and a zero drive, which leave
   a returning drone returning.
2. A navigate goal at (0, 0, 1.3) in the odometry frame brought the drone
   0.37 m from the pad.
3. The `flight_command` `land` took `landing` → `landed` in about 7 s, and the
   drone disarmed (`/robot_0/flight/armed` false).

After that, `recharge_remaining_s` counted down from 299.4 s,
`takeoff_reason` read "recharging (N s left)", and the `recharging` alert was
raised.

**UI (Task 21).** The UI on :5173 served the bundle, which contains the drone
card's strings and fields: "Take off", "Land", "Move up/down", `flight_command`,
`takeoff_ready`, `takeoff_reason`, `recharge_remaining_s`, `needed_home_s` and
`auto_relaunch`. `/api/fleet` through the UI's proxy carried the whole flight
block, including `takeoff_ready` and `takeoff_reason`. The card was not
inspected visually.

**What failed** (fixes to come):
1. **Return Home cannot plan for a drone.** The home goal is the pad at ground
   height (z 0.06), which the aerial graph cannot link. It should sit at the
   take-off height above the pad, and the landing then follows.
2. **A collision while exploring near the hangar wall**, with exploration
   flying as low as 0.4 m. Not investigated in this run; no ground-truth
   clearance was recorded.
3. **The `collision` alert is never cleared**, not even at touchdown.
4. **The HTTP stop does not end a drone's return**; only the `stop` command
   (Stop All) does.

### Re-run after fix round 3

Fixes `3330f6a`, `5c5ea08`, `85d8cbb`, `3408a6c` and `76b5d2b` (Task 15 fix
round 3), on the same setup. The stack was rebuilt, with its heavy layers
cached, and was up for about 11 minutes. A clearance monitor ran in the `drone`
container. For each lidar scan it recorded the drone's odometry and
ground-truth pose, the contact flag (`/robot_0/flight/collision`), and the
smallest horizontal distance from the drone to a lidar hit within ±0.3 m of its
height (`min_slab_m`). 4,652 airborne scans were recorded over 465 s.

- **Home goal.** The home goal is now the pad at take-off height:
  `goal … 1.27`, and later `(1.14, -0.08, 1.27)` once the authority's home had
  moved. From the hangar, MGG planned it over the global graph: routes of 12,
  18, 15 and 6 poses. So the home-route probe feeds the time-needed estimate
  with the real route.
  - Return Home from the hangar flew the route and then landed on the pad at
    world (-14.5, 0.0). The recharge countdown started at 299 s, and
    touchdown cleared the stale `return_retry` and `return_failed` alerts.
  - **From inside the tunnel beyond the gate, MGG refused every RETURN_HOME
    and navigate goal back into the hangar:** "the goal's roadmap link is not
    reachable … none onto the robot's roadmap". The aerial global graph does
    not connect the tunnel to the hangar. This is on the MGG side (MGG drone
    hooks, Tasks 16–18).
- **Stop.** `POST /api/robot/robot_0/stop` ended the failed return: the drone
  went from `returning` to `flying`, with mode `estop`.
- **Scouting goals.** Every EGO goal was in the band: z 0.97–2.67 over the
  z 0 floor, which is 0.85–2.55 m for the drone's underside.
  - The first goal of the flight moved away from the hangar wall, from world
    y ≈ −4.8 to −4.3.
  - No contact in the hangar. There, the smallest `min_slab_m` was 0.705 m, and
    ground truth came no closer than 0.9 m centre-to-wall to the long walls
    (world |y| ≤ 4.6 against the wall at 5.5).
- **Remaining, EGO's trajectories.**
  - **Height.** Between goals that were inside the band, the drone flew 0.61
    to 3.37 m high.
  - **Contacts in the tunnel.** In the tunnel beyond the gate the drone
    touched geometry twice: 0.7 s at world z 3.48 (a ceiling), and 20.5 s held
    against geometry at (2.33, 1.95, 2.54). The smallest `min_slab_m` there
    was 0.195 m.
  - **After the contacts.** EGO then reported "the drone is in obstacle" and
    could not plan out. Move down (1 m), then backing 1 m away with teleop,
    freed it.
  - **Likely cause** (not verified): EGO's rolling map counts unknown cells
    as free, and the ±45° lidar leaves a blind cone straight above and below
    the drone, so a climb can reach a ceiling it has not seen.
  - The goal clamp and the wall clearance hold EGO's goals, not its
    trajectory. Candidates: EGO's `grid_map` virtual ceiling and ground
    parameters, or unknown-as-occupied inside the rolling window.
- **Collision alert.** It no longer outlives the flight. The re-run's last
  checks show no `collision` alert. It clears 10 s after the last contact, and
  at touchdown.

## Failed scouting endpoints and selection feedback

The adapter still tries to pull a route's last goal, where the drone dwells,
back to 1 m wall clearance (`DWELL_CLEARANCE_M`). If the final scouting
endpoint remains inside the drone's footprint budget (0.354 m, lane
drone-door; it was `AERIAL_PEER_MARGIN_M`, EGO's former 0.25 m inflation plus
its 0.1 m executing tolerance), it refuses the route **before flight**, using D5's
unflown-refusal budget, not a movement attempt. Operator goals and RETURN_HOME
retain their endpoints and warn instead. D2's ordered-scouting settled arrival
stays at 1 m; D4's certified corridor stays at 0.06 m.

Failed sites are published only to the drone's own
`/<drone>/mgg/scouting_exclusions` (PoseArray, planning frame). Each position's
x/y is the centre and z is the centre-line reach, **not altitude**; orientation
is unused. Messages replace the full set (empty clears), on changes and at least
once per second (0.8 s refresh threshold on a 0.2 s timer). The producer
keeps at most 16 discs, oldest evicted first:
occupied start uses 1.5 m reach; clearance refusal or scouting planning-timeout/
no-progress uses 0.75 m around the actual failed EGO target. They expire after
60 s or a scouting success. Adapter restart publishes an empty set.

**MGG integration requirement:** apply this topic only to exploration target/
tour selection and path admission, never NAVIGATE or RETURN_HOME, and count
its target/path rejections. A path starting inside a disc may leave with
nondecreasing horizontal distance to its centre, but may not re-enter; its
target must lie outside every disc. These are soft scouting preferences;
static geometry, D4/D5 and EGO still enforce physical safety.
These cannot use `no_go_discs`: that generic topic also blocks home routes. Pad discs remain on that topic, unchanged. XY-only
scouting discs conservatively exclude other levels and overflight for their TTL;
none are shared with ground robots. Existing retry/return budgets are unchanged.

Every EGO send logs the actual target, distance, final/intermediate status and
seen-wall clearance, including the nearest slab cell's XY distance and signed
height difference (cell z minus goal z). Refusals include this evidence too;
it distinguishes low-ceiling returns from wall hugging without changing the
slab or admission rule. Flight telemetry records `ego_endpoint`,
`last_ego_event` (including objective) and cumulative `arrival_d2`,
`arrival_0_5m`, `intermediate`, `ego_resends`, `ego_handshake_resends`,
`ego_session_resends`, `clearance_refusals`, `failed_sites`,
`scouting_exclusion_publications`. `ego_resends` counts only the real 1-of-3
retry budget; startup handshake and EGO session-reset sends are counted
separately. Older adapters without the new counters report null in the judge.
The judge reports counter gains (including restarts). `short_of_goal_s` now
counts only stationary, current/taken WAIT_TARGET intervals short of arrival,
with fresh speed at both ends. `settling_s` reports moving WAIT_TARGET intervals
separately and does not raise a waste flag. Unknown speed and transition
intervals are conservatively uncharged. Historical runs' old short-of-goal
counter included settling and is not directly comparable.

## Continuous scouting: the next route before the drone brakes

Lane drone-smooth (the SubT session of 2026-10-02: a median 1.28 s of zero
commanded speed per transition between scouting routes, 202 s over 156
transitions). A drone exploring with ordered EGO commands now:

- **Asks MGG for its next route while it flies the current one.** On the
  route's final goal, EGO executing it and the drone moving at v ≥ 0.2 m/s,
  once it is within `lookahead_distance_m(v)` = v²/(2·3 m/s²) + 0.8 s·v +
  0.5 m of the goal (`adapters/ego_route.py`), exploration sends one extra
  `pci_replan` per route (`DroneBridge.lookahead_route`,
  `MggExploration._lookahead_tick`). Both the successful service reply and
  its path must arrive before handover, in either order. Retired requests
  retain their identity until both deliveries are consumed.
- **Hands the answer to EGO without a stop**, only while that route is still
  flown: validated as any route (`follow_path(continues=)`: the wall cut and
  departure rule, the band, the dwell metre, the clearance budget, the
  occupied-start ban, EGO's health and generation) and with its peer
  reservation granted, it replaces the route under the goal lock with no
  hold and no cancel; EGO, executing, replans from its current trajectory.
  Proposing its reservation gives up the current route's (one claim at a
  time); a rejected one leaves the current route to finish unreserved.
  The live connection from the drone to the adjusted EGO waypoints is also
  checked against the departure/clearance budget and occupied-start ban.
  A current-goal OCCUPIED_START is processed before handover, with a final
  check under the same fence as ordered publication.
- **Anything else ends the current route normally**: a refused or invalid
  route, one ending within 1 m of the current end (MGG picked the same
  viewpoint), a reservation refused, an answer after the route ended (stale,
  never flown). MGG's empty path or terminal status answering a lookahead
  ends the session after the route, as MGG said.
- **Timeouts and refused replies fence uncertain deliveries.** The adapter
  calls `/<robot>/mgg/cancel_exploration_planning` (Trigger), waits for its
  acknowledgement, then drops incoming paths until a quiet drain window
  expires. `exploration.lookahead_drain_s` defaults to 1.0 s (minimum 1.0 s);
  each new path restarts it. Ordinary at-arrival replanning then resumes.
  This requires the mgg-mapvalid cancellation/publication fence. If cancel
  is unavailable, refused or unanswered for 10 s, the current route finishes
  normally, exploration ends blocked, and `planning_cancel_failed` alerts
  the operator. Restart exploration after planner recovery. The drain
  window must cover DDS delivery latency; it is not a wire request ID.
- **Arrives without the adapter's brake.** A scouting route arrives within
  0.5 m on EGO's own completion (WAIT_TARGET), not by holding the drone
  mid-trajectory, and with no hold or cancel after it; EGO done within
  2.0 m (0.5 + 1.5 m), the drone settled with no progress for 0.5 s,
  arrives too (`arrival_stopped_short`) instead of waiting 3 s for a
  re-send. Operator goals and the way home keep the 0.5 m arrival and the
  re-sends.

**Teleop without oscillation** (`adapters/drone_teleop.py`). The simulated
drone's controller (ARGoS Jolt drone) flies a velocity of 1/s times its
position error through a 3/s velocity loop. The old teleop setpoint jumped
to full speed, ran a fixed 1 m leash ahead and snapped back to the drone on
release: at 1 m/s the drone overshot the release point by 0.28 m and flew
0.29 m back. Now a reference moves at a velocity ramped at 1.5 m/s²
(starting from the drone's own velocity, so a drive resumed after a zero
packet carries on), and the setpoint leads it by that velocity times 1 s.
A release holds the stop point 0.7 s of the drone's velocity ahead (the
deadman and a lost link 0.5 s), which it reaches with no reversal at about
1.0-1.4 m/s²; a drone that does not move (held by a wall) holds where it
is, as before. The 1 m leash, the ground clearance, the 0.45 s deadman and
the link watchdog are unchanged; packet gaps under the deadman never acted.
A soft-release target retains teleop ownership: Cancel or Stop replaces it
with a hold at the drone's current position, including just after deadman.
`adapters/test/test_drone_teleop_smoothness.py` flies the real bridge against
the ARGoS controller's dynamics.

Flight telemetry adds `lookahead_requests`, `continuations`,
`continuations_refused`, `continuations_same_target` and
`arrival_stopped_short`; the judge reports their gains and
`exploring_stops`: the time the drone, flying and exploring, moved slower
than 0.2 m/s (`below_0_2_mps_s`), how many such stops, their median and the
longest, from the recorded poses.

## Scouting routes through a seen wall

The wall clearance keeps EGO goals a metre from the walls the drone has
seen; it cannot tell a goal behind a wall. In run drone-3mps (diag-drone3
§1.1) MGG ended a scouting route 1.5 m beyond the hangar's side wall,
planned through a wall its early map lacked; EGO ground on it and the route
failed. The adapter now follows MGG's planned path (not the chords between
EGO goals, which cut corners EGO plans around) and finds where it first
meets a seen wall: seen cells within 0.2 m of it both at its height
(±0.15 m) and above it (to +0.5 m), so a ledge flown over or a
ceiling flown under is no wall (`drone_clearance.first_wall_crossing`).

- The route is ended 1 m (`WALL_CLEARANCE_M`) before that point, goals
  beyond it dropped; the adapter logs "its planned path runs into a seen
  wall".
- If that leaves less than 1 m (`MIN_CUT_ROUTE_M`) to fly, the route is
  refused unflown: "route refused before flight: …; replanning". Exploration
  asks MGG for another route without counting a movement attempt; more
  than 3 such refusals (`unflown_refusal_max`) since the last success block
  it.
- Operator goals and the way home are never cut.
- A route starting within 0.2 m of a seen wall (the drone already there) is
  refused only if it does not leave: see the departure rule below.

## Early handover from the viewpoint selector (exploration v2)

With `exploration_architecture: v2` an aerial robot also subscribes to
`/<robot>/mgg/viewpoint_selector/status` (`mgg_msgs/LocalPlannerStatus`,
C2a; `MggExploration.on_selector_status`). When the selector drops the goal
the drone is flying to (a live scouting or no-go exclusion, its cluster
gone), it reports reason `commitment_invalidated`, stamped when it happened,
and repeats that stamp in its 1 Hz heartbeat until a plan request answers
it. The adapter then:

- **Asks for the next route at once**, not at the lookahead distance:
  `DroneBridge.lookahead_route(early=True)` skips only the final-goal,
  minimum-speed and distance triggers. Everything else still applies: a
  scouting route, once per route, EGO executing its current goal and up
  under the route's generation, no retreat, fresh odometry. The answer is
  handed over as any lookahead: `follow_path(continues=)`, no hold, no
  cancel, with all its checks.
- **Keeps the invalidation until it is asked for.** It is keyed
  `(session_id, stamp)`: another session's status is ignored, and a
  heartbeat or an older stamp asks nothing more. Stale odometry, EGO not
  executing or `pci_replan_identified` unavailable leave it pending and the
  route's one lookahead unspent (the service is checked before the route is
  claimed); each tick tries again. It is cleared only once a plan request is
  actually sent (`call_async` returned), or when a later status of the
  session is no longer invalidated (a request answered it).
- **Retries a failure safely.** A `call_async` exception restores the
  route's eligibility. A failed reply first fences its deliveries
  (`cancel_exploration_planning`, then the drain window); only then is the
  invalidation pending again and the route, still flown, asks once more.
  If the cancel fence fails, the route ends normally and exploration ends
  blocked, as for any lookahead.

**L corners.** The selector answers a viewpoint as a chord, `[pose,
viewpoint]`, with no path search. Round an L corner that chord runs through
the inner corner's wall. The wall cut above applies to it unchanged, early
handover included: the route ends 1 m (`WALL_CLEARANCE_M`) before the point
where the chord meets the seen wall, or is refused unflown when that leaves
less than 1 m (`MIN_CUT_ROUTE_M`). A refused handover leaves the route under
way to fly on; a refused route is asked for again without spending a
movement attempt. A goal round a corner is never assumed reachable: the
drone flies to the cut point, sees round the corner from there, and the
selector picks again (`test_selector_l_corner`).

## One clearance budget (lane drone-door)

Run drone-r7: beside the hangar gate's pillar every route was refused ("runs
into a wall the drone has seen 0.0 m along it"), EGO reported 891 occupied
starts, and the drone landed with its reserve used. Operator policy since:

- **One budget.** `DroneConfig.footprint_radius_m` (0.354 m, the half-diagonal
  of the 0.5 x 0.5 m spec: a 0.71 m disc round a 35 cm drone) already holds
  the safety margin. No layer adds a margin on top of it for flight that
  passes a wall. `adapters/drone_config.py` derives each layer's value from
  it, rounded down to that layer's grid; `tests/deployment` asserts the
  derivations (`test_the_one_clearance_budget_drives_every_layer`):

  | Layer | Before | Now |
  |---|---|---|
  | MGG aerial sweep | 0.5 x 0.5 box + 0.05 extension, its component-frame AABB (0.715 m at 0.38 rad) | the square circumscribing the rotor circle, side 2r = 0.708 m (lane dronebox; was 0.600001 m, inscribed in it), floored at the 0.8 m run policy, no extension, swept exactly on MGG's map grid |
  | EGO `grid_map/obstacles_inflation` | 0.25 (three 0.1 m cells) | floor(r / 0.1) x 0.1 = 0.3 (three cells) |
  | Adapter wall touch (`WALL_TOUCH_M`), goals passed | 0.2 m; goals passed dropped under 1 m | floor(r / 0.2) x 0.2 = 0.2 m to cell centres, for both |
  | Adapter final-goal floor | 0.35 m (`AERIAL_PEER_MARGIN_M`) | r (0.354 m) |
  | Landing approach sweep | r + 0.2 m | r (vertical margins kept) |
  | MGG peer/no-go disc sweep radius | 0.275 m (half effective width) | half the aerial sweep (0.354 m; 0.3000005 m before lane dronebox); explicit peer margin stays 0.35 m |

  Scouting dwell goals prefer 1 m, as does the cut point before a wall.
  Landing/take-off site qualification is unchanged: take-off's grounded-lidar
  visibility radius is takeoff_height + 0.5 - lidar_height + 0.1, not a second
  body margin. `AERIAL_PEER_MARGIN_M`
  (MGG's margin over ground peers) stays 0.35 m, explicit: peer bodies are
  not part of this budget. The MGG grid-aligned box (lane dronebox,
  2026-11-20) is the square circumscribing the rotor circle: a certified
  centre keeps every occupied voxel at least r = 0.354 m away, and the
  near-rotationally-symmetric physical body fits at any yaw (the earlier
  0.6 m box left a voxel face 0.30 m off; ground truth 0.26 m in
  fleet6-integ6-r1). Occupied 0.2 m
  voxel cubes can still close an oblique 0.9 m door: no arbitrary-angle
  pass-through guarantee is claimed. The 1.2 m/30-degree fixture passes.
  The physical square alone fits an exactly aligned 0.6 m run, but EGO's
  three-cell inflation closes it. The shared system policy therefore requires
  **four free 0.2 m voxels (0.8 m)**: `MIN_AERIAL_FREE_RUN_M` in drone_config,
  checked against `2 * EGO inflation + 2 * EGO cells`. Configurations below
  that capability are rejected. MGG's sweep width (0.708 m) still passes a
  four-voxel run, with 0.09 m to spare, and the adapter checks
  opposing wall faces as a backstop for exploration, navigation and return.
  The width derivation takes its voxel size from the fleet launch's
  `MOLA_MAP_RESOLUTION_M`, not the adapter grid. The backstop exempts an
  initial narrow prefix only if horizontal clearance to **cell cubes** does
  not shrink at its 0.1 m samples and the route leaves that prefix; any later
  narrow entry is refused. Cube distance is `norm(max(abs(delta_xy) - cell/2, 0))`,
  constant along contiguous faces (centre distances oscillate across rows).
  This relative comparison has no absolute clearance threshold. Row indexing
  bounds the cost on long return routes. Single-wall departure, goal clearance
  and run-report distances remain **centre-based**, with the unchanged 0.2 m
  pass threshold; the cube metric is never compared with that threshold. Approximately half of grid-aligned
  0.9 m door placements leave four free voxels and pass; the others leave
  three and are refused. A future 0.1 m aerial grid could improve this, at
  approximately 8x voxel storage for the same 3D extent; it is not implemented.
- **Departure rule.** A drone inside the budget may leave it. A route that
  starts within the wall touch of seen cells is accepted only if it moves
  strictly away from every cell within it from the outset (a point's distance
  is convex along a line, so it then grows throughout) and its wall
  clearance strictly increases until it is out; from there the ordinary
  crossing rule applies. Along or into the wall it is refused unflown:
  "route refused before flight: it starts 0.15 m from a wall the drone has
  seen (inside its 0.20 m budget) and does not move away from it". The
  landing approach's sweep lets points within its radius be left the same
  way (`drone_clearance.level_approach_clear`).
- **No traversed-space carve.** The alleged r7 phantom cage was an offline
  SDRGB1 decoding error (interleaved records instead of header, XYZ, RGBA).
  Correct returns show only the north pillar. Real hits are never erased
  merely because the drone flew nearby. Clearing rays use capture-stamped
  `origin_odom`, paired by exact frame and stamp. Each scan is fused once:
  the bounded eight-entry/0.2 s reorder window waits for its origin; expiry
  keeps obstacle hits without clearing or guessed-height ground fusion
  (`scan_clearing_skipped`). Stale capture poses (>0.1 s) suppress only drone
  odom-cloud publication (`odom_cloud_skipped` in throttled logs), not raw
  sensor-frame hits or ground navigation/proximity scans.
- **Run report.** `min_wall_clearance_m` (a flight counter: the nearest the
  drone came, airborne, to the centres of seen wall cells) is reported and
  flagged below the matching **0.2 m centre-distance threshold**, not the
  0.354 m physical footprint radius. It is the believed pose to remembered
  cell centres and reads low (fleet6-integ6-r1: 0.11 m, truth 0.26 m): a
  SubT trial (`tools/sim_trial.py`) reports the ground truth instead, the
  body centre to the collision mesh exploring and in Home, with the seconds
  within the rotor circle (`tools/drone_clearance.py`).
- **Refusal evidence.** Sparse archived r7 keyframes have minimum clearance
  0.259 m at sim 80.4; they do not reproduce the historical live 0.0 m
  refusal. The regression's two-height noise column is explicitly synthetic.
  Each wall refusal now logs offending cell centres, distances, hit-bearing
  scan counts, consecutive misses, age since last fused hit and scan identity.
  The live flight poll holds four summaries, never cell arrays. Full evidence
  (up to 48 cells plus four offenders within 2 m, centres rounded to four
  decimal places) uses single-line INFO events with prefix
  `SWARMDECK_WALL_REFUSAL `: **15 KiB minus one byte** per event including
  prefix/newline, below Docker's 16 KiB log chunks; 4 MiB per adapter lifetime,
  with `wall_evidence_dropped` in flight counters. Repeated reason/location
  pairs are deduplicated for 5 s; warnings are globally throttled to 5 s.
  Routes merely cut before a wall do not produce refusal evidence or warnings.
  At log collection, sim_trial extracts these events into a deduplicated,
  4 MiB `obstacle_cells.jsonl` and writes dropped/duplicate/malformed counts
  to `obstacle_cells_stats.json`. The run report reads the optional archive
  and includes both `archive_dropped` and `malformed` counts.
  Byte caps or missing container logs can lose evidence.

## Ray clearing in the drone's own maps

The adapter remembers the drone's lidar hits twice: as 0.2 m obstacle cells
(`drone_clearance.ObstacleCells`, for the wall clearance, the wall-crossing
check and the home site's take-off clearance) and as the highest return per
0.2 m ground column (`landing_ground.GroundPatchMap`, for landing sites).
Both used to keep a hit for as long as it was remembered: in run drone-3mps
the Spot that parked 0.6 m from the pad left it unsafe for the rest of the
flight (diag-drone3 §2.2). Both are now cleared by rays, as EGO's and
MGG's maps are (`adapters/ray_clearing.py`):

- A ray runs from the sensor to its hit and counts only up to 0.3 m before
  it (the hit's cell and one more) and within 6 m of the sensor, where the
  drone's 17-ring ±45° lidar puts its rings at most 0.59 m apart on a wall.
- Each obstacle cell keeps its latest hit, and each ground column the
  return that set its top. A ray counts as a miss only where it passes
  within 0.07 m (`MISS_WIDTH_M`) of that hit, before its own: where it
  would have hit the surface. That is 2.3 times the simulated lidar's range
  noise (0.03 m). Passing through a cell's 0.2 m voxel is not enough: a ring
  0.185 m under an unchanged overhang, through its voxel, used to erase it
  (review r0, I1).
- A cell or column the scan hit, or whose neighbour it hit, takes no miss:
  for cells, the 8 neighbours in its row and the 9 in the row above it (a
  hit protects its row and the one below, never the one above, so a floor
  hit does not keep a robot's lowest hits in the take-off band); for
  columns, the 8 around it at its top's height.
  Three scans with a miss and no hit clear a cell (`RAY_MISSES_TO_CLEAR`);
  a hit resets the count. A column's top then takes the fresh return
  there, or none: unobserved, never assumed.
- Since a ray must pass near a remembered hit, clearing a whole robot needs
  scans through different rays. A hovering drone provides them: in the
  tests, a Spot-sized robot that left the pad was gone from both maps within
  12 jittered scans, about a second at 10 Hz.
- Nothing is ever cleared by the absence of returns: a hit no ray passes
  is kept.
- Rays are subsampled to 2,048 per scan and cast once for both maps. On a
  simulated drone_45 scan (17 x 1,024, the bridge's `points[::4]`: 4,352
  points) along an 11 m wide, 3.5 m tall tunnel: 3.3 ms for the rays,
  about 12 ms for the cells and 9 ms for the ground, about 25 ms per
  scan in all. After 40 scans every cell was kept, walls, floor and
  ceiling alike.

**Another robot's body is in neither memory.** The returns within 1 m of
where a robot last reported itself (peer coordination's positions, fresh
for 3 s), up to 1 m above the lowest return there, are dropped before they
are stored (`drone_clearance.without_peer_bodies`, in
`DroneBridge._remembered`). Rays do not reach every hit: in
`fleet6-integ1-r1` (2026-11-14) a Scout Mini stood on the drone's pad
while the drone hovered 5.4 m away, and 18 minutes later the drone reached
its pad and held over it to the end of the run ("obstacles seen within
1.76 m of the take-off") with no robot within 60 m and no wall within
1.97 m; replaying the run's ground truth through `ObstacleCells` leaves 21
cells of the Scout Mini, 20 of them beyond the 6 m the rays clear. The
radius is smaller than the 1.35 m a landing site keeps from a reported
robot, so no site is chosen where returns are being dropped. A robot with
no fresh report is remembered like any other obstacle.

The live scan is unmasked and uncleared: the level approach to a landing
site and the actual take-off check read it
(`landing_ground.space_above_clear`).

## Tunnel ceiling protection

EGO's opt-in `grid_map/flight_band_enabled` applies the configured underside
height band (default 0.8–2.5 m, plus the platform's base height) to planning
occupancy, not just goals. For each queried column it uses the nearest observed
occupied cell below the drone's current underside, no deeper than band_max +
0.5 m. Missing columns fall back to ground under the drone, then the last known
ground. The initial reference assumes the first odometry is on the ground.
Rolling-column caches are invalidated on map/odometry updates. Defaults in the
fork and the isolated DDS probe remain unchanged; the drone deployment opts in.

This is a conservative flight band, not semantic terrain reconstruction:
walls, stacked floors, narrow decks and unobserved shafts remain ambiguous.
An airborne planner restart cannot infer its original ground. Goals outside
the band are not silently changed by EGO; they may be refused. A deliberate
shaft traversal needs a separately validated flight policy, not a fixed
world-height ceiling or permission to fly through unknown space.

The simulation relay samples the matching EGO B-spline at command time + lead,
clamped to its endpoint, rather than extrapolating the instantaneous velocity
through a ceiling or around a corner. Without a matching spline, vertical
linear lead is limited to 0.3 m and clamped to the current ground-relative band
when fresh. EGO publishes that pair of base-link z limits in
`ego/grid_map/flight_band` (`std_msgs/Float64MultiArray`, [min, max]).

With `fsm/report_occupied_start`, EGO first permits a stationary start
(<0.1 m/s) that is inflated but not raw-occupied to escape on a straight,
strictly outward trajectory bounded to inflation plus two cells (0.5 m).
It stays inside the flight band, never intersects raw voxels, and retains
peer collision checks. No map cells are erased. Its 3-second spline starts
at actual odometry with zero velocity/acceleration, reports `EXEC_TRAJ`,
and is rechecked by safety. Its endpoint is at least one full cell from
all inflated voxel cubes, measured normal to the boundary (not along an
oblique escape ray), within the 0.5 m total bound. There is at most
one escape per accepted target, including after normal planning resumes;
drifting back inside inflation yields rather than escaping again. Console
logs say `INFLATED_ESCAPE`; only the external compatibility status remains
`EXEC_TRAJ`. Untracked/blocked escapes also yield after one attempt.
Otherwise an occupied actual odometry start publishes one hover and the
latched FSM status `OCCUPIED_START`; no optimizer retries or nearest-free-cell
teleportation follow. The adapter counts `occupied_starts`, cancels EGO and holds
where the occupied start was reported until the drone has stopped (slower
than 0.2 m/s, or 2 s at most), recording the odometry it flies meanwhile: at
1.2-2.4 m/s it overshoots by 0.3-0.5 m (diag-drone4 §2), and that overshoot
is part of the corridor back. It then retraces at most 1 m of recent
collision-free odometry from where it stopped, with a setpoint up to 0.5 m
ahead along the recorded corridor: about 3 s for 1 m, where a 0.2 m carrot
crawled at 0.1 m/s. One fixed tolerance, `RETREAT_CORRIDOR_M` (0.06 m),
bounds it (review r1 #1): the setpoint is certified, the straight motion
from the drone to it staying within 0.06 m of the corridor, so at a bend it
stops short of the corner rather than cut it through space the drone has
not flown (review r0 #1); and a drone more than 0.06 m from its recorded
path is not retraced at all. Missing/discontinuous history denies retreat.
Stale odometry, a new owner, persistent contact, no progress, leaving the
corridor (more than 0.06 m from it) or the deadline (2 s plus 4 s per metre
of corridor) stops it. A retreat that stops short climbs
0.5 m straight up (`VERTICAL_ESCAPE_M`) when that stays within the height
band and the latest scan shows the space above clear (`space_above_clear`
with `above_z`, the airborne column: every return from the body's top now
to 0.5 m over the body's top after the climb counts, not only those 0.3 m
over the ground as at take-off; review r0 #2); never on stale odometry or
contact, and only on a scan at most 0.5 s old (`SCAN_STALE_S`): fresh
odometry does not make obstacles freshly observed. A climb under way stops
("no fresh scan") when the scans stop (review r0 #3). Whatever the outcome, the
old route fails for a fresh plan ("trajectory failed: occupied start, ...;
replanning"), which exploration counts as a movement attempt; a stopped
retreat raises `retreat_stopped`, "recovering automatically". Only repeats
exhaust exploration's budget and reach the blocked-exploration hold.
Historical passage is not a guarantee against newly moved obstacles.

After an occupied start at P (diag-drone4 §5 D5: in run drone-r2 the retry
flew back over the same parked Spot 1.4 s after restarting, its straight
leg 0.16 m from it), a scouting route is refused before flight when it ends
within 1.5 m of P, or when its planned path enters the cylinder 0.5 m
around P horizontally and vertically (EGO's inflation plus the drone's
radius). Passing more than 0.5 m over P is allowed, and so is leaving the
cylinder from within it (after a climb). The ban lasts until a scouting
route succeeds, or 60 s. A refusal costs no movement attempt; exploration's
bound on refusals (`unflown_refusal_max`) still applies, as do the battery
verdict and the operator epoch. Operator goals and the way home are never
refused.

### Ceiling investigation and re-flight (2026-09-27, tuf)

Baseline EGO `a20da68`, scripted Step-9 goal sequence: four goals reached,
then a ceiling contact on the fifth at truth (2.54, 0.43, 3.49). Recorded
B-spline 12 rose to odom z 4.117: a receipt-ordered replay through the fork's
GridMap found 31/51 samples unknown, none inflated-occupied. Its high point
was about 55° above the drone's lidar origin, outside the ±45° scan. The
relay's tangent lead requested z 5.39. This confirms an unseen-space planning
failure, compounded by unchecked lead, rather than only unsafe goal placement.

Final EGO `d70d559` (including a full-spline band check after optimization),
ARGoS `90a4c804`, default 3 m/s, lead 1 s, GPU/drifting odometry:

| Flight | Reached | Airborne contacts | Minimum mesh clearance above / below / sides (m) |
|---|---:|---:|---|
| Baseline, Step-9 goals into the first tunnel | 4/5 | ceiling contact | approximately 0 / 1.484 / −0.044 |
| Final, odom (26,0,1.3) → (2,0,1.3) → (26,0,1.3) | **3/3** | **0** | **1.719 / 1.176 / 1.484** |

The final flight traversed about 74 m in 39.9 s: command rate 100 Hz, p99 gap
10.8 ms, p99 age 1.05 ms; replanning 0.93 Hz. Take-off, hover, landing and
sensor-rate gates passed. Each stack was brought down; no pruning.

Clearances are computed from ground-truth poses and the actual Jolt collision
mesh, not lidar: up/down centre rays minus 0.125 m, and 72 horizontal rays
minus the conservative 0.354 m radius. They are directional sampled-envelope
estimates, not exact oriented body-to-mesh separation. The baseline side
estimate is negative near the curved ceiling; the actual contact is confirmed
by ARGoS. **The routes/heights differ**, so this is not a controlled numerical
clearance comparison on the same trajectory.

An intermediate run with the exact old goal list reached only 2/5, without
an airborne contact: EGO's optimized endpoint stopped 0.94 m short of the
third goal and went to WAIT_TARGET. The old tangent lead had overshot that
endpoint. This upstream endpoint/progress defect is not repaired here. Old
goals outside the enforced band must be replanned, not forced through it.
One other run was invalidated when a concurrent ground lane replaced the
compose stack; it is excluded. Subsequent flights held the shared tuf stack
lock. Occupied-start recovery has real-planner FSM and adapter/helper tests;
it was **not** exercised against a live physical contact in the final flight.

Evidence and complete commit/test accounting:
`.superpowers/sdd/2026-09-25-drone-scout/ego-ceiling-report.md` in the controller
checkout, with `ego-ceiling-evidence/` (bags, extraction/replay tools, mesh
clearance calculations, logs). Final checks: 28 EGO gtests, 15 FSM scenarios,
1916 SwarmDeck tests (7 skipped), and 468 deployment/autonomy tests.

## MGG hook-up

The drone adapter (`adapters/adapter_sim/drone_bridge.py`) and the MGG launch
(`deploy/mgg/fleet.launch.py`) connect the drone to MGG (design §3.5, §4.3,
§4.4).

**Launch (the drone's planner):**
- `PlanningParams.nearest_range_z` 100: bistro.yaml's 0.15 m vertical link
  window, a ground robot's "other floor" rule, refused every climb of the
  drone beyond 1 m of home (Task 17 C). Collision checks still guard every
  edge.
- `aerial_home_height_m` = the session's take-off height (`DroneConfig`, the
  adapter's own; `adapters/drone_config.py` is in the MGG image for this).
- `aerial_peer_margin_m` stays EGO's former inflation (0.25 m) plus its occupied-start
  tolerance while executing (0.1 m): `AERIAL_PEER_MARGIN_M`, 0.35 m, in
  `adapters/drone_config.py`. MGG keeps it around and over the ground peers
  that the drone's adapter publishes on `/<drone>/mgg/aerial_peer_bodies`
  (diag-drone4 §5 D3; see "Aerial peer bodies" below).
- `PlanningParams.v_max` = cruise (3 m/s). Each simulated ground robot bids
  at its controller's top speed, the sim Nav2 DWB's `max_vel_x` 0.6 m/s
  (`GROUND_CRUISE_MPS`). MGG reads `v_max` for bids only: they are costed in
  time, so the 0.2 m/s default made a ground robot about 15 times costlier
  than the drone.
- Shared with every planner (`deploy/mgg/robot.launch.py`): the keyframe
  source (`roadmap_rebuild.graph_solution` and `roadmap_rebuild.robot_id`,
  the drone's own), `PlanningParams.no_go_radius_m`, the peer clearance
  (`peer_body_radius_m` and `RobotParams.size_extension`, which
  `fleet.launch.py` sets from `spawn_fleet.MGG_PEER_*`; a drone's extension
  is 0, its box being its footprint budget: MGG's peer bodies are unbounded-height discs in
  the aerial planner too, and the drone's adapter hands its planner the
  peers' positions as a ground robot's does), the fleet auction's shared
  topics (`tour_bid_out`/`tour_bid_in` on `/mgg/tour_bids`,
  `tour_award_out`/`tour_award_in` on `/mgg/tour_awards`, as roadmaps share
  `/mgg/graphs`; MGG creates them only with the auction on), and MGG's frontier tour
  (on) and fleet auction (off) from `SWARMDECK_MGG_TOUR` and
  `SWARMDECK_MGG_FLEET`. With the auction off (the default), the bids above
  are unused and MGG reports `fleet_enabled` false (no fleet coordinator),
  so leaving the fleet counts as held (see "No fleet" below); `SWARMDECK_MGG_FLEET=1` turns the
  auction on for the whole fleet.
- None of the ground robots' terrain and gain parameters (step height,
  footprint tilt and cell rise, the lidar's `mount_height`): the aerial
  overrides leave these ground-only checks out
  (`tests/deployment/test_mgg_launch.py`).

**Aerial peer bodies** (`adapters/peer_coordination.py`, diag-drone4 §5 D3).
MGG's peer discs have no height. It planned the drone 0.0 m over a parked
Spot's top, which EGO inflates by 0.25 m. So a drone's coordinator also
hands its MGG every ground peer as a body with a top, at 2 Hz, on
`/<drone>/mgg/aerial_peer_bodies`. The message is a `geometry_msgs/PoseArray`
in the drone's planning frame:
- `position.x`/`y` is the peer's centre.
- `position.z` is its top: its base_link height plus its platform's
  `body_top_above_base_m` (`spawn_fleet`, the peer mask's `top_height`).
- `orientation.x` is its horizontal radius, the planning half-diagonal
  `mgg_planning_half_diagonal_m`.
- `orientation.y` = `z` = `w` = 0 (not a quaternion).

The peers' positions and frame transforms are those of `peer_bodies`. Each
peer's report on `/swarmdeck/peer_poses` also carries its height, raised by
its start pose's `z`, because the deployment frame has no height. Peers
without a height report, peers without a spec (drones) and stale reports
are left out. `adapter_sim.fleet_aerial_peer_specs` gives each ground
robot's spec to the drone's bridge (`aerial_peer_specs`).

**Failed routes while exploring.** A drone's EGO route fails with
`trajectory failed: ...; replanning` or `no progress along the route`, which
exploration replans as a physical no-progress failure, within the same
bounded budget as a ground robot's (`docs/operations/mgg-exploration.md`);
an occupied start replans the same way, whether its retreat completed,
climbed or stopped short. The ground robots' Nav2
rules do not apply: a drone's routes never reach the simulation bridge's
lost-monitoring latch, none of its reasons is a
controller patience failure, and none mentions tilt (its tilt guard is off),
so it records no terrain trip (`adapters/test/test_drone_bridge.py`). A
retried route is not an end of exploration, so "Explore here" goes on
through it; a failure that stops exploration ends the task without
scouting. The fleet's terrain trips do not reach a drone's planner: its
`no_go_zones` stay empty (`TerrainExclusions.tick`). Where a ground robot
tipped is no obstacle to flying over it, and a zone is a disc of unbounded
height: in `d4-after-r1` (2026-11-15) a Scout Mini's trip 1.4 m from the
drone's viewpoint refused the drone's every route to it ("route refused:
no_go_zone", 241 planning cycles) and the drone stood 120 s.

**Adapter → MGG (`/<robot>/mgg/...`):**

| Name | Type | When |
|---|---|---|
| `flight_state` | `std_msgs/String`, reliable, transient local, depth 1 | first thing when the adapter starts (`landed`), then on every change: `landed`, `taking_off`, `flying`, `returning`, `landing`, `emergency_landing` |
| `flight_reach_m` | `std_msgs/Float64` | while `flying` only: metres it can still fly out and back (time left after landing and the reserve, at cruise, over the route factor), rounded down to 5 m, on change and every 2 s. Otherwise nothing: MGG takes none as unlimited and keeps the last value it had |
| `leave_fleet` | `std_srvs/SetBool` | true at start (on the pad), on a landing, a return and "Explore here"; false after a take-off, when "Explore here" ends in scouting, and when the drone explores again after a stop |
| `set_exploration_region` | `mgg_msgs/PlannerSetExplorationRegion` | "Explore here": the box around the point; cleared when the task ends |
| `set_exploration_target` | `mgg_msgs/PlannerSetExplorationTarget` | "Explore here": the point; cleared with the region. The robot's one target, shared with explore-to-goal (`adapters/exploration_target.py`): the latest feature to set it owns it, and an ending feature clears it only while it still owns it |

**MGG → adapter:** `planner_config_state` (`mgg_msgs/PlannerConfigState`,
reliable, transient local, depth 1): the configuration MGG is using, its
`incarnation` (the planner process's start, wall-clock nanoseconds: a later
planner's is greater), `generation` (+1 per applied change) and
`last_plan_generation` (the `generation` its latest exploration plan was
computed under; published when that changes, without a new generation);
published at startup and after every applied change. The adapter
subscribes to it once per robot (`adapters/planner_config.py`,
`planner_config_for`).

The three settings are reconciled level-triggered against
`planner_config_state` (`adapters/planner_config.py`, `Reconciler`):
- **The published state is the truth.** A setting is confirmed when the
  latest state of the running planner holds the wanted value; a service
  reply is only advisory. Before MGG has published anything nothing is
  confirmed, and nothing is sent.
- **Calls only while the state differs**, one at a time. After the reply, or
  5 s without one, the state gets 1 s to show the change before the next
  call; repeated mismatches back off, doubling from 0.5 s to 8 s, each
  distinct problem logged once. A call that runs late shows in the state and
  is simply corrected, so a call left behind at a timeout does no harm.
- **Restarts.** A greater `incarnation` is a fresh planner at its initial
  configuration (in the fleet, no region, no target); it is brought to the
  wanted values like any mismatch. Nothing else counts as a restart. A
  smaller one is stale (a late message from an earlier planner, seen before
  or not) and is ignored and logged; it never displaces the current one.
  Within an incarnation an older `generation` is ignored. Stamps are not
  compared (a simulation reset restarts the clock with the planner). A
  planner started after its host's wall clock went back keeps its smaller
  incarnation for its whole life: it is ignored, with a log, until SwarmDeck
  or MGG restarts after the clock has caught up (the contract's accepted
  risk).
- **No fleet.** With `fleet_enabled` false, leaving the fleet does not apply
  and counts as held; nothing is sent.

**Threads.** The drone bridge's module docstring (`adapters/adapter_sim/
drone_bridge.py`, "Threads and locks") says which thread changes what: every
"Explore here" transition happens under the bridge's goal lock and reads
exploration's end record and MGG's configuration only as snapshots.

**The home anchor's startup race.** MGG lifts a drone's home to take-off
height only if the latest `flight_state` it holds when its first odometry
arrives is `landed`. The adapter latches `landed` before anything else it
starts, but MGG reads the drone's odometry straight from the simulator, not
through the adapter. If MGG receives odometry before the latched state (the
adapter starts after MGG, or discovery is slow), home is seeded unlifted on
the pad, which is the old behaviour: until the graph is reseeded, Return Home
and a finite reach may find home unreachable. MGG is to close this on its
side (wait for the first `flight_state`, or a bounded time after the first
odometry, before seeding).

**"Explore here".** `explore_region` with the clicked point (converted into
the drone's frame by the objective planner; its x and y must be given and
finite): refused unless the drone is flying (not while it takes off, lands
or returns). The drone leaves the fleet at once; MGG gets the box
(`explore_half_extent_m` 5 horizontally, `explore_below_m` 10 below,
`explore_above_m` 2 above) and the point as its target. The task then
advances only as MGG's published configuration shows it applied:
- **Start.** If MGG already holds this very region (an earlier task's, not
  seen cleared), it is cleared first and then set again, so that the task's
  region comes with a new `generation`: setting an identical region changes
  nothing, and the latest plan made under it would pass for this task's.
  Once `planner_config_state` shows the region and the target, its
  `generation` in that same observation is the task's. Scouting already
  running goes on (MGG plans under the region from that generation);
  otherwise exploration starts, retried (0.5 s doubling to 4 s) while an
  earlier request is unanswered. Not shown within 5 s, or exploration not
  running 5 s after that: the task is refused with an `explore_region`
  alert saying why, and rolled back.
- **No start before the last end is classified.** After MGG's empty path,
  its terminal status is awaited (2 s at most, then dropped) before
  exploration may start again, anywhere: a start would let MGG plan again,
  and the late status pass for the new plan's.
- **Explored.** How exploration ended is read from its record of ends, taken
  whole under exploration's lock, so an end between two flight ticks is not
  missed and never read half-written. An end MGG reports counts only if it
  was published after that exploration started (PCI's status is latched,
  and `last_plan_generation` is the latest answer's, not the reported
  one's); an older one is ignored and exploration starts again.
  `complete` / `locally_exhausted` then counts only if MGG's state shows
  `last_plan_generation` at or past the task's generation, waiting up to
  2 s for that state (it comes on another topic); otherwise it was planned
  under the old bounds: it is ignored and exploration starts again. PCI's
  answer to an earlier stop (`blocked`, reason `stopped`) is ignored the
  same way. When the region is explored, the drone stops exploring and
  hovers, and the region and target are cleared. `resume_scouting` ends the
  task early the same way. Other ends (MGG blocked, an unusable path) end
  the task without scouting.
- **Back to the fleet only when cleared.** The fleet and scouting come back
  only once MGG's state shows the region and target cleared: after an
  explored region or `resume_scouting`, the drone rejoins and scouts; after
  a rollback, it rejoins only if the task took it out of the fleet, and
  scouts only if it scouted before. Not shown within 10 s: the drone holds
  where it is, out of the fleet and not exploring, with an alert.
- **Other ends, at once.** A stop, a landing or a return ends it and clears
  the region without waiting for MGG; a low-battery return says so in its
  alert. An operator command that takes the drone off (a goal, a cancel, a
  drive, Explore off) ends it without scouting; the session retires the
  task and stops exploration in one hold of the goal lock, so no flight tick
  in between can rejoin the fleet. MGG refusing ends it without scouting
  too: the drone hovers out of the fleet until it explores again.

## Live SubT run

Four ground robots and the drone in the SubT Finals world (drone scout design
§1, Task 23): the drone explores ahead of the ground robots and its map merges
with theirs; it returns home and lands automatically with at least the
reserve left, recharges and relaunches; no collisions.

**Scenario.** `configs/5robot_subt_drone.yaml`, alias `subt_drone`
(`scripts/sim-up --scenario subt_drone`; the simulation now takes up to five
peers, `peer0`–`peer4`). The ground fleet stands as in
`4robot_subt_finals.yaml`; the drone (`robot_4`, drift odometry) stands on
its pad behind it at (−18.0, −3.0), facing the gate at (−10.5, 0) (yaw
0.3805 rad, 21.8°). Fleet-wide Explore releases a drone in `flying` immediately,
while the ground fleet keeps its 30 s departure stagger. The pad
keeps the 1.755 m take-off radius clear of the back wall (2.0 m), the side
wall (2.5 m) and every ground robot's body; it faces the gate because,
facing +x, the drone's first scouting plan stopped it by the front wall
beside the gate (diag-drone3 §1.4). `fleet.drone.battery`: `flight_time_s` 900 (1200 by
default), `recharge_s` 300, `auto_relaunch` true, the reserve at its default
120 s. The shorter battery is for the trial's 20 simulated minutes: the
battery drains in wall time while the trial's deadline is simulated time,
and the earlier runs (drone-r3/r4) released the drone about 2 min after
take-off. Immediate airborne release removes that initial hover, not the
battery limits; return timing and whether the 5 min recharge leaves time
for another sortie still depend on its route, reserve and real-time factor.

**Departure eligibility.** At fleet Explore, the server uses the registry's
latest `flight.state` and requires the `flight` capability, an online robot
(any registry message seen less than 4 s ago), and exactly `flying`. This is a
release exemption, not permission to override the flight supervisor's command
guards. `taking_off`, `returning`, `landing`, `emergency_landing`, `landed`,
absent/unknown flight state or an offline robot stays in the departure queue;
a later state change does not reclassify an already queued robot. With more
than one queued robot and positive `clearance_m`, only that queue is ordered
and staggered, using the queued group's mean heading (not the flying drone's
yaw). Zero or one queued robot is sent Explore without staggering. All mixed
release sends run inside a departure task registered before any send can
block, so even a stalled drone link cannot outlive cancellation. Immediate
means the next event-loop turn, with no departure-clearance delay.
Mixed-fleet `start_explore` completion events record `airborne` (the immediate
`flying` group) and `queued` (departure order), alongside
all addressed `robots` and any `undelivered` IDs. Ground-only commands and
events keep their previous behaviour. Stop, Stop All, reset and another
Explore still cancel pending departures; a per-robot Explore is therefore
not a safe way to release the drone during an existing ground stagger.

**Release measurements.** `tools/sim_trial_metrics.py` uses each robot's first
observed MGG plan request as a release-time proxy, not fleet index × 30 s;
this remains valid when the drone starts first (planner latency still applies).
`scripts/drone_run_report.py` judges timestamped state and trajectory samples,
with no inferred stagger schedule. Its standalone recorder starts only the
drone after observing `flying`; do not start it during a fleet departure
sequence, because that per-robot Explore cancels the pending ground releases.
Earlier run evidence below retains the old release timing.

For drone-r5, `tools/sim_trial.py analyze RUN_DIR` also writes
`metrics.json.drone_departure_separation`: minimum horizontal and 3-D
robot-origin distances to each ground robot during the first **60 simulated
seconds after fleet Explore**. The window uses the first recorded fleet
`start_explore` in `commands.jsonl`, converted from wall time with the recorder
clock, not `start.json` (which precedes take-off). Only identical simulation
stamps in world-ground-truth `trajectory.csv` are paired; no stale pose is
carried forward. Per-pair sample counts, first/last offsets and maximum gaps
(including uncovered window edges) expose missing coverage. Missing commands
or paired samples are unknown, not safe. These sampled origin distances are
not swept-body clearances or a collision verdict. Inspect robot geometry,
contact alerts, and the parked-group/gate passage before relying on the new
release order; the drone shares the gate approach with the first ground robot.

**Stack settings.** As the ground runs 13–15: `--odometry drift` (the drone
is drift in any case), `--robot-poses ground_truth`, MGG's tour on and its
fleet auction off (`--mgg-tour 1 --mgg-fleet 0`: the auction stays off until
SwarmDeck stops leasing MGG exploration targets). Inter-robot closures come
from the host's `sessions/simulation-reset/deployment.env`
(`SWARMDECK_INTER_ROBOT_CLOSURES=true` on tuf, as for those runs); without
them the drone's map merges with nobody's. The drone's C-SLAM peer (`peer4`)
needs nothing more: the peer-body mask knows the drone platform
(`autonomy/peer_mask.py`).

**Running it**, on tuf, from the checkout whose stack it launches (the
drone's speed is `SWARMDECK_DRONE_SPEED_MPS`, 3 then 5 m/s):

    cd ~/swarmdeck-ws/drone-scout
    ./scripts/sim-up --down
    SWARMDECK_DRONE_SPEED_MPS=3 python3 tools/sim_trial.py run \
        --scenario subt_drone --render gpu --odometry drift \
        --robot-poses ground_truth --mgg-tour 1 --mgg-fleet 0 --build \
        --label drone-3mps
    python3 scripts/drone_run_report.py judge sessions/sim-trials/drone-3mps \
        --drone robot_4 --ground robot_0 robot_1 robot_2 robot_3

`tools/sim_trial.py` does for the drone what an operator would: once the
fleet is ready it records every robot's `/api/fleet` state once a second
to `robot_states.jsonl` (pose, `live_mapping`, `flight`, `peer_slam`,
`home_pose`), sends the drone's take-off (`flight_command` `takeoff`, to the
robots of the parked fleet state with the `flight` capability, listed as
`drones` in `start.json`) and waits until it reports `flying`, then sends
the fleet-wide Explore. A drone that is not flying 120 s after the take-off
fails the trial with its state and take-off refusal. Whatever ends a trial
early after a take-off was sent (that timeout, an interrupt, an error,
before or after Explore), each launched drone gets the operator's stop
(`POST /api/robot/<id>/stop`), sent before any of the trial's lengthy
cleanup (recorder, publishers, maps, logs). The stop hovers a drone that is
taking off, flying, returning or landing, and never lands it; in every one
of these states and on its pad it cancels the automatic relaunch (see
"Operator stop" below). A stop
the server reports as `undelivered`, or an answer it cannot read, fails the
`stop_drones` phase. The stack is torn down even with `--keep-stack` ("a
launched drone cannot be left unattended", in `down.log` and `outcome.json`'s
`teardown_reason`), a requirement latched as soon as the exceptional cleanup
starts, before either stop is sent, so an interrupt during a stop still
tears it down: the stop may not have arrived, and an emergency landing
carries on regardless. A trial that completes keeps its stack with
`--keep-stack`. If take-off fails before `start.json` is written, the judge
prints a JSON failure `trial did not start`, including the `outcome.json`
error when present, and exits 2 rather than attempting to judge a missing window.
`scripts/drone_run_report.py record` records the same states
from the dashboard socket for a stack brought up by hand, taking the drone
off and starting it exploring itself.

**Operator stop** (`stop`, from Stop All or `POST /api/robot/<id>/stop`;
`FlightSupervisor.stop`): taking off, flying, returning or landing, the
drone hovers where it is and stops exploring; the motors are never cut. In
those states and landed, with `battery.auto_relaunch`, it also cancels the
automatic relaunch, one already due included, until the next operator
take-off: the low-battery return and landing still happen after an airborne
stop, and every recharge then completes with the drone staying landed. The
adapter logs "automatic relaunch cancelled by operator stop" once, at the
stop that cancels it, and `flight.auto_relaunch` reads false. After any
stop the drone never takes off without a new operator command. The next
successful operator take-off (the only command that launches a landed drone;
Explore does not) starts autonomy again, and with it the automatic relaunch
after later recharges. An emergency landing is not interrupted, and a stop
during one cancels nothing.

**Operator Return Home** (`FlightSupervisor.operator_return`) cancels the
automatic relaunch the same way: its landing on the pad is final, and the
drone takes off again only on a new operator take-off. (In fleet6-integ6-r1
the drone landed home, recharged and took off again 180 s later, ending the
run hovering over its pad.) A low-battery or blocked-exploration return
still relaunches after the recharge.

**Blocked exploration while flying** (`adapters/drone_blocked.py`,
diag-drone3 §1.5). In run drone-3mps exploration was blocked 27 s after the
drone's release, and the drone then hovered by the gate for 546 s until the
low-battery return. Now, while the drone is flying with no operator task,
goal or teleop since the block, and the battery verdict asks for nothing:

- it holds 45 s, alerting `exploration_blocked` "Exploration blocked (…);
  a fresh MGG plan in 45 s (retry N of 3)";
- it then starts exploration again, a fresh MGG plan ("asking MGG for a
  fresh plan (retry N of 3)"). If exploration has not started within 20 s
  (`BLOCKED_RESTART_S`; MGG away, say), that retry has failed: "the
  restart did not start within 20 s", and the next hold begins (review r0
  I6). The hold and the restart belong to the operator-takeover epoch
  they began in (review r4 I1): every operator command the adapter
  session dispatches bumps it first (Stop, Stop All, goals, Return Home,
  Explore on and off, Explore here, teleop, Land, take-off, cancel, body
  and mode commands: `session.OPERATOR_COMMAND_TYPES`), and so does the
  bridge's own Stop. Protocol messages (`hello_ack` on every reconnect)
  and unknown types never do (review r5 I1). Each recovery step reads the
  epoch once, before deciding, and drops its decision (hold, retry or
  return) if the live epoch has moved on by the time it would publish it;
  an automatic start is dropped the same way just before it is made. The
  automatic start keeps its epoch through startup: compared again when
  `exploration.start()` returns, and on the next tick before the start is
  taken for a success. Overtaken, its exploration is stopped (the
  adapter's own stop and a hold, which never bump the epoch) and the block
  is taken over, unless the operator's command was to explore (Explore on,
  Explore here, resume scouting), whose exploration then runs on (review
  r6 I1). The automatic start's retries (while MGG is away, say) carry
  that epoch themselves: an overtaken retry is dropped whether or not its
  restart marker still exists, and every takeover retires both. Other
  starts (the operator's, Explore here, resume scouting) are never
  fenced: an old restart marker is retired when one is taken (review r7
  I1, r8 M1). So a
  concurrent operator command, even one refused later, is never adopted by
  older recovery work (review r5 I2). Once a hold (or restart) is
  established, exploration's status no longer ends it: a map-epoch
  advance stops the blocked session, which then reads `stopped`, and the
  hold goes on. Only the operator epoch, leaving FLYING, teleop or a
  battery return end it (review r5 M1). The adapter's own
  actions never do: exploration's start and stop, MGG's empty path and
  terminal status, route cancels and holds. So a restart ended by MGG's
  empty path is still its own, and its deadline spends the retry if the
  terminal status never follows (review r2 I1). An operator command,
  leaving FLYING, or teleop cancels it, and its deadline then does
  nothing (review r1 I1). Operator
  starts are not bounded;
- once 3 retries have been spent without a successful scouting route, the
  next block returns it home at once, with no fourth hold (review r0 M2).
  It alerts `blocked_return`, lands, and after the recharge and relaunch
  explores again.

Each step is logged. Any operator command during the hold, or a battery
return, ends it; the retries count again from the next successful route or
landing. The 45 s hold covers one departure interval of the ground fleet
through the gate (30 s) with margin, and the three holds together (135 s)
cost 15 % of the scenario's 900 s battery.

**The time needed home** (`needed_home_s`) is the route home at cruise
× 1.3 (or the straight line × 1.5), plus the return's overhead
(`DroneConfig.return_overhead_s`), plus the 120 s reserve. In run drone-3mps
the landing took 12.6 s from the return's trigger to touchdown against 7.0 s
budgeted, and used 3.5 s of the reserve (diag-drone3 §3). The overhead now
counts, from that run:

- 1 s for the return to start: the claim, MGG's plan (0.3–0.4 s) and EGO
  taking the goal;
- 2 s to brake from cruise (1 s at 3 m/s²) and settle over the site. A
  landing descends only once the drone is below 0.2 m/s over its site;
- the move to a site up to `home_tolerance_m` off the pad, at 0.8 m/s
  (1.2 m took 1.5 s): 1.25 s;
- the descent as flown, at 0.7 × `descent_mps` (1.26 to 0.115 m took
  4.1 s at 0.4 m/s set);
- 3 s to confirm touchdown (3.1 s measured).

For the run's 4.73 m route at 1.18 m that is 2.05 + 11.46 = 13.5 s, against
the 12.6 s measured. The reach MGG is given uses the same overhead.

**The low-battery return** starts once the time left is within
`fleet.drone.battery.return_slack_s` (25 s by default, `>= 0`) of the time
needed home. In drone-r4 it fired at 0 s margin ("161 s left, 162 s
needed"), so the failed route home that followed ate the reserve
(diag-drone6 §5.2). The alert now reads "… N s needed plus 25 s slack". The
reach MGG is given (`flight_reach_m`) does not subtract the slack yet: MGG
may still plan a target the drone is recalled from 25 s early (a known
follow-up).

**Landing at home** (diag-drone3 §2). The recharge starts only on a
touchdown within `home_tolerance_m` (1 m) of the pad. In run drone-3mps the
drone landed on the first safe spot of a 3 m search, 1.2 m off the pad and
0.88 m from the back wall: no recharge, and no relaunch possible there. A
return home now lands only on a site the adapter finds within 1 m of the
pad (`DroneBridge._home_landing_site`), reachable flying level from where
the drone is, on the pad's level (within 0.1 m:
not on a robot's back), with no remembered obstacle in its take-off space
(no remembered cell within the 1.755 m take-off radius whose hits have
spanned any height over 0.3 m above the ground and up to 0.5 m over the
take-off height, as the live check counts returns; each cell keeps the
lowest and highest of its hits, so the order of hits in a cell cannot hide
one in the band, review r1 M1; `drone_clearance.takeoff_space_clear`). An
obstacle standing there is in the maps by its current hits, so no site next
to it is chosen; once it has left, ray clearing frees the pad. Another
robot is not in the maps (above): one parked inside the take-off space,
but farther than 1.35 m from the site, does not stop the landing, and the
next take-off waits for the live check to find the space clear.

- With no such site the drone holds over the pad, still `returning`, and
  alerts `no_home_site` "No safe landing site at home (…); holding over
  the pad". It lands as soon as a site appears.
- At the critical level (60 s left) it makes an emergency landing on the
  home site if one has appeared (review r0 I2: the site chosen is kept
  through the approach). A landing still on its way to its site when the battery
  turns critical keeps that site, and its qualification, as an emergency
  landing only if its level approach was checked (review r1 I3, r2 I3):
  a return's home site and an operator Land are checked from the drone's
  pose. Otherwise it descends in place, and recharges only if the site
  under it passes the home checks itself. Otherwise it lands on the nearest safe site within
  3 m that it can reach flying level, alerting
  `no_recharge` "… no recharge will follow". It lands in place if there is
  none. The approach is checked at the drone's current altitude: the body
  (footprint radius + 0.2 m) swept along the straight line, from 0.2 m under
  its underside to 0.2 m over it, must meet no remembered hit and no return
  of the live scan. A site it has to fly to must also have its ground at
  least 0.3 m under the drone's underside (`LANDING_SITE_BELOW_M`,
  inclusive), so a
  platform remembered from above, with the drone now under it, is never
  chosen (review r1 I2). The site under the drone (within 0.2 m) needs no
  approach: its ground below the underside is enough for a vertical
  descent (review r2 I2). A return arrives home at the take-off height, or up
  to EGO's 0.5 m arrival tolerance under it (`EGO_ARRIVAL_M`), so
  `takeoff_height_m` below 0.3 + 0.5 + 0.1 = 0.9 m (`MIN_TAKEOFF_HEIGHT_M`)
  is refused at validation (review r3 I2). The SubT scenario takes off to
  1.2 m.
  A descent never commands a climb: its floor is at most the drone's
  height. The drone then flies there level, holding its altitude,
  and descends only once over the site. If it is not there within 10 s
  (`EMERGENCY_APPROACH_S`), it descends where it is (review r0 C1).
- Only a qualified home landing recharges (and relaunches): one on a site
  that passed these home checks. That covers a return's landing on the
  home site, a critical landing on it, and an operator's Land where the
  site under the drone passes them (review r0 I7). Any other touchdown
  alerts `no_recharge`, and the alert stays until the next take-off. That
  includes an emergency fallback or an unqualified operator landing, even
  beside the pad: "… not on a qualified home site …: no recharge". More
  than 1 m from home it reads "Landed N m from home …: no recharge".
- An operator stop ends the hold, as it ends a return.

**A failed route home** (operator policy after diag-drone6 §5.1, run
drone-r4: three attempts in 12 s, then 95 s hovering until an emergency
landing 41 m from home with 52 s left) is asked for again, a fresh MGG
route each time, for as long as the battery covers the trip home and the
reserve (`margin_s` >= 0). There is no fixed attempt count. EGO's
occupied-start retreat runs before a route fails. The first failure, and a
failure 2 m or more closer to home than the last (`RETURN_PROGRESS_M`), are
retried at once; any other after 3 s (`RETURN_RETRY_BACKOFF_S`). Each
failure alerts `return_retry` "Route home failed (attempt N); retrying now
| in 3 s; battery margin M s over the trip home". `return_failed` is no
longer raised.

Once the battery no longer covers the return (`margin_s` < 0, while
returning and not holding over the pad), whether the route home is flying
or failed, the adapter looks for a site where the drone is
(`DroneBridge._away_landing_site`, as for a critical landing: safe observed
ground, reachable flying level, ground at least 0.3 m under the drone, and
no fresh peer within the footprint radius + 1.0 m,
`PEER_LANDING_CLEARANCE_M`; a peer position counts while peer
coordination holds it fresh, 3 s). The drone lands there before the reserve
is used, alerting `landing_away` "Battery no longer covers the return (…):
landing at a safe site N m from home; no recharge will follow"; the
touchdown alerts `no_recharge`. With no such site it keeps returning
(route, retries) and alerts `no_landing_site` (critical) "… no safe landing
site in reach (…): still returning; emergency landing at the critical
level". The emergency landing at the critical level stays the last resort.
The peer clearance applies to the critical landing too. The judge's flags
mark such a landing "landed away: the battery no longer covered the
return" (`landed_away` under `landed_without_recharge`).

Review r0 of return-persist added three things:
- **The landing away is budgeted for its own site** (#3): its approach at
  0.8 m/s (`SITE_MOVE_MPS`), braking and settling (`ARRIVAL_S`), and its
  descent to the site's own ground at 0.7 × `descent_mps` with the touchdown
  settle (`DroneConfig.landing_away_s`), plus the reserve. While the margin
  warning is up the adapter looks for a site where the drone is, flying or
  returning (`FlightSupervisor.away_site_wanted`). Flying, the low-battery
  return also starts once the time left is within `return_slack_s` of that
  landing ("… the landing at the nearest safe site needs N s, the trip home
  M s, plus 25 s slack"). Returning, the drone lands there once the time
  left no longer covers the costlier of the trip home and that landing, so
  a site 10 m down a shaft is landed on while the battery still covers the
  trip home, and the touchdown keeps the reserve.
- **The fallback site is known before any warning** (review r1): flying or
  returning, the adapter looks up the fallback landing site where the drone
  is once a second (`FALLBACK_SITE_PERIOD_S`), whatever the battery and the
  `warn_margin_s` setting, and caches it (`FlightInputs.fallback_site`). The
  supervisor budgets its landing every tick, so the return starts within the
  slack of the costlier of the trip home and that landing even with
  `warn_margin_s` 0 over a 20 m shaft. Telemetry says which budget holds:
  `budget_basis` `landing_site`, `home`, or `home_no_site` (no site found:
  the trip home only, also said in the `low_battery_return` alert, "no
  landing site known nearby, home budget only"), and `fallback_needed_s`.
- **The site is checked all through the landing** (#1): aerial platforms
  have no peer separation monitor, so every tick of a landing (not an
  emergency landing) the adapter checks its site against fresh peers and
  other robots' pads (`FlightInputs.landing_blocked`). Taken, the descent
  stops where the drone is (it never climbs) with `landing_site_taken`
  "Landing site no longer clear (…): stopped the descent; choosing another
  site". A landing away goes back to `returning` (a new flight-state
  transition, `landing` → `returning`), asks for its route home again and
  lands at another site if one is still due; a landing at home holds for
  another home site; an operator landing hovers.
- **Other robots' pads** (#2) are never landing sites, their owner there or
  not (docs/operations/drone-pad-exclusions.md). Peer and pad refusals now
  apply to every landing site the adapter chooses: away, critical, home and
  an operator Land.

While it explores, EGO's rates in the drone container:

    docker exec swarmdeck-drone-1 bash -lc 'source /opt/ros/jazzy/setup.bash && source /opt/ego/install/setup.bash && timeout 60 ros2 topic hz /robot_4/flight/position_cmd | tail -n 4; timeout 60 ros2 topic hz /robot_4/ego/planning/bspline | tail -n 4'

**The judge**, given the run directory, judges only the trial's window:
records whose `sim_s` lies from `start.json`'s `sim_s` through its deadline
(`parameters.minutes` later). Recording goes on while the maps settle and
archive after the stop; those records are counted under `after_window`,
with whether a relaunch came only then, and decide nothing. It exits 0
when, inside the window:
- **ahead** (same time, `ahead_metric` `same_time`; the operator's ruling
  on diag-drone4 §5 D6): at some time t while the drone flies (its last
  flight state at or before t is not `landed`), its farthest horizontal
  distance by t from one reference exceeds every ground robot's farthest
  distance by t by more than 5 m (`ahead_margin_m`). The reference is the
  mean of every robot's starting position, the drone's included: its start
  behind the fleet alone puts it 0.5 m farther out in the hangar. The
  largest such lead is `drone_lead_m`, at `drone_lead_at_s` (simulated
  seconds in a trial), with the two running maxima then
  (`drone_farthest_at_lead_m`, `ground_farthest_at_lead_m`). The whole-run
  maxima (`drone_farthest_m`, `ground_farthest_m`) are still reported but
  decide nothing: they compared a battery-limited sortie with 20 minutes of
  ground driving. Positions are the world-frame ground truth of
  `trajectory.csv` (`position_source` `ground_truth`), or the dashboard's
  poses when a run has none. Recomputed: drone-r2's largest lead is
  0.9 m, at take-off (after its release, -5.2 m at sim 583: 84.3 m against
  robot_0's 89.4 m), and drone-3mps's is 0.9 m, also at take-off. Both fail;
- **merged:** at one sample the drone and a ground robot are in one map as
  the merged-view assembler accepts it (`ComponentCatalogue._resolve` in
  `server/swarmdeck_server/api/replica_components.py`): the same
  `live_mapping.component_id`, the component of the map product each has
  adopted (the map authority is product-gated), and every robot publishing
  that component then holding an accepted solution (`solution_order` not
  the pre-solution `[0, -1]`), all from one optimizer (their clocks may
  differ). An anchor robot still on its own pre-solution product shares the
  component ID of a solution anchored at it, but is not merged. Listed in
  `merged_with`. `peer_slam.by_peer` counts closures at frontend
  registration, before the optimizer and product adoption; it is reported
  as `registered_with` and decides nothing;
- it made at least one automatic return and landing, each with
  `remaining_s` at least the reserve; it took off again after a recharge;
  and no `collision` alert was raised.

It exits 2 and names each failed criterion otherwise. The fleet-award check of the
operator-directed run below is reported under `skipped`: N/A (blocked) while
the auction is off. `position_cmd` should be near 100 Hz and the replan
(`bspline`) at least 0.5 Hz while exploring.

It also flags, without failing on them, what went wrong silently in run
drone-3mps (diag-drone3): `blocked_airborne`, each stretch of exploration
`blocked` while the drone hovered (`flying`), with its length in simulated
seconds; and `landed_without_recharge`, each touchdown after which no
recharge started, with the `no_recharge` alert if raised. A recharge is a
countdown (`recharge_remaining_s`), or with `recharge_s` 0 an instant swap:
the battery risen to full on the ground after landing lower, from any
charge (review r0 M1, r1 M3). The relaunch criterion counts both. `flags` lists them
as text; on run drone-3mps: "blocked while airborne for 546 s (from sim
219.0 s)" and "landed with no recharge (sim 776.0 s)". `tools/sim_trial.py`
writes the same per drone (`start.json`'s `drones`) to `metrics.json`'s
`drone_flags` and appends them to its summary line.

Since diag-drone4 §5 G3 the judge also flags three more things:
- `occupied_starts`: the occupied starts the adapter handled in the window.
- `short_of_goal_s`: stationary waiting short of arrival (older adapters
  included settling; see “Failed scouting endpoints and selection feedback”).
  `settling_s` is reported separately, not flagged. These
  are gains of cumulative counters in the drone's flight telemetry
  (`DroneBridge.flight_counters`); a fall in a counter is an adapter
  restart. They are null for runs recorded before the counters existed.
- `stayed_at_start`: each ground robot never farther than 3 m
  (`START_AREA_M`) from its own start. In run drone-r2 it flags "robot_3
  never left its start area (1.0 m from its start at most)".

**Operator-directed exploration in the lower level**, on a stack launched
for these checks alone, not one kept after a trial: a trial stops the
mapping service and every C-SLAM peer before it archives the maps, even with
`--keep-stack`, so its stack no longer maps. On tuf:

    cd ~/swarmdeck-ws/drone-scout
    ./scripts/sim-up --down
    SWARMDECK_DRONE_SPEED_MPS=3 ./scripts/sim-up --scenario subt_drone \
        --render gpu --odometry drift --robot-poses ground_truth

With `SWARMDECK_MGG_TOUR` and `SWARMDECK_MGG_FLEET` unset, MGG runs with
its tour on and its auction off, as in the trial. Wait until all five robots
are online on the dashboard and the drone reports `landed`; take it off and
press Explore, and once it scouts the tunnel, in the dashboard:
1. With the drone selected and Set goal armed, click the floor of the lower
   level reached by the ramp descent (about z = −3.9 m) with "Explore if
   unknown" on: the goal is 1 m above the clicked floor, EGO flies it and the
   drone reaches it (`nav_status` `succeeded`) with no collision alert.
2. "Explore here" on the drone's card, then a point on the lower level: the
   drone flies there, the card reads EXPLORING REGION, and it explores
   inside its default box around the point only; when the box is exhausted
   it scouts again. MGG's "left the fleet; claims released" and the ground
   robots' next award without the drone are N/A (blocked): with the auction
   off, leaving the fleet counts as held and there is no award.
3. Move down (F) for two seconds, then Move up (R): it descends, climbs, and
   hovers on release; over the lower level's floor, Move down stops about
   0.5 m above it.
4. Land on the lower level, then Take off: the landing is refused or
   relocated if the ground under the drone was never observed.

**Results.** One row per run: date, SwarmDeck commit, `ARGOS_REF`,
`EGO_REV`, `MGG_REV`, speed, real-time factor, the judge's numbers
(`drone_farthest_m`, `ground_farthest_m`, `merged_with`, the automatic
landings' `remaining_s`, `relaunched`, `collisions`) and the two `topic hz`
rates; then one row per operator-directed check with its observed messages.
No run has been recorded yet.

| Date | SwarmDeck | `ARGOS_REF` | `EGO_REV` | `MGG_REV` | Speed | RTF | Judge | `position_cmd` | `bspline` |
|---|---|---|---|---|---|---|---|---|---|
