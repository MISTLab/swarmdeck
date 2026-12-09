# Exploration v2: ground local planning (phase 1a)

Phase 1a of the exploration architecture
(`docs/superpowers/specs/2026-10-03-exploration-architecture-design.md`)
moves ground planning to MGG's rolling-window local planner. MGG's global
graph becomes temporary guidance, and Nav2 only tracks the path the local
planner splices in. This page covers the deployment switch, what each mode
runs, and how it is packaged.

## The switch

`exploration_architecture` is `legacy` (the default) or `v2`. Every consumer
resolves it with `adapters/exploration_architecture.py`, which rejects any
other value and any two configs that disagree (contract C3).

| Where | Source of the value |
| --- | --- |
| Simulation MGG (`deploy/mgg/fleet.launch.py`) | the scenario's top-level `exploration_architecture` |
| Simulation Nav2 (`swarmdeck_bringup/session.launch.py`) | the same scenario key |
| Hardware MGG (`deploy/mgg/hardware.launch.py`) | the robot config's top-level `exploration_architecture` |
| Hardware Nav2 (`swarmdeck_nav` `botman.launch.py`, `aslan.launch.py`) | the launch argument `exploration_architecture:=v2` |

In phase 1a v2 applies to ground robots only. An aerial planner is forced to
`legacy` whatever the config says; p1b lifts that.

## What v2 runs

For each ground robot `<robot>`, beside the unchanged planner and PCI in
`<robot>/mgg`, v2 adds `mgg_local_planner_node` in `<robot>/mgg/local_planner`.
It reads the planner's parameter file, under the same node name, and its
overrides, so both plan for the same body.

| Local planner input | Topic |
| --- | --- |
| `pointcloud` | `/<robot>/scan/points` in simulation; `exploration.planner.cloud_topic` on hardware (`/ouster/points` on the Bunkers) |
| `odometry` | the robot's odometry |
| `global_guidance` | `/<robot>/mgg/global_guidance` (the planner's guidance) |
| `no_go_zones` | `/<robot>/mgg/no_go_zones` (SwarmDeck's terrain zones) |
| TF | the robot's `tf` and `tf_static` |

The planner reads the local planner's status at
`/<robot>/mgg/local_planner/status`. The local planner publishes
`local_path`, `local_path_invalidation` and its terrain grid
`traversability` in its own namespace. The grid holds admitted (0),
refused (100) and unknown (-1) cells.

### Nav2: controller only

v2 ground robots use `nav2_params_v2.yaml` (simulation, Jazzy) or
`botman_nav2_params_v2.yaml` (Botman and Aslan, Humble). Their lifecycle
manages only `controller_server` and `velocity_smoother`. There is no planner,
behavior tree or recovery server.

- **Controller, simulation:** Regulated Pure Pursuit at 1.5 m/s. The robot
  reverses only on a path MGG marks reverse (operator, 2026-11-11): the
  adapter sends such a path to `FollowReversePath`, which reverses whenever
  its lookahead point is behind the robot, and every other path to
  `FollowPath`, which never reverses. `FollowPath` turns on the spot until
  the path is nearly ahead (lookahead point within 15°), and never turns
  faster than MGG's 0.6 rad/s turn rate while driving: its
  `regulated_linear_scaling_min_radius` of 2.5 m scales speed in any bend
  tighter than 1.5 m/s ÷ 0.6 rad/s. At RPP's default 45° it set off on tight
  arcs at up to 1.2 rad/s and tipped turning on uneven ground (2026-11-12).
  Reversing toward any point behind the robot had backed it onto
  lips it had climbed forwards, on paths MGG marked forward. MGG certifies a
  forward path that sets off behind the robot for the turn on the spot
  `FollowPath` makes onto it, not for backing out (2026-11-14).
  Known gap: a robot with its nose over a drop and room to turn has no
  certifiable turn and does not back out on its own, so it stands (MGG test
  `OverADropOnlyBackingOffIsCertified`); backing out wherever no forward path
  was certified shuttled in and out of a SubT pocket for the rest of a run.
  RPP's collision check is off: MGG certifies the path, and a second veto that
  disagreed with it stopped a robot at a corridor's end for good. MPPI, which
  samples both directions at once, averaged them to a standstill on paths that
  set off sideways or doubled back (20 s each, until the progress timeout) and
  cruised near 0.9 m/s (2026-10-21 single-Bunker trials).
- **Controller, Botman and Aslan:** `nav2_mppi_controller::MPPIController`
  with the DiffDrive model. `enforce_path_inversion` drives a reverse segment
  as reverse. CostCritic checks the whole footprint.
- **Velocity limits:**

  | Stack | vx max (m/s) | vx min (m/s) | yaw rate max (rad/s) |
  | --- | --- | --- | --- |
  | Simulation (Bunker, Scout Mini, Spot) | 0.6 | -0.15 | 1.2 |
  | Hardware Bunker | 0.4 | -0.2 | 0.45 |

  The velocity smoother after the controller keeps its legacy limits, which
  cover these.
- **Local costmap:** layers in this order: `terrain_layer`, `obstacle_layer`,
  `inflation_layer`.
  - `terrain_layer` is a StaticLayer on
    `/<robot>/mgg/local_planner/traversability`. It is transient-local, and
    footprint clearing is off, so a robot standing on refused terrain does not
    clear it.
  - `obstacle_layer` is the legacy live layer. It combines by max, so a
    clearing raytrace never lowers a terrain refusal (lethal 254).
  - Unknown space is tracked: the grid's -1 reads as 255, no information.

### Qualification and fallback

- **CPU:** MPPI (batch 1000, 56 steps at 20 Hz) costs more than DWB. The
  Orin's controller CPU and the local planner's p95 cycle (≤300 ms) are
  measured in the phase 1a acceptance. Until then, v2 is not qualified on
  hardware.
- **Fallback:** if MPPI does not fit, RPP without reverse is the fallback.
  It drops the bounded reverse, so it needs a renewed acceptance before use.

## Packaging (C7a)

- **MGG image:** `COPY adapters/exploration_architecture.py /app/adapters/`,
  like `drone_config.py`. The launch files put the image or checkout root on
  `sys.path`.
- **Sim and robot-ros2 images:** unchanged. They already copy `adapters/`.
- **Nav2 image:** only the resolver, at
  `/opt/swarmdeck_shared/adapters/exploration_architecture.py`, with
  `/opt/swarmdeck_shared` on `PYTHONPATH`.
- `adapters` stays a namespace package everywhere: never add
  `adapters/__init__.py`.

**Acceptance MGG pin.** `Dockerfile.mgg`, `Dockerfile.sim` and
`Dockerfile.robot-ros2` pin `MGG_REV` to
`2ec713e419ea33828fa49164c2f759c582e9e800`. That SHA is on the MGG lane
branch `ev2-p1b` and includes the local planner, its messages and the
guidance (phase 1a Tasks 5 and 6), plus the drone viewpoint selector and
its identified request wire (phase 1b Tasks 4 to 6). The pin is temporary:
phase 1b Task 12 replaces it with the merged `ros2` SHA before acceptance.
The images build only once that lane SHA is on GitHub.

### Image smoke test

Build the four images, then run:

```bash
pytest -q tests/deployment/test_v2_images.py --run-v2-images
```

It runs `tests/deployment/v2_image_smoke.py` in each image with
`--network none` and `--entrypoint bash`. Override the tags with
`SWARMDECK_V2_<MGG|SIM|ROBOT_ROS2|NAV2>_IMAGE`. Each image:

- imports the resolver;
- on MGG, sim and robot-ros2, also imports `adapters.drone_config` and
  `mgg_msgs.msg.LocalPlannerStatus`;
- on sim and robot-ros2, also imports `adapters.peer_coordination`;
- loads its launch descriptions with v2 on;
- where Nav2 runs, loads the MPPI and costmap layer plugin libraries.

## Acceptance (C8)

The phase 1 acceptance scenario is `configs/5robot_subt_drone_v2.yaml`. It is
`5robot_subt_drone.yaml` with two changes: `exploration_architecture: v2`, and
`simulation.mesh: {range: unlimited, cap_bandwidth: false}`. Comms are phase
3. Each run is:

```bash
python3 tools/sim_trial.py run --scenario configs/5robot_subt_drone_v2.yaml --build --minutes 15 --label p1a-acc-N
```

followed by the exporter and the scorer (phase 1a Task 13).
