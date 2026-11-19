# Jolt terrain contact

Native contact physics belongs in the sibling `../argos3` fork, pinned as
`ARGOS_REF` (currently `90a4c804`). SwarmDeck no longer patches ground-robot
models: the wheel/track step helper (`apply_steps.py`, `swarmdeck_step.h`) was
removed on 2026-10-07. It repositioned the chassis onto a raised landing with
`SetPosition`, at least 0.10 m per control tick, without a matching velocity; on
the SubT mesh that moved a Bunker 0.101 m in one 10 ms tick while it was
commanded 0.106 m/s
(`_lanes/p1-qualification-20261007/common22-baseline-r1/ground-spike-physics`).

Without it, Bunker, Bunker Mini and Scout Mini climb what their native Jolt
bodies climb: a 0.05 m step at 0.3 and 0.6 m/s, and they stop against 0.06 m
(`_lanes/p1-qualification-20261007/native-step-limit`). `RobotSpec.max_step_height`
carries that 0.05 m to the planners. Descents, ramps and contact-driven roll and
pitch are unchanged. Spot keeps its native per-substep lift, bounded to 0.5 m/s
with a 35 cm step envelope; it never changed pose directly.

Robot bodies enable Jolt's `mEnhancedInternalEdgeRemoval`. The Bistro manhole
reproduction found a robot stuck on an internal triangle edge despite clear
forward shape casts. This option rejects ghost edge contacts while retaining
the terrain faces and actual obstacles.

`CJoltGroundRobotModel` sets moving-contact surface velocities, and Jolt supplies
traction bounded by friction and support load. It does not overwrite chassis
linear/angular velocity, so gravity, terrain attitude, and airborne motion
remain physical. Ground robots inherit the engine's configured
`default_friction`.

Run the Bistro contact regression against a local ARGoS build:

```bash
server/.venv/bin/python deploy/patches/argos/run_tests.py ../argos3/build \
  --bistro ../argos3-examples/experiments/bistro_exploration/assets/bistro_exterior.glb
```

The runner uses the Jolt build's ABI flags. It extracts nearby road/manhole
triangles into temporary storage, reproduces the legacy stall, verifies traversal
with corrected contacts, and verifies that an added wall still stops the robot.
No Bistro geometry is copied into the repository. It requires a C++ compiler
and NumPy.

The native ARGoS checkout also contains Bunker, Scout Mini and Spot attitude
regressions on a mesh incline:

```bash
cmake --build ../argos3/build -j8
ctest --test-dir ../argos3/build -R '^jolt_mesh_' --output-on-failure
```

## Opt-in parked lidar scheduling

`apply_parked_lidar.py` adds `parked_framerate_divider` and `parked_after_ticks`
to the lidar sensor and camera pool without changing RGB/depth cameras or
normal lidar defaults. `swarmdeck_lidar_schedule.h` chooses the original
schedule until the physical anchor has been exactly still for the configured
grace period; any translation or rotation restores it immediately. Simulation
clock reset restarts the grace period. The four lidar faces remain synchronized.
The patch also adds the helper to the installed public-header list. Unknown
upstream insertion anchors fail before any source files are written; applying
the patch twice is idempotent.

`Dockerfile.argos` applies it to the pinned fork. Offline regressions compile
and execute the standalone scheduling helper and test patch application against
the pinned ARGoS sources:

```bash
server/.venv/bin/python -m pytest -q \
  swarmdeck_ros/src/swarmdeck_sim/test/test_argos_parked_lidar.py \
  swarmdeck_ros/src/swarmdeck_sim/test/test_make_argos_session.py \
  swarmdeck_ros/src/swarmdeck_sim/test/test_simspeed_benchmark.py
```

Configuration, fidelity trade-offs, the **tuf-only** unpaced benchmark, and
remaining runtime qualification are in `configs/README-simspeed.md`.

## Unit drift odometry

`apply_unit_odometry.py` normalises the drift odometry sensor's orientation on
every tick. The sensor composed it with each tick's ground-truth rotation and
never normalised it; the physics engine's float32 quaternions have a squared
norm of 1 + 2.8e-8 on average and ARGoS inverts by conjugation, so the sensor's
norm grew, and with it every distance the odometry reported: 1.1e-5 per
simulated second at 100 ticks a second, with no drift configured. Measured on
12 robots of three SubT runs (2026-11-19): 2 % after 30 minutes, which put
robots 0.8 to 2.4 m from their hangar slots after Return Home and made the
C-SLAM gate reject the loop closures that would have corrected it.

`Dockerfile.argos` applies it to the pinned fork. The first regression checks
the patch against the pinned sources; the second replays 1000 simulated
seconds of float32 poses through the sensor of an installed ARGoS (the
simulator's build image; `odometry_replay.cpp`, `odometry_replay.py`) and is
skipped elsewhere. Unpatched it reports 1.0098 of the last 100 m driven. The
same replay, given an `orientation_drift`, measures what
`simulation.odometry_drift_percent` means on a recorded track:

```bash
server/.venv/bin/python -m pytest -q \
  swarmdeck_ros/src/swarmdeck_sim/test/test_argos_unit_odometry.py
```
