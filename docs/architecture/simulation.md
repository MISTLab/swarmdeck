# Simulation

SwarmDeck uses an ARGoS fork that adds a Filament-based photorealism medium and a Jolt physics
engine. The simulator publishes sensor data and continuous odometry; peer
Swarm-SLAM and native MOLA provide the single mapping pipeline.

For the current timestamp contract, adapter/estimator optimizations, reproducible
benchmarks, and tuning tradeoffs, see [Simulation performance](../operations/simulation-performance.md).

## Launch and inspect a simulation

Use a dedicated checkout and Compose project. The launcher writes mission state
and controls a reset supervisor. Start separate simulations only in isolated
slots with separate sessions and ports. See [current stack](../operations/current-stack.md).

```bash
make build-sim RENDER=gpu SIM_ARGS=--dry-run
make build-sim RENDER=gpu
make up-sim RENDER=gpu SIM_ARGS=--no-build
./scripts/sim-up --status
make down-sim
```

The build-only path uses a temporary environment for Compose interpolation.
It leaves the mission, supervisor and custom overlay untouched. Running
`make up-sim` starts the selected services, including the server and UI.
`make down-sim` stops the supervisor and removes the selected containers,
preserving volumes. For software rendering omit `RENDER=gpu`. Use
`SCENARIO=3robot ODOMETRY=drift` for the smaller synthetic workload.

## Why

**Camera images were not photographs.** The detection pipeline (prompted YOLOE,
depth projection, operator review) is a headline feature, and the classes in
`adapters/perception/catalog.py` were calibrated on real photographs. Flat-shaded
SDF primitives are not the input that catalog describes.

**Odometry drift was a model, not a measurement.** The `drift` mode is useful
for fast control-path smoke runs. Sensor-backed runs use Fast-LIVO2, while
peer Swarm-SLAM remains the only corrected-pose authority.

**Lidar fidelity was CPU-bound.** Without an NVIDIA runtime, `gpu_lidar`
raytraced on the CPU at roughly 0.58x real time, which is why the mapping lidar
sat at 360 samples per revolution and distant walls came out dotted. The
photorealism medium renders through Vulkan and reaches 0.93x real time on the
*software* rasterizer with four robots, a 17-ring lidar and 320x240 RGB-D
cameras.

## Topology

```
┌─ argos container (no ROS) ──────────────────┐
│ argos3 + fork plugins + libswarmdeck_argos  │
│   jolt physics · photorealism (Vulkan)      │
│   photorealistic_lidar · _camera · imu      │
│   <odometry implementation="external">      │
│                                             │
│   <loop_functions swarmdeck_bridge> ────────┼──► /run/swarmdeck/argos.sock
│   <media external_estimator id="uf"> ───────┼──► /run/swarmdeck/uf.sock
└─────────────────────────────────────────────┘
        │                              │
        ▼                              ▼
┌─ sim container (Jazzy) ─────────────────────┐
│ swarmdeck_argos_bridge                       │
│  /clock /ns/scan/points /ns/odom /ns/imu     │
│  /ns/camera/* /ns/tf                         │
│ adapter_sim ────────────────► server :8080  │
└─────────────────────────────────────────────┘
        │
        ▼
┌─ peer + MOLA + MGG services ────────────────┐
│ peer Swarm-SLAM → MOLA products → MGG       │
│ FollowPath controller and local costmap      │
└─────────────────────────────────────────────┘
```

The simulator, bridge and estimator share one runtime volume. Fast-LIVO2
runs in its own container on ROS 2 and the rest of the stack is Jazzy, and
they never have to interoperate over DDS, because the estimator's answer returns through
ARGoS as an ordinary `CCI_OdometrySensor` reading rather than over DDS. The
estimator's own ROS traffic stays inside its container. Fast-LIVO2 builds from source,
enabling native deployment across both ARM64 (NVIDIA Jetson / Apple Silicon / ARM servers)
and AMD64 architectures.

ARGoS dials both sockets; the other two bind them. That decides startup order,
and `argos-entrypoint.sh` waits for the generated experiment rather than racing.

It waits for a *fresh* one specifically. The runtime directory is a named
volume that outlives the containers, so the previous run's `session.argos` is
already on disk at startup and mere existence proves nothing: ARGoS therefore
refuses any experiment older than its own container start, and the generator
renames its output into place so that mtime always belongs to a complete file.
Restarting the `argos` service alone against an already-running `sim` is the
one legitimate case this rejects; set `ARGOS_ACCEPT_STALE=true` for it.

## What generates what

| File | Written by | Read by |
|---|---|---|
| `<runtime>/indoor.gltf` | `scenario/make_argos_world.py` | photorealism `<prop>` (drawn) |
| `<runtime>/indoor_collision.gltf` | same run of the same script | Jolt `<mesh>` (collided with) |
| `<runtime>/session.argos` | `scenario/make_argos_session.py` | `argos3`, and `argos_mounts.py` for the estimator's extrinsics |
| `<runtime>/argos.sock` | the ROS bridge (bind) | the loop function (dial) |
| `<runtime>/uf.sock` | Fast-LIVO2 (bind) | the `external_estimator` medium (dial) |
| `argos/assets/props/*.glb` | `make_argos_world.py --props`, committed | both, per detection target |

`<runtime>` is `/run/swarmdeck` under Compose. Keep it short: a Unix socket path
over 107 bytes fails to bind, and the error names neither the socket nor the
limit.

## Single sources of truth

Two tables decide almost everything, and both are read by several subsystems
that would otherwise drift apart in silence.

**`scenario/spawn_fleet.py`** holds `RobotSpec` and `LidarSpec`. The same rows
become Nav2's footprint and inflation radius, SLAM's `base_link -> lidar` static
transform, the adapter's `hello`, and the sensor mounts in the generated
experiment. A lidar mounted 0.25 m below where SLAM believes it is tilts and
offsets every scan, and nothing raises.

`RobotSpec.track_gauge` is the sharpest edge here: the ARGoS controller turns a
commanded `(v, omega)` into wheel speeds with it and the Jolt model turns them
back with its own `TRACK_GAUGE` constant, so a disagreement scales every turn
rate for the whole run. `swarmdeck_sim/test/test_make_argos_session.py` asserts
they match.

**`scenario/generate_world.py`** holds the floor plan, the furniture and the
seeded target placement, and both world backends build from it. A detection
scored against one backend's world is otherwise being compared with a run of a
different building.

## Environments and Scenarios

Prebuilt environments are rows of one table, `scenario/worlds.py`
(assets, transform, lamps, exposure,
deployment, targets); `make_argos_session.py` renders whichever row the
config's `world:` names, and `session.launch.py` and the visual test ask the
same table whether a world is prebuilt or procedural.

1. **Procedural Indoor World (`world: procedural`, default)**:
   - Configured in `configs/4robot.yaml`, `configs/3robot.yaml`, etc.
   - Procedurally generates a seeded multi-room indoor facility (`indoor.gltf`) with walls, doorways, rooms, and furniture.
   - Uses a 30 × 30 × 6 m arena, overcast daylight, and point lights.

2. **Amazon Lumberyard Bistro (`world: bistro`)**:
   - Configured in `configs/4robot_bistro.yaml`, `configs/3robot_bistro.yaml`, `configs/bistro.yaml`.
   - Set `SWARMDECK_BISTRO_DIR` to the absolute path of the Bistro assets directory for both local tests and Compose.
   - Uses the realistic Parisian street scene (`bistro_exterior.glb`) from `argos3-examples/experiments/bistro_exploration`.
   - The glTF geometry is loaded directly into Jolt physics as a
     `<mesh id="world_mesh">` entity, at exactly the position, orientation and
     scale of the photorealism `<prop>`, with zero proxy collision boxes.
   - Physics and rendering read two different FILES, though, and the difference
     is one mesh: the drawn `indoor.gltf` has a floor slab, the collided
     `indoor_collision.gltf` does not. The `<jolt>` engine already supplies the
     ground as a `<floor height="0">` plane, and the slab's top face is also at
     z=0, so cooking it into the collision mesh rests every robot on two
     coincident surfaces. The degenerate contacts cost 60-100% of the commanded
     turn rate (position-dependent, all three platforms) while leaving
     translation almost untouched: a robot that drives but will not turn, with
     nothing logged anywhere. The renderer still needs a floor to photograph,
     hence the split rather than deleting the slab outright.
   - Uses a 200 × 210 × 70 m arena, PBR night lighting with 28 street lamps, San Giuseppe IBL environment map, and EV 5.6 camera exposure (`aperture="2" shutter_speed="0.02" sensitivity="400"`).
   - Start poses distributed along the 141 m closed road circuit.

```bash
# Launch Bistro in ARGoS:
make up-argos-bistro          # software rendering
make up-argos-bistro-gpu      # NVIDIA GPU
make up-argos-bistro-dri      # Intel/AMD DRI

# Capture Bistro visual test dashboard:
make visual-test-bistro       # -> /tmp/swarmdeck_visual/fleet_visual_dashboard.png
```

3. **DARPA SubT Finals Prize Round World 01 (`world: subt_finals`)**:
   - Configured in `configs/4robot_subt_finals.yaml`.
   - The Finals staging hangar and the 450 m tunnel circuit behind it, from the
     argos3 fork's `photorealism/environments/finals_prize_round_world_01`
     are regenerated there, not vendored). Mounted into the `argos` and `sim`
     containers at `/app/argos3-environments/finals_prize_round_world_01`;
     `SWARMDECK_SUBT_FINALS_DIR` overrides the host path.
   - Visual (`finals_prize_round_world_01.glb`, 3.7 M triangles) and collision
     (`.collision.glb`, the tiles' own lower-poly colliders, 1.3 M) are
     different files at one transform, checked by the scenario tests.
   - Underground: no sky, no sun, 88 SDF lamps in the staging area and the lit
     tiles; the rest is dark, as in the competition (the robots there carried
     their own lights). Exposure `aperture="2" shutter_speed="0.04"
     sensitivity="400"`.
   - The fleet deploys in the staging hangar (floor z = -0.01, walls at
     y = ±5.5, back wall x = -20, all measured through the collision mesh with
     Jolt ray casts), two columns at x = -14.5 / -16.5, y = ±1, facing +x:
     the tunnel leaves through a 3.3 m gate at (-10.5, 0). robot_0 is at the
     head of the group. Detection targets stand along the walls of the first
     tunnel tile (0.7 m off each wall) and in the hangar's back corners;
     `MeshSurface(below=1.0)` keeps them on the floor rather than the 3.5 m
     ceiling.

```bash
make up-argos-subt            # software rendering
make up-argos-subt-gpu        # NVIDIA GPU
make up-argos-subt-dri        # Intel/AMD DRI
make visual-test-subt         # -> /tmp/swarmdeck_visual/fleet_visual_dashboard.png
```

4. **DARPA SubT Cave and Urban Circuit Practice 01** (`subt_cave`, `subt_urban`):
   - `configs/6robot_subt_cave.yaml` and `configs/6robot_subt_urban.yaml`
     deploy five Bunkers and one MGG drone with floodlights and drift odometry.
   - Urban starts on the metro platform facing the exit. Four moving boxes
     cross the platform and corridors, reversing at their endpoints or on
     contact. They remain active with `TARGETS=0`.
   - `TARGETS` controls the additional SwarmDeck detection props scattered
     over reachable floors, not the original SubT artifacts in the mesh.
     `DETECTOR=1` also starts YOLOE; leave RGB cameras enabled for detection.

Generate missing Urban meshes once from [Open Robotics on Gazebo Fuel](https://app.gazebosim.org/OpenRobotics/fuel/worlds/Urban%20Circuit%20Practice%2001)
([CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)):

```bash
envs=../argos3/src/plugins/simulator/photorealism/environments
python3 -m venv /tmp/fuel-venv
/tmp/fuel-venv/bin/pip install trimesh pycollada numpy pillow
/tmp/fuel-venv/bin/python "$envs/import_fuel_world.py" \
    "OpenRobotics/worlds/Urban Circuit Practice 01" --out "$envs"
```

For assets elsewhere, set `SWARMDECK_SUBT_URBAN_DIR` to the directory
containing both GLBs and the lights XML. Build on first launch so the
simulator includes obstacle motion:

```bash
make up-sim SCENARIO=subt_urban RENDER=gpu ODOMETRY=drift TARGETS=10
make down-argos
```

## Rates

Set in `make_argos_session.py`, and not free choices.

| Setting | Value | Why |
|---|---|---|
| `ticks_per_second` | 100 | The estimator's `make_profile.py` derives IMU noise densities that scale by `sqrt(rate)`; a 10x rate error is a 3.16x noise error it cannot see. |
| lidar | 10 Hz | What a VLP-16 spins at. `framerate_divider="10"`. |
| camera | 5 Hz | Matches the adapter's JPEG preview budget. Resolution, not rate, is the main render-cost dial. |
| bridge exchange | 10 Hz | What ROS sees, and the `/clock` rate. |
| lidar rings | 17 over ±15° | VLP-16 geometry plus a ring at elevation 0. The estimator needs the vertical structure; SLAM Toolbox needs the horizontal ring, because `cloud_to_scan` in `slice` mode selects exactly that and an even ring count leaves nothing at elevation 0. |

The simulation is paced to real time by the loop function, because the operator
UI, the WebRTC video and teleoperation all run on wall-clock time while
everything inside ROS runs on the bridged `/clock`. Headless ARGoS has no pacing
of its own. The pacing only ever sleeps: when the estimator holds the lockstep
exchange up the simulation simply runs slow, rather than skipping the exchange
that carries the sensor data.

## Robots

| Config profile | ARGoS entity | Chassis | Lidar height |
|---|---|---|---|
| `bunker` | `bunker` | 1.023 × 0.778 m, 170 kg | 0.720 m |
| `scout_mini` | `scout_mini` | 0.612 × 0.580 m, 25 kg | 0.4525 m |
| `spot` | `spot` | 1.100 × 0.500 m, 32.7 kg | 0.970 m |

All three are plugins in the ARGoS fork, beside its existing `bunker-mini`
(which is a *different, smaller* machine and not what SwarmDeck's hardware fleet
runs). Spot is a rigid body driven by differential steering: the gait is not
simulated, and its collision shape is the standing envelope so that nothing
drives through the space its legs occupy. The legs appear in the glTF visual,
which is what the cameras and the photorealistic lidar actually raytrace.

**Every entity type needs a `<type>.visual.xml` descriptor**, matched by exact
name, or `pr_scene_sync.cpp` skips it. A skipped robot is invisible in RGB,
depth and segmentation *and* to every other robot's lidar, and the only sign is
one `[INFO] Photorealism: no visual model for entity type` line.

## Odometry

The external estimator uses `<odometry implementation="external" medium="uf"/>`.
The historical medium name also identifies the Fast-LIVO2 socket. Each
robot runs an estimator in its own local frame. The bridge publishes
`odom -> base_link`. Peer Swarm-SLAM supplies corrections as data.
The generated experiment provides sensor mounts to
`deploy/docker/fast_livo2/argos_mounts.py`. Keep the robot profiles and
simulation mounts consistent. Use the reset supervisor for a fresh mission
so all participating processes move to the same epoch.

The ROS bridge converts the ARGoS origin pose to the physical `base_link`:
it rotates the per-platform base-height offset with the full normalized
quaternion and includes the corresponding angular-velocity cross-offset
term in body-frame linear velocity. Ground-truth poses labelled `base_link`
use the same origin conversion. Sensor mounts remain relative to that base;
map consumers must not compensate platform heights by shifting accumulated
clouds or levelling each source to its lowest observed floor.

## Navigation scans on slopes

The physical `<ns>/scan` and `<ns>/proximity_scan` remain available to their
existing consumers. Nav2 instead consumes `<ns>/nav_scan` and
`<ns>/nav_proximity_scan`, produced by the bridge from the same observations.
Their capture-time odometry frames retain XY and yaw but have zero Z, roll
and pitch. Points are first transformed using the full capture attitude and
calibrated sensor mount, then projected into that navigation plane.

The proximity projection retains support-relative obstacle-height filtering.
Nav2's narrow height band therefore operates around the virtual plane, not
absolute odometry altitude: descending below the start elevation no longer
discards valid obstacle returns. These projections do not invent ground in
the lidar's blind region; the planner still requires measured terrain support.

`<ns>/nav_proximity_scan` also carries drop-offs. A return deeper below the
support plane than `max(cliff_min_drop, r * tan(max_slope))`, with `r` its
horizontal distance from `base_link`, becomes an obstacle at the range where
its ray crosses that plane, so the costmap shows the edge rather than
nothing (robot_2 drove off a 5 m ledge in the SubT finals world without
it). `max_slope` is `fleet.cliff_max_slope_deg` in the session config,
default 18 degrees, which keeps the 16-18 degree SubT down-ramps drivable.
Scans without such a return are projected exactly as before.

Two limits follow from the geometry. Only a ray steeper than `max_slope` can
ever qualify, and the `os1_32` profile's steepest ring is 22.5 degrees, so
with 18 degrees only drops deeper than about 1.5 m (Scout Mini), 2.4 m
(Bunker) or 3.3 m (Spot) are detectable; a 5 m ledge is detected on all
three. And MGG plans descents up to its own `max_inclination` (30 degrees),
while the costmap treats ground falling away more steeply than 18 degrees as
a cliff edge, so Nav2 can now block a route down a 20-30 degree slope.

It carries rises too, the cliff rule's mirror. The support-relative band
above hid the first 0.15 m of a bank or a wall's base cove, and it tilts
with the robot, so a track climbing a bank kept the rest of the bank looking
flat (in SubT run 2 a Scout Mini reached 26 degrees of roll on a 0.25 m
bank, and a Bunker 23 degrees on a cove). A return under the band, within
1 m of the footprint, is an obstacle when its height above the nearest
footprint edge's contact, measured along gravity with the capture roll and
pitch, exceeds `max(0.05 m, d * tan(max_slope))`, with `d` its horizontal
distance from that edge. It uses the same `max_slope`. Measured from the
edge in the gravity frame, a 16-18 degree ramp stays unmarked whether the
robot drives up it, down it, or stands across it. A scan without such a
return is projected exactly as before, and the rule only adds obstacles.

The rule is also bounded by the geometry. It sees low terrain only where
the steepest ring reaches it within 1 m of the footprint. On the `os1_32`
profile that holds for the Scout Mini, whose lidar is 0.45 m up. The
Bunker's lidar is at 0.72 m and Spot's at 0.97 m, so those two see a
0.2-0.3 m bank or cove only further out, where the band already marks it.
The band, not the rise rule, still marks an up-ramp seen from level ground
where it rises 0.15 m above the robot's plane. The mark clears once the
robot pitches onto the ramp.

Nav2 follows paths in `<ns>/base_footprint`, the same kind of level frame:
the body's XY and yaw, no Z, roll or pitch. RPP is planar. It transforms each
path pose into its base frame and drops the height, so from the rolled
`base_link` MGG's poses, 0.325 m over a Bunker's base, read as
`sin(roll) x 0.325` to one side: 6 cm on the x = 62 tube's 11 degree cross
slope. At the 0.3 m lookahead of a start from rest, that offset asked for a
turn past the 0.6 rad/s cap, and backing out the body swung 10-15 degrees off
its certified poses (2026-11-23; bench
`swarmdeck_bringup/test/test_nav_reverse_side_slope.py`).

The adapter's tilt guard (`adapters/tilt_guard.py`) fails a route recoverably
past `tilt_limit_deg`: bounded replans, then blocked if movement keeps failing.
Past `tilt_terminal_deg` it stops exploration immediately for the operator:
the session ends `blocked` with the guard's reason and is not begun again
(`ContinuousExploration` begins a fresh local session 5 s after any other
local failure; in `fleet6-integ4-r1` it did so for a Scout Mini standing at
55 degrees, 57 times in 250 s, each session's first path cancelled at the
guard's first look and logged as a trip). A route (Home, Navigate) asked of a
ground robot already standing there is refused at once with the guard's tilt
reason (`LocalPathExecutor.begin`).
The rising-tilt rule (10 degrees within 3 s without moving 0.1 m, recoverable)
is off unless a platform's config sets `tilt_rise_deg`, as the ROS hardware
configs do: a Bunker's tracks pivot over a ramp's crest 14 degrees in 0.2 s,
and the rule fenced the SubT down-ramp off as a tip (2026-10-21 trials). The
guard watches active controller goals only.

Simulation fleet defaults in `adapter_sim.build_bridges` are 25/30 degrees
(recoverable/terminal) for Bunker and Scout Mini, and 35/40 for Spot, whose
ARGoS model has a 30-degree balance cone. Override either with
`fleet.tilt_limit_deg` / `fleet.tilt_terminal_deg`: one number for all platforms,
or a mapping such as `{spot: 35}`. Missing entries keep platform defaults;
an omitted terminal is raised to at least the effective recoverable limit.
An explicitly configured nonzero terminal must be at least the nonzero limit.
Unknown platform keys and values outside finite [0, 90] degrees are startup
errors, even for platforms absent from the fleet. A zero recoverable limit
disables the whole guard; a zero terminal disables only the terminal rule.
Pair validation also covers every platform, not just those present in the fleet:
a scalar `fleet.tilt_terminal_deg: 32` is rejected even for a Bunker-only fleet,
because Spot's default recoverable limit is 35. Use a per-platform terminal
mapping such as `{bunker: 32}` when the override should apply only to Bunker.

On hardware, the shared default terminal remains 30 degrees. Setting only
`tilt_limit_deg` above 30 therefore warns about the inverted pair and falls
back to a terminal equal to the configured limit. Set both thresholds
explicitly to avoid this warning and choose the intended recovery range.

The simulation drives no reverse of its own after a controller failure. A
level stall is reported to MGG, which backs the robot out along its track
([MGG exploration](../operations/mgg-exploration.md), "Not moving as
commanded"); a recoverable tilt failure backs out as a tilt retreat. Tilted
controller failures (including
Nav2 error 104) use bounded replans instead, preserving the original reason.
If a controller failure arrives at or beyond the enabled terminal threshold,
the adapter reports a terminal-tilt failure and logs the original controller
reason, even when that reason normally permits replanning. Terminal tilt and
unknown controller ownership are never downgraded. Level
controller failures retain their existing recovery policy.

## Developing against it

`make up-argos-dev` is the configuration to work against. Measured on a 20-core
laptop with the Intel iGPU:

| Configuration | Real-time factor |
|---|---|
| 4 robots, Ultra-Fusion, unbounded detector | 0.023x |
| 4 robots, Ultra-Fusion, detector capped | 0.089x |
| **3 robots, drift odometry** | **0.694x** |

Two independent savings. Almost all of the cost is per robot (a SLAM Toolbox
instance, a Nav2 stack, an odometry estimator and a set of rendered sensors
each), and `odometry:=drift` takes the external estimator out of the lockstep exchange
entirely, so the `ultrafusion` service is not started at all.

`configs/3robot.yaml` keeps one of every platform rather than dropping a robot
from `4robot.yaml`, which would drop the Spot and leave two Bunkers and a Scout
Mini. The platforms differ in footprint and in mapping-lidar height, and a
fleet of similar robots hides every problem that causes.

**What drift odometry costs.** It dead-reckons ground-truth motion, exactly
unless the scenario sets `simulation.odometry_drift_percent`, and then with a
heading that wanders as a random walk of the stated size (0.2 in the fleet
scenarios: about 0.2 % of the path at 400 m, as a real lidar-inertial
odometry; `docs/operations/known-issues.md` has the measurement). It cannot slip a wheel against an obstacle, lose a scan to geometric
degeneracy, or fail to converge, and those are the failures peer Swarm-SLAM
exists to survive. A map made this way says the pipeline runs; it does not say
the pipeline works. Use `make up-argos` before believing anything about mapping
quality.

Ground truth is on `/<ns>/ground_truth` in both modes, so the two can be scored
against the same reference.

## Exploration and operator goals

`EXPLORE_SECONDS` (600 by default) drives the fleet reactively to bootstrap the
maps, because Nav2 goals issued against an empty map jam robots into walls.
That bootstrap publishes `cmd_vel` directly, so it and Nav2 address the same
topic.

An operator goal wins: `explore.py` watches each robot's `navigate_to_pose`
status and goes silent on that robot's `cmd_vel` for as long as a goal is
accepted or executing. Without that, the robot receives both streams
interleaved and follows neither, which presents as a robot ignoring its planned
path rather than as a conflict.

`--seconds` is wall-clock rather than simulation time, deliberately, because it
bounds how long an operator waits. The consequence under this backend is worth
knowing: at a real-time factor of 0.09 the same ten minutes buys about a
when the bootstrap ends. `EXPLORE_SECONDS=0` skips it entirely.

## Host requirements

One, and it is easy to miss because being short of it fails silently:

```bash
sudo sysctl -w net.core.rmem_max=8388608     # 7 MB DDS buffers, plus headroom
```

`net.core.rmem_max` is a global kernel setting rather than a per-namespace one,
so a container inherits the host's value and cannot raise it. Docker will not
even create a container that asks to. Below roughly 7 MB, Fast DDS quietly
hands out smaller buffers, most lidar revolutions never reassemble, and
the estimator can appear to diverge.

## Verification

```bash
# Sensor frames, end to end, with no estimator and no containers.
make visual-test          # -> /tmp/swarmdeck_visual/fleet_visual_dashboard.png

# The generated experiment against the shared spec tables.
python3 -m pytest swarmdeck_ros/src/swarmdeck_sim/test -q

# Every LaunchDescription, both backends.
make docker-test-launch

# The whole stack.
make up-argos             # or up-argos-dri / up-argos-gpu
docker logs swarmdeck-fast_livo2-1 2>&1 | grep arrivals
```

`make visual-test` is the one that catches the silent failures. A robot with no
glTF descriptor is invisible to its neighbours; a lidar mounted below the deck
reports a ring of obstacles at its own radius and the robot sits still having
"found nowhere to go"; a camera whose frames never arrive publishes black. None
of those raise, none appear in a log, and all three are obvious in a picture.

## Building the fork

The `argos` image builds it, from a pinned commit
(`ARGOS_REF` in `Dockerfile.argos` and `docker-compose.yml`, currently
`90a4c804`: contact-driven ground-robot traction, Spot balance and native smooth stepping, robot-mounted headlights, the
viewer flashlight, a 64 MiB Filament handle arena, the drone's flight limits and arming; changed roll/pitch dynamics with derivative
on measured rate and 50/10 proportional/derivative gains). Bump it deliberately and together with whatever in
`swarmdeck_sim` needs the newer simulator: a floating ref would mean the
simulator changes under the stack with nothing in this repository recording
that it did.

For host development (`make sim`, `make visual-test` against a source tree):

```bash
# Filament SDK, once
curl -LO https://github.com/google/filament/releases/download/v1.72.1/filament-v1.72.1-linux.tgz
mkdir -p ~/filament-sdk && tar xzf filament-v1.72.1-linux.tgz -C ~/filament-sdk

git clone https://github.com/beltrame/argos3 ~/Projects/argos3
cmake -S ~/Projects/argos3/src -B ~/Projects/argos3/build \
      -DCMAKE_BUILD_TYPE=Release -DARGOS_BUILD_JOLT=ON \
      -DFILAMENT_DIR=~/filament-sdk/filament
cmake --build ~/Projects/argos3/build -j && sudo cmake --install ~/Projects/argos3/build

# SwarmDeck's controller and bridge loop function
cmake -S argos -B argos/build -DCMAKE_BUILD_TYPE=Release && cmake --build argos/build -j
```

`-DARGOS_BUILD_JOLT=ON` is not optional: the generated experiment asks for a
`<jolt>` engine and a `<mesh>` collision entity, and both live in that plugin.

