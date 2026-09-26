# Drone Scout Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Add a simulated drone to the SubT fleet as a fast autonomous scout: an ARGoS Jolt drone with the fleet's sensors, flown by EGO-Planner-Swarm on MGG's aerial paths through a thin setpoint bridge, with take-off, landing, a simulated 20-minute battery with automatic return, recharge and relaunch, an operator UI, and a live 4-ground-robot + 1-drone SubT run.

**Architecture:** The body is the IRIDIA `drone` entity of the ARGoS fork under Jolt physics, driven by SwarmDeck's existing controller and bridge loop function through a new flight block on the Unix-socket wire. EGO-Planner-Swarm (a pinned fork of `ros2_version`, with a rolling grid map) runs in its own `drone` container; its `PositionCommand`s pass through a setpoint bridge node to the ARGoS bridge. The adapter adds a `DroneBridge` (a `RobotBridge` subclass) that hands MGG's PCI paths to EGO as waypoint goals and runs the flight-state machine, battery and landing logic from ROS-free modules; MGG gains an exploration region, battery-capped tour costs and a deliberate fleet exit; the dashboard gets a drone card, height-aware markers and "Explore here".

**Tech Stack:** Python 3.12 (rclpy, NumPy, pytest, black 88), ROS 2 Jazzy (FastDDS), C++17 (ARGoS 3 fork with Jolt, EGO-Planner-Swarm, MGGPlanner `ros2`, GoogleTest), CMake/CTest, colcon, Docker Compose, Svelte 5 + TypeScript + three.js (node:test).

**Spec:** `docs/superpowers/specs/2026-09-25-drone-scout-design.md` (the authority; executors read it alongside this plan).

## Global Constraints

- Success on the SubT simulation with **4 ground robots + 1 drone**: the drone explores ahead and its map merges with theirs; it returns home and lands automatically with at least the configured reserve left, recharges, and relaunches; no collisions; tracking error reported at 3 and 5 m/s; planning and trajectory rates healthy.
- Drone limits (profile parameters): **cruise 3 m/s, maximum 5 m/s**, acceleration and yaw-rate limits; preferred height band **0.8–2.5 m** above the ground; **takeoff_height_m 1.2**.
- Sensors: generic `photorealistic_lidar` with a drone profile (**±45° vertical field of view, fewer channels, 10 Hz, mounted under the body**); the fork's drift-injected odometry and IMU (start-relative, same noise model as the ground robots); a front RGB-D camera; the same MOLA mapping and C-SLAM peer as the ground robots.
- Flight system: the drone's `drone_flight_system` actuator (`SetTargetPosition`, `SetTargetYawAngle`, `Arm`, `SetOffboardMode`), the same shape as PX4 offboard. No simulated PX4; the PX4/MAVROS bridge is an interface only.
- Battery (simulation): **20 minutes** of flight; drain = hover rate + a term for speed and climb; no drain when landed and disarmed; `battery.recharge_s` default **300 s** (**0 = instant swap**); `battery.takeoff_min` **40 %**; `battery.auto_relaunch` default **off** (on in the SubT simulation).
- Return rule: needed = route home (MGG global-graph route, at cruise speed) **× 1.3** + landing time + **2 min reserve**; without an MGG route, straight-line distance **× 1.5**; critical level **1 minute** left → land in place with an alert.
- Flight states: `landed` → `taking_off` → `flying` → `returning` → `landing` → `landed`; `emergency_landing` from any flying state; published in the fleet status.
- EGO-Planner: pinned fork of `ros2_version`, Jazzy with PCL, planner packages only (not its simulator); inputs odometry and the lidar cloud in `drone/odom`; output `traj_server` → `quadrotor_msgs/PositionCommand` at about **100 Hz**; rolling map **24 × 24 × 8 m at 0.1 m**, log-odds stored as `float`, only lidar points inside the window fed in.
- DDS: **FastDDS by default**; CycloneDDS for EGO's nodes only if the measured lag requires it, and only on an operator decision.
- License: EGO-Planner-Swarm is **GPL-3.0**; it runs as separate ROS nodes communicating over topics. No SwarmDeck code links against it.
- Stop = hover in place; **never cut the motors** from an operator stop.
- Teleop (operator feedback 2026-09-25): the `drive` command gains an optional `vertical` (m/s, up positive) sent to drones only; ground robots ignore it. The drone flies forward/turn/up/down within its teleop limits, with the ground robots' drive deadman; releasing the controls hovers.
- Lost link (operator ruling 2026-09-25, implemented for the ground robots in SwarmDeck `6e3de8c`, `b956a7e`, `4b7970d`): a lost link stops teleop only. The link watchdog (`AdapterLinkMixin.link_watchdog`), the drive deadman and a dropped server connection (`adapters.session._stop_teleop_on_disconnect` → `bridge.stop_teleop()`) hover a teleoperated drone. Everything autonomous carries on out of contact, exactly as for the ground robots: scouting, flying to a goal, "Explore here", `taking_off`, `returning`, `landing`, `emergency_landing` and every battery-triggered action. A Stop delivered before the link went still holds. `session_state_tick` runs whether or not the server is reachable.
- "Explore here" (operator feedback 2026-09-25) is one goal click with a flag: the drone flies to the point and explores a configured default region around it, then scouts again. No dialog, no drawn box.
- Pins: ARGoS by `ARGOS_REF` (Dockerfile.argos and docker-compose.yml together), MGG by `MGG_REV` (Dockerfile.mgg, Dockerfile.sim, Dockerfile.robot-ros2 together), EGO by `EGO_REV` (Dockerfile.drone). A branch name is never a pin.
- Gates for SwarmDeck tasks: `black --check --diff .` (line length 88), `server/.venv/bin/pytest -q` (root `pytest.ini`: server, adapters, swarmdeck_sim, swarmdeck_bringup), `server/.venv/bin/python -m pytest tests/deployment autonomy/tests -q`, and for UI tasks `cd ui && npm run check && npm test && npm run build`. ARGoS fork tasks: CTest `-R '^jolt_'` green. EGO and MGG C++: colcon on `tuf` in `docker run --rm` with `MAKEFLAGS=-j3` and one colcon worker.
- Run `black` on every Python file a task touches before `black --check --diff .`; the plan's snippets are not pre-formatted to 88 columns.
- Never stage `.claude/`, `uv.lock` or `docs/superpowers/plans/2026-09-22-swarmdeck-reorg.md` in SwarmDeck. Each task stages only the files it lists.
- Out of scope (spec §8): real drone hardware integration, multi-drone swarm behaviour beyond EGO-Planner-Swarm, changes to ground-robot planning.

## Review Focus

These five inputs are implied by the spec but no requirement names them; each has a test in the task that owns the code.

1. **The operator link drops while the drone is in the air.** The adapter's link watchdog and a dropped server connection stop teleop only (`AdapterLinkMixin._stop_teleop`, which calls `drive(0, 0)`; on a ground robot that stops the wheels). A teleoperated drone must hover where it is, stay armed and keep its flight state; and (operator ruling) a lost link must never stop scouting, cancel a route to a goal, a take-off, a return or a landing, nor stop a low-battery return from starting. Tests: `test_link_loss_keeps_scouting_and_flying_its_route`, `test_link_loss_during_teleop_hovers`, `test_link_loss_while_returning_keeps_flying_home_and_lands`, `test_a_low_battery_goes_home_even_with_the_link_lost` (Task 15).
2. **A goal deep in a pit or high on a ledge, beyond EGO's rolling window.** Outside the 8 m-high window EGO treats space as occupied, so a single 10 m-deep goal would never plan. The waypoint split keeps every EGO goal within reach of the window vertically and horizontally. Test: `test_deep_descent_is_split_within_the_rolling_window` (Task 13).
3. **A non-finite or wildly jumping `PositionCommand` from EGO.** The setpoint bridge drops non-finite commands and keeps holding the last good setpoint rather than forwarding NaN to the simulator. Test: `test_non_finite_ego_commands_are_dropped_and_hold_continues` (Task 7).
4. **No MGG route home (planner unavailable or the graph not linked yet) while far away.** The return budget falls back to straight-line × 1.5 instead of treating the unknown route as zero. Test: `test_unknown_route_uses_the_straight_line_fallback` (Task 12).
5. **Repeated or overlapping flight commands** (Takeoff pressed twice, Land during take-off, Takeoff while recharging, a goal while landed). Each is answered from the state rules with a reason, never by re-arming or restarting a sequence. Tests: `test_takeoff_twice_is_refused_without_rearming`, `test_land_during_takeoff_lands`, `test_takeoff_while_recharging_is_refused`, `test_goal_while_landed_is_refused_with_take_off_first` (Tasks 14 and 15).

---

## Repositories, branches and hosts

| Repo | Path | Branch | Pinned by |
|---|---|---|---|
| SwarmDeck | `~/Projects/swarmdeck` | `planning-refactor` | — |
| ARGoS fork | worktree `~/Projects/swarmdeck-lanes/argos-drone` of `~/Projects/argos3` (`git@github.com:beltrame/argos3.git`) | `drone-scout`, created from `wall-traction` at `9e2826f0` (the current `ARGOS_REF`) | `ARGOS_REF` in `deploy/docker/Dockerfile.argos` and `deploy/compose/docker-compose.yml` |
| EGO-Planner-Swarm fork | `~/Projects/ego-planner-swarm`, GitHub **`MISTLab/ego-planner-swarm`** (`git@github.com:MISTLab/ego-planner-swarm.git`; an existing fork of `https://github.com/ZJU-FAST-Lab/ego-planner-swarm`) | `swarmdeck`, created from upstream `ros2_version` at `23a8d5a191711dd65633df689bd00f55d4dea8f9` | `EGO_REPO` / `EGO_REV` (full SHA) in `deploy/docker/Dockerfile.drone` |
| MGGPlanner | lane worktree `~/Projects/swarmdeck-lanes/mgg-drone` of `~/Projects/MGGPlanner` | `drone-hooks`, created from `ros2` **after** the tour/auction plan (`ros2/docs/plans/2026-09-25-tour-exploration.md`) has landed on `ros2` | `MGG_REV` |

- **tuf** (`ssh tuf`, 20 cores, RTX 4070) is the build and measurement host. Its SwarmDeck checkout `~/swarmdeck-ws/swarmdeck` follows `planning-refactor` and accepts `git push tuf planning-refactor` (it refuses if tuf has local edits to tracked files). The SubT assets live in `~/swarmdeck-ws/argos3`. Every live number in this plan is measured on tuf with the simulation at real-time factor ≥ 0.95 (EGO runs on the wall clock; below real time its trajectory runs ahead of the simulated drone).
- The workstation runs the SwarmDeck Python/UI gates and the ARGoS fork's CTest.
- The `tuf-run` script for colcon (EGO in Tasks 2, 9, 10; MGG in Tasks 16–18) is defined in Task 2 and reused.

## File map

SwarmDeck, created:

| File | Responsibility |
|---|---|
| `deploy/docker/Dockerfile.drone` | Jazzy + PCL image building EGO at `EGO_REV`; runs EGO and the setpoint bridge |
| `deploy/drone/drone.launch.py` | Per-drone EGO planner, `traj_server` and setpoint bridge, from the session config |
| `deploy/drone/ego_dds_probe.py` | Stand-alone EGO rate/latency probe (synthetic odometry and cloud) |
| `swarmdeck_ros/src/swarmdeck_sim/nodes/drone_setpoint.py` | ROS-free setpoint relay: source selection, lead, timeout hold |
| `swarmdeck_ros/src/swarmdeck_sim/nodes/drone_setpoint_bridge.py` | ROS node around `SetpointRelay` |
| `swarmdeck_ros/src/swarmdeck_sim/nodes/drone_flight_check.py` | Scripted takeoff/hover/line/wall/land check with a JSON report |
| `adapters/drone_config.py` | `BatteryConfig`, `DroneConfig` from the session config |
| `adapters/flight_state.py` | Flight states, allowed transitions, take-off conditions |
| `adapters/drone_battery.py` | Simulated battery, drain, recharge, return budget |
| `adapters/ego_route.py` | MGG path → EGO waypoints; EGO progress and failure |
| `adapters/landing_ground.py` | Ground patch map from the lidar; landing and take-off checks |
| `adapters/flight_supervisor.py` | Flight orchestration: take-off, landing, return, recharge, alerts |
| `adapters/drone_teleop.py` | Teleop velocity → moving position setpoint, within limits |
| `adapters/adapter_sim/drone_bridge.py` | `DroneBridge(RobotBridge)`: the ROS glue |
| `configs/1drone_subt.yaml`, `configs/5robot_subt_drone.yaml` | Drone-only check scenario; the 4 ground + 1 drone scenario |
| `scripts/drone_run_report.py` | Live-run success criteria from recorded telemetry |
| `docs/operations/drone-scout.md` | How to run, pins, and every measurement of this plan |
| `ui/src/lib/components/fleet/flightStatus.ts`, `ui/src/lib/components/map3d/droneMarker.ts` | Pure UI helpers (tested) |

ARGoS fork, created: `src/testing/jolt/drone_mesh/*`, `src/testing/jolt/drone_arm/*`, `src/testing/jolt/drone_fast/*`. Modified: the drone flight-system entity, default actuator, drone entity and Jolt drone model.

EGO fork, created: `src/planner/plan_env/include/plan_env/rolling_window.h`, `src/planner/plan_env/test/test_rolling_window.cpp`, `src/planner/plan_env/test/test_grid_map_rolling.cpp`. Modified: `grid_map.h/.cpp`, `plan_env/CMakeLists.txt`/`package.xml`, `ego_replan_fsm.h/.cpp`, `plan_manage/CMakeLists.txt`/`package.xml`.

MGG, created: `mgg_msgs/srv/PlannerSetExplorationRegion.srv`. Modified: `mgg_core` gain and tour costs, `mgg_msgs/msg/TourBid.msg`, the fleet types/auction/coordinator, `mgg_ros` planner node.

## Task list

| # | Repo | Delivery step | Task |
|---|---|---|---|
| 1 | ARGoS fork | de-risk (a) | Jolt drone against mesh walls and floors (corridor + SubT). **Stop gate** |
| 2 | SwarmDeck + EGO | de-risk (b) | EGO `ros2_version` builds on Jazzy in `Dockerfile.drone`; branch `swarmdeck` created in the MISTLab fork and pinned. **Stop gate** |
| 3 | SwarmDeck | de-risk (c) | EGO launch and FastDDS probe; measure on tuf. **Operator decision gate** |
| 4 | ARGoS fork | 1 | Configurable flight limits and arming in the Jolt drone |
| 5 | SwarmDeck | 1 | `drone` profile, drone lidar, ARGoS session, launch and MGG aerial wiring |
| 6 | SwarmDeck | 1 | Flight block on the ARGoS wire, bridge-node flight topics, `ARGOS_REF` bump |
| 7 | SwarmDeck | 1 | Setpoint bridge and the `drone` Compose service |
| 8 | SwarmDeck | 1 | Scripted flight check in SubT (takeoff, hover, 3 and 5 m/s, wall crash, land, rates) |
| 9 | EGO fork | 2 | SwarmDeck interface: namespaced 3D goal, cancel, FSM state topic |
| 10 | EGO fork + SwarmDeck | 2 | Rolling grid map; pin; launch parameters |
| 11 | SwarmDeck | 2 | EGO flies the drone in SubT; final FastDDS measurement |
| 12 | SwarmDeck | 3 | Drone config, flight states, battery and return budget (ROS-free) |
| 13 | SwarmDeck | 3 | MGG path → EGO waypoints, EGO progress, landing ground (ROS-free) |
| 14 | SwarmDeck | 3 | Flight supervisor and teleop setpoint (ROS-free) |
| 15 | SwarmDeck | 3 | `DroneBridge`, `flight_command` protocol, drone teleop (vertical drive), server relay and alerts |
| 16 | MGG | 4 (after tour/auction) | Exploration region: gain region and `set_exploration_region` |
| 17 | MGG | 4 (after tour/auction) | Battery reach caps tour costs and bids; bids carry speed |
| 18 | MGG | 4 (after tour/auction) | Leaving and rejoining the auction |
| 19 | SwarmDeck | 4 (after 16–18) | Adapter hook-up: reach, leave/rejoin, explore region; `MGG_REV` bump |
| 20 | SwarmDeck | 5 | Server: drone goals in 3D, explore-region goals |
| 21 | SwarmDeck | 5 | UI: drone card, flight actions, Move up / Move down, types |
| 22 | SwarmDeck | 5 | UI: height-aware drone marker, drone goals and "Explore here" (one click) |
| 23 | SwarmDeck | 6 | 5-robot SubT scenario, fifth peer, live run and report |

---

## Phase A — de-risk first

### Task 1: The Jolt drone against mesh walls and floors (de-risk a)

**Repo:** ARGoS fork, branch `drone-scout` (new, from `wall-traction` at `9e2826f0`).

**Files:**
- Create: `src/testing/jolt/drone_mesh/CMakeLists.txt`
- Create: `src/testing/jolt/drone_mesh/controller.h`, `src/testing/jolt/drone_mesh/controller.cpp`
- Create: `src/testing/jolt/drone_mesh/loop_functions.h`, `src/testing/jolt/drone_mesh/loop_functions.cpp`
- Create: `src/testing/jolt/drone_mesh/corridor.argos.in`, `src/testing/jolt/drone_mesh/subt.argos.in`
- Modify: `src/testing/jolt/CMakeLists.txt` (add the directory after `mesh`)

**Interfaces:**
- Consumes: `CCI_DroneFlightSystemActuator::SetTargetPosition` (home frame), `CDroneEntity::GetEmbodiedEntity()`, `CEmbodiedEntity::IsCollidingWithSomething()` (Jolt: contact with any body that has user data, which includes `<mesh>` bodies), the mesh suite's generated `corridor.glb` (walls at y = ±2, floor z = 0 for x < 10, a landing at z = 2.5 for x in [20, 30], ceiling z = 6), the SubT collision mesh (hangar walls at y = ±5.5, gate at x = −10.5, tunnel floor z = 0 from x = −10.5 to 15).
- Produces: controller `drone_mesh_controller` (param `waypoints="tick:x,y,z;..."`, home-frame targets), loop functions `drone_mesh_loop_functions` (attributes `drone`, `wall_from`, `wall_to`, `wall_limit_y`, `wall_reach_y`, `min_z`, `end_tick`, `expect_final`, `final_tolerance`), CTest `jolt_drone_mesh_corridor` and, when the SubT asset exists, `jolt_drone_mesh_subt` (label `subt`). Task 4 adds a 5 m/s case to this directory.

- [ ] **Step 1: Create the worktree and a baseline build**

```bash
cd ~/Projects/argos3
git fetch origin
git worktree add ~/Projects/swarmdeck-lanes/argos-drone -b drone-scout 9e2826f0
cd ~/Projects/swarmdeck-lanes/argos-drone
cmake -S src -B build -DCMAKE_BUILD_TYPE=Release -DARGOS_BUILD_JOLT=ON \
  -DARGOS_DOCUMENTATION=OFF -DFILAMENT_DIR=$HOME/Projects/filament-sdk/filament
cmake --build build -j8
ctest --test-dir build -R '^jolt_drone' --output-on-failure
```

Expected: `jolt_drone_fly`, `jolt_drone_imu`, `jolt_drone_odometry` pass. If the configure step cannot find Filament, copy the Filament flags from `~/Projects/argos3/build/CMakeCache.txt` (`FILAMENT_DIR`, `FILAMENT_LIBCXX_DIR`); the drone tests do not use photorealism, but the tree is configured the same way as the image.

- [ ] **Step 2: Write the controller**

Create `src/testing/jolt/drone_mesh/controller.h`:

```cpp
#ifndef JOLT_DRONE_MESH_CONTROLLER_H
#define JOLT_DRONE_MESH_CONTROLLER_H

#include <argos3/core/control_interface/ci_controller.h>
#include <argos3/core/utility/math/vector3.h>

#include <vector>

namespace argos {
   class CCI_DroneFlightSystemActuator;
}

using namespace argos;

/**
 * Flies a schedule of home-frame targets: from each waypoint's tick on,
 * the drone is sent to that waypoint's position.
 */
class CDroneMeshController : public CCI_Controller {

public:

   virtual void Init(TConfigurationNode& t_tree);
   virtual void ControlStep();
   virtual void Reset();

private:

   struct SWaypoint {
      UInt32 Tick;
      CVector3 Target;
   };

   std::vector<SWaypoint> m_vecWaypoints;
   CCI_DroneFlightSystemActuator* m_pcFlight = nullptr;
   UInt32 m_unTick = 0;

};

#endif
```

Create `src/testing/jolt/drone_mesh/controller.cpp`:

```cpp
#include "controller.h"

#include <argos3/plugins/robots/drone/control_interface/ci_drone_flight_system_actuator.h>

#include <sstream>

/****************************************/
/****************************************/

void CDroneMeshController::Init(TConfigurationNode& t_tree) {
   m_pcFlight = GetActuator<CCI_DroneFlightSystemActuator>("drone_flight_system");
   std::string strSchedule;
   GetNodeAttribute(t_tree, "waypoints", strSchedule);
   std::stringstream cSchedule(strSchedule);
   std::string strItem;
   while(std::getline(cSchedule, strItem, ';')) {
      if(strItem.empty()) continue;
      size_t unColon = strItem.find(':');
      if(unColon == std::string::npos) {
         THROW_ARGOSEXCEPTION("waypoint \"" << strItem << "\" is not tick:x,y,z");
      }
      SWaypoint sWaypoint;
      sWaypoint.Tick = FromString<UInt32>(strItem.substr(0, unColon));
      std::istringstream cTarget(strItem.substr(unColon + 1));
      cTarget >> sWaypoint.Target;
      m_vecWaypoints.push_back(sWaypoint);
   }
   if(m_vecWaypoints.empty()) {
      THROW_ARGOSEXCEPTION("drone_mesh_controller needs at least one waypoint");
   }
   Reset();
}

/****************************************/
/****************************************/

void CDroneMeshController::ControlStep() {
   CVector3 cTarget = m_vecWaypoints.front().Target;
   for(const SWaypoint& sWaypoint : m_vecWaypoints) {
      if(sWaypoint.Tick <= m_unTick) cTarget = sWaypoint.Target;
   }
   m_pcFlight->SetTargetPosition(cTarget);
   ++m_unTick;
}

/****************************************/
/****************************************/

void CDroneMeshController::Reset() {
   m_unTick = 0;
   m_pcFlight->SetTargetPosition(m_vecWaypoints.front().Target);
}

/****************************************/
/****************************************/

REGISTER_CONTROLLER(CDroneMeshController, "drone_mesh_controller");
```

- [ ] **Step 3: Write the loop functions**

Create `src/testing/jolt/drone_mesh/loop_functions.h`:

```cpp
#ifndef JOLT_DRONE_MESH_LOOP_FUNCTIONS_H
#define JOLT_DRONE_MESH_LOOP_FUNCTIONS_H

#include <argos3/core/simulator/loop_functions.h>
#include <argos3/core/utility/math/vector3.h>

namespace argos {
   class CDroneEntity;
}

using namespace argos;

/**
 * The drone against static mesh geometry, no floor plugin:
 * - it never sinks below `min_z` (the mesh floor carries it);
 * - between `wall_from` and `wall_to` it is sent through a wall: it must
 *   touch it (collision reported), come within `wall_reach_y` of it, and
 *   never pass `wall_limit_y`;
 * - at `end_tick` it rests upright at `expect_final` (world frame).
 */
class CDroneMeshLoopFunctions : public CLoopFunctions {

public:

   virtual void Init(TConfigurationNode& t_tree);
   virtual void PostStep();
   virtual bool IsExperimentFinished();

private:

   CDroneEntity* m_pcDrone = nullptr;
   UInt32 m_unWallFrom = 0;
   UInt32 m_unWallTo = 0;
   Real m_fWallLimitY = 0.0;
   Real m_fWallReachY = 0.0;
   Real m_fMinZ = 0.0;
   UInt32 m_unEndTick = 0;
   CVector3 m_cExpectFinal;
   Real m_fFinalTolerance = 0.15;
   bool m_bCollided = false;
   Real m_fMaxWallY = -1e9;

};

#endif
```

Create `src/testing/jolt/drone_mesh/loop_functions.cpp`:

```cpp
#include "loop_functions.h"

#include <argos3/core/simulator/simulator.h>
#include <argos3/core/simulator/space/space.h>
#include <argos3/core/simulator/entity/embodied_entity.h>
#include <argos3/plugins/robots/drone/simulator/drone_entity.h>

#include <cmath>
#include <iostream>

/****************************************/
/****************************************/

void CDroneMeshLoopFunctions::Init(TConfigurationNode& t_tree) {
   std::string strDrone = "drone";
   GetNodeAttributeOrDefault(t_tree, "drone", strDrone, strDrone);
   m_pcDrone = &dynamic_cast<CDroneEntity&>(GetSpace().GetEntity(strDrone));
   GetNodeAttribute(t_tree, "wall_from", m_unWallFrom);
   GetNodeAttribute(t_tree, "wall_to", m_unWallTo);
   GetNodeAttribute(t_tree, "wall_limit_y", m_fWallLimitY);
   GetNodeAttribute(t_tree, "wall_reach_y", m_fWallReachY);
   GetNodeAttribute(t_tree, "min_z", m_fMinZ);
   GetNodeAttribute(t_tree, "end_tick", m_unEndTick);
   GetNodeAttribute(t_tree, "expect_final", m_cExpectFinal);
   GetNodeAttributeOrDefault(t_tree, "final_tolerance", m_fFinalTolerance, m_fFinalTolerance);
}

/****************************************/
/****************************************/

void CDroneMeshLoopFunctions::PostStep() {
   UInt32 unTick = GetSpace().GetSimulationClock();
   CEmbodiedEntity& cBody = m_pcDrone->GetEmbodiedEntity();
   const CVector3& cPosition = cBody.GetOriginAnchor().Position;
   if(cPosition.GetZ() < m_fMinZ) {
      THROW_ARGOSEXCEPTION("Drone sank to z = " << cPosition.GetZ() << " at tick "
                           << unTick << "; the mesh floor did not carry it");
   }
   if(unTick >= m_unWallFrom && unTick < m_unWallTo) {
      m_fMaxWallY = std::max(m_fMaxWallY, cPosition.GetY());
      if(cBody.IsCollidingWithSomething()) m_bCollided = true;
   }
   if(unTick == m_unWallTo) {
      std::cout << "[drone_mesh] wall: max y " << m_fMaxWallY
                << ", collided " << m_bCollided << std::endl;
      if(!m_bCollided) {
         THROW_ARGOSEXCEPTION("Drone was sent through the wall but no collision was reported");
      }
      if(m_fMaxWallY > m_fWallLimitY) {
         THROW_ARGOSEXCEPTION("Drone reached y = " << m_fMaxWallY
                              << ", past the wall limit " << m_fWallLimitY);
      }
      if(m_fMaxWallY < m_fWallReachY) {
         THROW_ARGOSEXCEPTION("Drone stopped at y = " << m_fMaxWallY
                              << ", short of the wall (expected at least "
                              << m_fWallReachY << ")");
      }
   }
}

/****************************************/
/****************************************/

bool CDroneMeshLoopFunctions::IsExperimentFinished() {
   if(GetSpace().GetSimulationClock() < m_unEndTick) return false;
   const SAnchor& sOrigin = m_pcDrone->GetEmbodiedEntity().GetOriginAnchor();
   CRadians cYaw, cPitch, cRoll;
   sOrigin.Orientation.ToEulerAngles(cYaw, cPitch, cRoll);
   std::cout << "[drone_mesh] final " << sOrigin.Position << " roll "
             << cRoll.GetValue() << " pitch " << cPitch.GetValue() << std::endl;
   CVector3 cError = sOrigin.Position - m_cExpectFinal;
   if(std::hypot(cError.GetX(), cError.GetY()) > m_fFinalTolerance ||
      std::fabs(cError.GetZ()) > m_fFinalTolerance) {
      THROW_ARGOSEXCEPTION("Drone ended at " << sOrigin.Position << ", expected ~"
                           << m_cExpectFinal << " +/- " << m_fFinalTolerance);
   }
   if(std::fabs(cRoll.GetValue()) > 0.2 || std::fabs(cPitch.GetValue()) > 0.2) {
      THROW_ARGOSEXCEPTION("Drone ended tilted (roll " << cRoll.GetValue()
                           << ", pitch " << cPitch.GetValue() << ")");
   }
   return true;
}

/****************************************/
/****************************************/

REGISTER_LOOP_FUNCTIONS(CDroneMeshLoopFunctions, "drone_mesh_loop_functions");
```

- [ ] **Step 4: Write the two experiments**

Create `src/testing/jolt/drone_mesh/corridor.argos.in`. The drone takes off from the corridor's mesh floor (no floor plugin), is sent through the wall at y = +2, comes back, climbs over the ramp and lands on the landing at z = 2.5. At the default 1 m/s XY limit the wall is reached near tick 500 and the landing near tick 3750.

```xml
<?xml version="1.0" ?>
<!--
  The drone and a static mesh, with no floor plugin: the corridor's own floor
  carries it on take-off, its wall at y = +2 stops it (one arm length short,
  0.22 m), and it lands on the landing at z = 2.5.
-->
<argos-configuration>

  <framework>
    <system threads="0" />
    <experiment length="0" ticks_per_second="100" random_seed="7" />
  </framework>

  <controllers>
    <drone_mesh_controller id="dmc"
                           library="@CMAKE_CURRENT_BINARY_DIR@/libdrone_mesh_jolt_controller">
      <actuators>
        <drone_flight_system implementation="default" />
      </actuators>
      <sensors />
      <params waypoints="0:0,0,1;300:0,4,1;900:0,0,1;1300:24,0,3.5;4000:24,0,2.2" />
    </drone_mesh_controller>
  </controllers>

  <loop_functions library="@CMAKE_CURRENT_BINARY_DIR@/libdrone_mesh_jolt_loop_functions"
                  label="drone_mesh_loop_functions"
                  drone="drone"
                  wall_from="300" wall_to="900"
                  wall_limit_y="1.83" wall_reach_y="1.6"
                  min_z="-0.05" end_tick="5000"
                  expect_final="24,0,2.5" final_tolerance="0.15" />

  <arena size="60,20,14" center="10,0,6">
    <mesh id="world" file="@DRONE_MESH_CORRIDOR@" />
    <drone id="drone">
      <body position="0,0,0.01" orientation="0,0,0" />
      <controller config="dmc" />
    </drone>
  </arena>

  <physics_engines>
    <jolt id="jolt" iterations="10" threads="1">
      <gravity g="9.81" />
    </jolt>
  </physics_engines>

  <media />

</argos-configuration>
```

Create `src/testing/jolt/drone_mesh/subt.argos.in`. The same checks in the real SubT Finals collision mesh, at the SwarmDeck transform (`y_up="false"`, `orientation="0,0,90"`). The drone starts in the hangar at (−14.5, 0), is sent through the hangar wall at y = +5.5, returns, flies through the 3.3 m gate into the tunnel and lands at world (0, 0) on the tunnel floor (z = 0). Home frame = spawn, so the tunnel landing is home-frame (14.5, 0).

```xml
<?xml version="1.0" ?>
<!--
  The drone in the SubT Finals collision mesh, at the transform SwarmDeck's
  make_argos_session.py writes. A crash into the hangar wall must be stopped
  and reported, and the gate and tunnel must let it through and carry it.
-->
<argos-configuration>

  <framework>
    <system threads="0" />
    <experiment length="0" ticks_per_second="100" random_seed="7" />
  </framework>

  <controllers>
    <drone_mesh_controller id="dmc"
                           library="@CMAKE_CURRENT_BINARY_DIR@/libdrone_mesh_jolt_controller">
      <actuators>
        <drone_flight_system implementation="default" />
      </actuators>
      <sensors />
      <params waypoints="0:0,0,1.2;300:0,8,1.2;1200:0,0,1.2;1800:14.5,0,1.2;3800:14.5,0,-0.3" />
    </drone_mesh_controller>
  </controllers>

  <loop_functions library="@CMAKE_CURRENT_BINARY_DIR@/libdrone_mesh_jolt_loop_functions"
                  label="drone_mesh_loop_functions"
                  drone="drone"
                  wall_from="300" wall_to="1200"
                  wall_limit_y="5.5" wall_reach_y="4.5"
                  min_z="-0.2" end_tick="4400"
                  expect_final="0,0,0" final_tolerance="0.3" />

  <arena size="453.5,213.5,36.5" center="191.9,10,-1.7">
    <mesh id="world_mesh" y_up="false" file="@ARGOS_SUBT_COLLISION_GLB@"
          position="0,0,0" orientation="0,0,90" scale="1.0" />
    <drone id="drone">
      <body position="-14.5,0,0.0" orientation="0,0,0" />
      <controller config="dmc" />
    </drone>
  </arena>

  <physics_engines>
    <jolt id="jolt" iterations="10" threads="1">
      <gravity g="9.81" />
    </jolt>
  </physics_engines>

  <media />

</argos-configuration>
```

- [ ] **Step 5: Register the tests**

Create `src/testing/jolt/drone_mesh/CMakeLists.txt`:

```cmake
# The drone against static mesh geometry. The corridor is the mesh suite's
# generated asset; the SubT case runs only where its collision mesh exists.
add_library(drone_mesh_jolt_controller MODULE
  controller.h
  controller.cpp)
target_link_libraries(drone_mesh_jolt_controller
  argos3core_${ARGOS_BUILD_FOR}
  argos3plugin_${ARGOS_BUILD_FOR}_drone)
add_library(drone_mesh_jolt_loop_functions MODULE
  loop_functions.h
  loop_functions.cpp)
target_link_libraries(drone_mesh_jolt_loop_functions
  argos3core_${ARGOS_BUILD_FOR}
  argos3plugin_${ARGOS_BUILD_FOR}_entities
  argos3plugin_${ARGOS_BUILD_FOR}_drone)

if(TARGET mesh_jolt_assets)
  set(DRONE_MESH_CORRIDOR ${CMAKE_BINARY_DIR}/testing/jolt/mesh/corridor.glb)
  add_dependencies(drone_mesh_jolt_loop_functions mesh_jolt_assets)
  configure_file(
    ${CMAKE_CURRENT_SOURCE_DIR}/corridor.argos.in
    ${CMAKE_CURRENT_BINARY_DIR}/corridor.argos)
  add_test(
    NAME jolt_drone_mesh_corridor
    WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}
    COMMAND ${CMAKE_BINARY_DIR}/core/argos3 -zc corridor.argos)
  set_tests_properties(jolt_drone_mesh_corridor
    PROPERTIES ENVIRONMENT "ARGOS_PLUGIN_PATH=${ARGOS_PLUGIN_PATH}")
endif()

set(ARGOS_SUBT_COLLISION_GLB
  "${CMAKE_SOURCE_DIR}/plugins/simulator/photorealism/environments/finals_prize_round_world_01/finals_prize_round_world_01.collision.glb"
  CACHE FILEPATH "SubT Finals collision mesh for jolt_drone_mesh_subt")
if(EXISTS "${ARGOS_SUBT_COLLISION_GLB}")
  configure_file(
    ${CMAKE_CURRENT_SOURCE_DIR}/subt.argos.in
    ${CMAKE_CURRENT_BINARY_DIR}/subt.argos)
  add_test(
    NAME jolt_drone_mesh_subt
    WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}
    COMMAND ${CMAKE_BINARY_DIR}/core/argos3 -zc subt.argos)
  set_tests_properties(jolt_drone_mesh_subt
    PROPERTIES LABELS "subt" ENVIRONMENT "ARGOS_PLUGIN_PATH=${ARGOS_PLUGIN_PATH}")
endif()
```

In `src/testing/jolt/CMakeLists.txt`, add after `add_subdirectory(mesh)` (it must follow `mesh`, whose `mesh_jolt_assets` target it checks at configure time):

```cmake
add_subdirectory(drone_mesh)
```

- [ ] **Step 6: Run the tests**

The SubT asset is local at `src/plugins/simulator/photorealism/environments/finals_prize_round_world_01/` of `~/Projects/argos3`; point the worktree at it:

```bash
cd ~/Projects/swarmdeck-lanes/argos-drone
cmake -S src -B build -DARGOS_SUBT_COLLISION_GLB=$HOME/Projects/argos3/src/plugins/simulator/photorealism/environments/finals_prize_round_world_01/finals_prize_round_world_01.collision.glb
cmake --build build -j8
ctest --test-dir build -R '^jolt_drone_mesh' -V 2>&1 | grep -E 'drone_mesh\]|Passed|Failed|Test #'
```

Expected: both tests pass; the `[drone_mesh] wall:` line shows `collided 1` and a max y between the reach and the limit; `[drone_mesh] final` is near (24, 0, 2.5) and (0, 0, 0).

- [ ] **Step 7: STOP gate (a)**

If either test fails for a physical reason (no collision reported, the drone passes the wall, it sinks through a mesh floor, or it cannot rest level on the mesh), **stop here and report** to the supervisor with the `[drone_mesh]` lines and the ARGoS exception text (`contact_supervisor`, reason `need_decision`). The rest of the plan assumes the Jolt drone collides with the SubT mesh. A failure in the test harness itself (a typo, a wrong path) is fixed here, not reported.

- [ ] **Step 8: Run the Jolt gate and commit**

```bash
ctest --test-dir build -R '^jolt_' -LE characterization --output-on-failure
git add src/testing/jolt/CMakeLists.txt src/testing/jolt/drone_mesh
git commit -m "Test the Jolt drone against mesh walls and floors, in a corridor and in SubT"
```

---

### Task 2: EGO-Planner `ros2_version` builds on Jazzy (de-risk b)

**Repo:** SwarmDeck `planning-refactor`; EGO fork (`MISTLab/ego-planner-swarm`, branch `swarmdeck`) once the build is known to work.

**Files:**
- Create: `deploy/docker/Dockerfile.drone`
- Create: `tests/deployment/test_drone_image.py`
- Create: `docs/operations/drone-scout.md`

**Interfaces:**
- Consumes: `ros:jazzy-perception` (PCL, cv_bridge, pcl_conversions, message_filters), `deploy/docker/use-ros-snapshot.sh` (the apt snapshot every SwarmDeck ROS image uses).
- Produces: Docker targets `deps` (build environment, tagged `swarmdeck-drone-deps:jazzy`, reused by the colcon runs of Tasks 9 and 10) and the final image `swarmdeck-drone:local` with EGO installed in `/opt/ego/install`; build args `EGO_REPO`, `EGO_REV`; the tuf script `/tmp/ego-fork/tuf-run.sh` used in Tasks 9 and 10; a local clone of the existing fork `MISTLab/ego-planner-swarm` at `~/Projects/ego-planner-swarm` and its new branch `swarmdeck`.

- [ ] **Step 1: Write the failing image test**

Create `tests/deployment/test_drone_image.py`:

```python
"""The drone image builds EGO-Planner from a pinned revision only."""

from pathlib import Path
import re

DOCKERFILE = Path(__file__).parents[2] / "deploy/docker/Dockerfile.drone"


def args(text):
    return dict(re.findall(r"^ARG (\w+)=(\S+)$", text, re.MULTILINE))


def test_ego_is_pinned_to_a_full_commit():
    pinned = args(DOCKERFILE.read_text())
    assert re.fullmatch(r"[0-9a-f]{40}", pinned["EGO_REV"])
    assert pinned["EGO_REPO"].startswith("https://github.com/")


def test_only_the_planner_packages_are_built():
    text = DOCKERFILE.read_text()
    assert "--packages-up-to ego_planner" in text
    # Its simulator is not ours to run.
    assert "so3_quadrotor_simulator" not in text
    assert "MAKEFLAGS=-j3" in text


def test_the_build_environment_is_a_named_stage():
    assert re.search(r"^FROM ros:jazzy-perception AS deps$", DOCKERFILE.read_text(), re.M)
```

- [ ] **Step 2: Run it to see it fail**

Run: `server/.venv/bin/python -m pytest tests/deployment/test_drone_image.py -q`
Expected: FAIL with `FileNotFoundError` for `Dockerfile.drone`.

- [ ] **Step 3: Write the Dockerfile**

Create `deploy/docker/Dockerfile.drone`:

```dockerfile
# SwarmDeck drone image: EGO-Planner-Swarm (planner packages only) on ROS 2
# Jazzy, plus the setpoint bridge that hands its PositionCommand to the ARGoS
# drone. EGO-Planner-Swarm is GPL-3.0; it runs here as separate ROS nodes that
# talk to SwarmDeck over topics, and no SwarmDeck code links against it.

# ------------------------------------------------------------ build environment
FROM ros:jazzy-perception AS deps
SHELL ["/bin/bash", "-c"]
COPY deploy/docker/use-ros-snapshot.sh deploy/docker/ros-snapshot-key.asc /tmp/
RUN bash /tmp/use-ros-snapshot.sh
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential git python3-colcon-common-extensions \
      libeigen3-dev libpcl-dev \
      ros-jazzy-pcl-conversions ros-jazzy-cv-bridge ros-jazzy-message-filters \
      ros-jazzy-ament-cmake-gtest \
    && rm -rf /var/lib/apt/lists/*

# ----------------------------------------------------------------- EGO build
FROM deps AS build
# Pinned: our fork of ros2_version (docs/operations/drone-scout.md). A branch
# name here would let the planner change under the stack unrecorded.
ARG EGO_REPO=https://github.com/ZJU-FAST-Lab/ego-planner-swarm.git
ARG EGO_REV=23a8d5a191711dd65633df689bd00f55d4dea8f9
RUN git clone "${EGO_REPO}" /opt/ego \
    && git -C /opt/ego checkout "${EGO_REV}"
WORKDIR /opt/ego
# ego_planner pulls in plan_env, path_searching, bspline_opt, traj_utils and
# quadrotor_msgs (uav_simulator/Utils); nothing of the upstream simulator.
RUN source /opt/ros/jazzy/setup.bash \
    && MAKEFLAGS=-j3 colcon build --parallel-workers 1 \
         --packages-up-to ego_planner \
         --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF

# ----------------------------------------------------------------- runtime
FROM deps
COPY --from=build /opt/ego/install /opt/ego/install
WORKDIR /app
CMD ["bash", "-lc", "source /opt/ros/jazzy/setup.bash && source /opt/ego/install/setup.bash && exec sleep infinity"]
```

The first build uses upstream at `23a8d5a` (the operator's fork does not exist yet); Step 7 switches `EGO_REPO` to the fork.

- [ ] **Step 4: Run the test**

Run: `server/.venv/bin/python -m pytest tests/deployment/test_drone_image.py -q`
Expected: 3 passed.

- [ ] **Step 5: Build on tuf**

```bash
git add deploy/docker/Dockerfile.drone tests/deployment/test_drone_image.py
git commit -m "Build EGO-Planner-Swarm on Jazzy in a drone image"
git push tuf planning-refactor
ssh tuf 'cd ~/swarmdeck-ws/swarmdeck && docker build -f deploy/docker/Dockerfile.drone --target deps -t swarmdeck-drone-deps:jazzy . && docker build -f deploy/docker/Dockerfile.drone -t swarmdeck-drone:local . 2>&1 | tail -n 40'
ssh tuf "docker run --rm swarmdeck-drone:local bash -lc 'source /opt/ros/jazzy/setup.bash && source /opt/ego/install/setup.bash && ros2 pkg executables ego_planner && ros2 interface show quadrotor_msgs/msg/PositionCommand | head -3'"
```

Expected: `ego_planner ego_planner_node` and `ego_planner traj_server`, then the first lines of `PositionCommand`.

- [ ] **Step 6: STOP gate (b), or minimal Jazzy fixes**

If the build fails, classify the errors from the build log:
- **Mechanical Jazzy API changes** (a header renamed with the same content, e.g. `cv_bridge/cv_bridge.h` → `cv_bridge/cv_bridge.hpp`; a deprecated-now-removed typedef such as `ConstPtr` → `ConstSharedPtr`; `std::unary_function` in `plan_env/include/plan_env/grid_map.h` → drop the base class): fix them on the fork's `swarmdeck` branch (do Step 7 first to clone it and create the branch), one commit per kind of change, rebuild with `EGO_REPO`/`EGO_REV` pointing at the fork.
- **Anything else** (a missing dependency with no Jazzy package, link errors in PCL/VTK, code that needs redesign): **stop and report** to the supervisor with the first 40 error lines (`contact_supervisor`, reason `need_decision`). The flight chain depends on EGO building on Jazzy.

- [ ] **Step 7: Branch and pin the fork**

The fork exists: `https://github.com/MISTLab/ego-planner-swarm` (`git@github.com:MISTLab/ego-planner-swarm.git`), a GitHub fork of `ZJU-FAST-Lab/ego-planner-swarm`. It carries only `master` (checked 2026-09-25), so `ros2_version` is fetched from upstream. Clone it and create the `swarmdeck` branch from upstream `ros2_version` at `23a8d5a`. If `git ls-remote --heads origin swarmdeck` already prints a branch, stop and report it to the supervisor instead of overwriting it.

```bash
git clone git@github.com:MISTLab/ego-planner-swarm.git ~/Projects/ego-planner-swarm
cd ~/Projects/ego-planner-swarm
git ls-remote --heads origin swarmdeck   # expected: no output
git remote add upstream https://github.com/ZJU-FAST-Lab/ego-planner-swarm.git
git fetch upstream
git merge-base --is-ancestor 23a8d5a191711dd65633df689bd00f55d4dea8f9 upstream/ros2_version
git checkout -b swarmdeck 23a8d5a191711dd65633df689bd00f55d4dea8f9
git push -u origin swarmdeck
git rev-parse HEAD
```

In `deploy/docker/Dockerfile.drone` set `ARG EGO_REPO=https://github.com/MISTLab/ego-planner-swarm.git` and `ARG EGO_REV=` to the printed SHA (the upstream SHA unless Step 6 added commits).

- [ ] **Step 8: Write the tuf colcon script for the fork**

Save as `/tmp/ego-fork/tuf-run.sh` on the workstation and `chmod +x` it; run it from inside `~/Projects/ego-planner-swarm`:

```bash
#!/bin/bash
# usage: tuf-run.sh build | test PKG [CTEST_REGEX]
# Syncs the fork's src/ to tuf:/tmp/ego-fork/ws/src and builds/tests there in
# the drone build environment, with docker run --rm, MAKEFLAGS=-j3 and one
# colcon worker.
set -e
mode=$1; pkg=$2; regex=$3
src=$(git rev-parse --show-toplevel)/src
ws=/tmp/ego-fork/ws
ssh -o BatchMode=yes tuf "mkdir -p $ws/src"
rsync -rlpD --checksum --delete -e "ssh -o BatchMode=yes" $src/ tuf:$ws/src/
build="MAKEFLAGS=-j3 colcon build --parallel-workers 1 --packages-up-to ego_planner --event-handlers console_direct- --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON > build.log 2>&1 || { grep -B2 -A8 'error' build.log | head -80; exit 1; }; tail -n 2 build.log"
case $mode in
  build) cmd="$build" ;;
  test) cmd="$build; colcon test --packages-select $pkg --ctest-args -R '$regex' --event-handlers console_direct- > test.log 2>&1; colcon test-result --verbose --test-result-base build/$pkg | tail -n 30" ;;
esac
ssh -o BatchMode=yes tuf "docker run --rm --cpus 8 -u \$(id -u):\$(id -g) -e HOME=/tmp -v $ws:/work -w /work swarmdeck-drone-deps:jazzy bash -c \"source /opt/ros/jazzy/setup.bash; $cmd\""
```

Run `/tmp/ego-fork/tuf-run.sh build` from the fork. Expected: the colcon summary line with every package finished.

- [ ] **Step 9: Record the pin and commit**

Create `docs/operations/drone-scout.md`:

```markdown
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
```

Append one row: today's date, the SwarmDeck commit and `EGO_REV`, "Jazzy build of ego_planner (planner packages + quadrotor_msgs)", "builds" plus the number of mechanical fixes from Step 6 (0 if none). Then:

```bash
server/.venv/bin/python -m pytest tests/deployment/test_drone_image.py -q
black --check --diff tests/deployment/test_drone_image.py
git add deploy/docker/Dockerfile.drone docs/operations/drone-scout.md
git commit -m "Pin EGO-Planner-Swarm to the MISTLab fork"
```

---

### Task 3: EGO launch and the FastDDS lag measurement (de-risk c)

**Repo:** SwarmDeck `planning-refactor`.

**Files:**
- Create: `deploy/drone/drone.launch.py`
- Create: `deploy/drone/ego_dds_probe.py`
- Create: `tests/deployment/test_drone_launch.py`
- Create: `tests/deployment/test_ego_dds_probe.py`
- Modify: `deploy/docker/Dockerfile.drone` (copy `deploy/drone`)
- Modify: `docs/operations/drone-scout.md` (measurement rows)

**Interfaces:**
- Consumes: the `swarmdeck-drone:local` image (Task 2); EGO's node parameters as in upstream `plan_manage/launch/advanced_param.launch.py`; its topics `odom_world`, `grid_map/odom`, `grid_map/cloud`, `planning/bspline`, `planning/broadcast_bspline_{from,to}_planner`, and `traj_server`'s `position_cmd`.
- Produces:
  - `deploy/drone/drone.launch.py`: `EGO_NAMESPACE_TEMPLATE = "/{robot}/ego"`, `ego_parameters(robot: str, drone_id: int, max_vel: float, max_acc: float) -> dict`, `ego_remappings(robot: str) -> list[tuple[str, str]]`, `ego_nodes(robot: str, drone_id: int, max_vel: float, max_acc: float) -> list` (planner node `ego_planner_node` and `traj_server`), `generate_launch_description()` (robots from `SWARMDECK_DRONE_ROBOTS`, a JSON list; Task 7 replaces this with the session config).
  - Topic contract: EGO reads `/{robot}/odom` and `/{robot}/scan/points_odom` (odom-frame cloud, Task 6), writes `/{robot}/flight/position_cmd`; drones exchange trajectories on `/ego/broadcast_bspline`.
  - `deploy/drone/ego_dds_probe.py`: `corridor_points(center_x: float, half_length: float = 10.0, half_width: float = 3.0, height: float = 3.0, spacing: float = 0.2) -> np.ndarray`, `pack_xyz(points: np.ndarray) -> bytes`, `class ArrivalStats` (`add(arrival_s: float, stamp_s: float)`, `summary(duration_s: float) -> dict`), `DDS_THRESHOLDS: dict`, `dds_verdict(commands: dict, bspline_rate_hz: float, thresholds: dict = DDS_THRESHOLDS) -> list[str]`, `main()`.

- [ ] **Step 1: Write the failing launch test**

Create `tests/deployment/test_drone_launch.py`:

```python
"""The drone launch without a ROS installation."""

import importlib.util
import json
import sys
from pathlib import Path
from types import ModuleType, SimpleNamespace

import pytest

REPO = Path(__file__).parents[2]


@pytest.fixture
def drone_launch(monkeypatch):
    def action(*args, **kwargs):
        return SimpleNamespace(args=args, **kwargs)

    for name, attributes in {
        "launch": {"LaunchDescription": list},
        "launch.actions": {"ExecuteProcess": action},
        "launch_ros": {},
        "launch_ros.actions": {"Node": action},
    }.items():
        module = ModuleType(name)
        module.__dict__.update(attributes)
        monkeypatch.setitem(sys.modules, name, module)
    monkeypatch.syspath_prepend(str(REPO / "adapters/protocol"))
    monkeypatch.syspath_prepend(str(REPO / "swarmdeck_ros/src"))
    spec = importlib.util.spec_from_file_location(
        "drone_launch_under_test", REPO / "deploy/drone/drone.launch.py"
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_ego_reads_the_drones_own_odometry_and_odom_frame_cloud(drone_launch):
    remaps = dict(drone_launch.ego_remappings("robot_4"))
    assert remaps["odom_world"] == "/robot_4/odom"
    assert remaps["grid_map/odom"] == "/robot_4/odom"
    assert remaps["grid_map/cloud"] == "/robot_4/scan/points_odom"
    # Drones share trajectories with each other on one topic.
    assert remaps["planning/broadcast_bspline_from_planner"] == "/ego/broadcast_bspline"
    assert remaps["planning/broadcast_bspline_to_planner"] == "/ego/broadcast_bspline"


def test_traj_server_feeds_the_setpoint_bridge(drone_launch):
    planner, server = drone_launch.ego_nodes("robot_4", 0, 3.0, 3.0)
    assert planner.executable == "ego_planner_node"
    assert server.executable == "traj_server"
    assert planner.namespace == server.namespace == "/robot_4/ego"
    assert ("position_cmd", "/robot_4/flight/position_cmd") in server.remappings
    assert ("planning/bspline", "planning/bspline") in server.remappings


def test_planner_speed_and_frame_come_from_the_caller(drone_launch):
    params = drone_launch.ego_parameters("robot_4", 1, 5.0, 3.5)
    assert params["manager/max_vel"] == params["optimization/max_vel"] == 5.0
    assert params["bspline/limit_vel"] == 5.0
    assert params["manager/max_acc"] == 3.5
    assert params["manager/drone_id"] == 1
    assert params["grid_map/frame_id"] == "robot_4/odom"
    assert params["fsm/flight_type"] == 1  # goals from a topic


def test_robots_come_from_the_environment(drone_launch, monkeypatch):
    monkeypatch.setenv("SWARMDECK_DRONE_ROBOTS", json.dumps(["robot_4"]))
    monkeypatch.setenv("SWARMDECK_DRONE_MAX_VEL", "3.0")
    nodes = drone_launch.generate_launch_description()
    assert [n.namespace for n in nodes] == ["/robot_4/ego", "/robot_4/ego"]
```

- [ ] **Step 2: Write the failing probe test**

Create `tests/deployment/test_ego_dds_probe.py`:

```python
"""EGO's rate and latency probe, without ROS."""

import importlib.util
import math
from pathlib import Path

import numpy as np
import pytest

PATH = Path(__file__).parents[2] / "deploy/drone/ego_dds_probe.py"
spec = importlib.util.spec_from_file_location("ego_dds_probe", PATH)
probe = importlib.util.module_from_spec(spec)
spec.loader.exec_module(probe)


def test_corridor_is_two_walls_around_the_drone():
    points = probe.corridor_points(5.0, half_length=2.0, half_width=3.0, height=2.0)
    assert points.dtype == np.float32 and points.shape[1] == 3
    assert set(np.round(np.abs(points[:, 1]), 3)) == {3.0}
    assert points[:, 0].min() >= 3.0 - 1e-6 and points[:, 0].max() <= 7.0 + 1e-6
    assert points[:, 2].min() >= 0.0 and points[:, 2].max() <= 2.0 + 1e-6


def test_packed_cloud_is_12_bytes_per_point():
    points = probe.corridor_points(0.0, half_length=1.0)
    assert len(probe.pack_xyz(points)) == 12 * len(points)


def test_steady_100_hz_commands_are_healthy():
    stats = probe.ArrivalStats()
    for i in range(1000):
        stats.add(10.0 + i * 0.01 + 0.002, 10.0 + i * 0.01)
    summary = stats.summary(10.0)
    assert summary["rate_hz"] == pytest.approx(100.0)
    assert summary["gap_p99_s"] == pytest.approx(0.01)
    assert summary["age_p99_s"] == pytest.approx(0.002)
    assert probe.dds_verdict(summary, bspline_rate_hz=1.0) == []


def test_bursty_late_commands_are_lag():
    stats = probe.ArrivalStats()
    t = 0.0
    for i in range(400):
        t += 0.1 if i % 10 == 0 else 0.015
        stats.add(t, t - 0.05)
    failures = probe.dds_verdict(stats.summary(t), bspline_rate_hz=0.1)
    assert any("rate" in f for f in failures)
    assert any("gap" in f for f in failures)
    assert any("age" in f for f in failures)
    assert any("replan" in f for f in failures)


def test_an_empty_run_is_a_failure_not_a_crash():
    summary = probe.ArrivalStats().summary(10.0)
    assert summary["count"] == 0 and math.isnan(summary["gap_p99_s"])
    assert probe.dds_verdict(summary, bspline_rate_hz=0.0)
```

- [ ] **Step 3: Run both to see them fail**

Run: `server/.venv/bin/python -m pytest tests/deployment/test_drone_launch.py tests/deployment/test_ego_dds_probe.py -q`
Expected: FAIL (`FileNotFoundError` for both modules).

- [ ] **Step 4: Write the launch**

Create `deploy/drone/drone.launch.py`:

```python
"""EGO-Planner-Swarm for each simulated drone, in the `drone` container.

EGO plans in the drone's odometry frame (`<robot>/odom`, the frame MGG plans
in) from the drone's own odometry and an odom-frame copy of its lidar cloud.
`traj_server` turns each trajectory into PositionCommand setpoints for the
setpoint bridge. Drones share their trajectories on /ego/broadcast_bspline.
"""

import json
import os

from launch import LaunchDescription
from launch_ros.actions import Node

EGO_NAMESPACE_TEMPLATE = "/{robot}/ego"
BROADCAST_TOPIC = "/ego/broadcast_bspline"


def ego_parameters(robot, drone_id, max_vel, max_acc):
    """Upstream advanced_param.launch.py values, with SwarmDeck's frame,
    speed and goal source."""
    return {
        "fsm/flight_type": 1,
        "fsm/thresh_replan_time": 1.0,
        "fsm/thresh_no_replan_meter": 1.0,
        "fsm/planning_horizon": 7.5,
        "fsm/planning_horizen_time": 3.0,
        "fsm/emergency_time": 1.0,
        "fsm/realworld_experiment": False,
        "fsm/fail_safe": True,
        "fsm/waypoint_num": 1,
        "fsm/waypoint0_x": 0.0,
        "fsm/waypoint0_y": 0.0,
        "fsm/waypoint0_z": 1.0,
        "grid_map/resolution": 0.1,
        "grid_map/map_size_x": 50.0,
        "grid_map/map_size_y": 50.0,
        "grid_map/map_size_z": 6.0,
        "grid_map/local_update_range_x": 5.5,
        "grid_map/local_update_range_y": 5.5,
        "grid_map/local_update_range_z": 4.5,
        "grid_map/obstacles_inflation": 0.25,
        "grid_map/local_map_margin": 10,
        "grid_map/ground_height": -1.0,
        "grid_map/cx": 321.04638671875,
        "grid_map/cy": 243.44969177246094,
        "grid_map/fx": 387.229248046875,
        "grid_map/fy": 387.229248046875,
        "grid_map/use_depth_filter": True,
        "grid_map/depth_filter_tolerance": 0.15,
        "grid_map/depth_filter_maxdist": 5.0,
        "grid_map/depth_filter_mindist": 0.2,
        "grid_map/depth_filter_margin": 2,
        "grid_map/k_depth_scaling_factor": 1000.0,
        "grid_map/skip_pixel": 2,
        "grid_map/p_hit": 0.65,
        "grid_map/p_miss": 0.35,
        "grid_map/p_min": 0.12,
        "grid_map/p_max": 0.90,
        "grid_map/p_occ": 0.80,
        "grid_map/min_ray_length": 0.1,
        "grid_map/max_ray_length": 8.0,
        "grid_map/virtual_ceil_height": -1.0,
        "grid_map/visualization_truncate_height": 100.0,
        "grid_map/show_occ_time": False,
        "grid_map/pose_type": 2,
        "grid_map/frame_id": f"{robot}/odom",
        "grid_map/odom_depth_timeout": 3.0,
        "manager/max_vel": float(max_vel),
        "manager/max_acc": float(max_acc),
        "manager/max_jerk": 4.0,
        "manager/control_points_distance": 0.4,
        "manager/feasibility_tolerance": 0.05,
        "manager/planning_horizon": 7.5,
        "manager/use_distinctive_trajs": True,
        "manager/drone_id": int(drone_id),
        "optimization/lambda_smooth": 1.0,
        "optimization/lambda_collision": 0.5,
        "optimization/lambda_feasibility": 0.1,
        "optimization/lambda_fitness": 1.0,
        "optimization/dist0": 0.5,
        "optimization/swarm_clearance": 0.5,
        "optimization/max_vel": float(max_vel),
        "optimization/max_acc": float(max_acc),
        "bspline/limit_vel": float(max_vel),
        "bspline/limit_acc": float(max_acc),
        "bspline/limit_ratio": 1.1,
        "prediction/obj_num": 0,
        "prediction/lambda": 1.0,
        "prediction/predict_rate": 1.0,
    }


def ego_remappings(robot):
    return [
        ("odom_world", f"/{robot}/odom"),
        ("grid_map/odom", f"/{robot}/odom"),
        ("grid_map/cloud", f"/{robot}/scan/points_odom"),
        ("planning/broadcast_bspline_from_planner", BROADCAST_TOPIC),
        ("planning/broadcast_bspline_to_planner", BROADCAST_TOPIC),
    ]


def ego_nodes(robot, drone_id, max_vel, max_acc):
    namespace = EGO_NAMESPACE_TEMPLATE.format(robot=robot)
    return [
        Node(
            package="ego_planner",
            executable="ego_planner_node",
            name="ego_planner",
            namespace=namespace,
            output="screen",
            parameters=[ego_parameters(robot, drone_id, max_vel, max_acc)],
            remappings=ego_remappings(robot),
        ),
        Node(
            package="ego_planner",
            executable="traj_server",
            name="traj_server",
            namespace=namespace,
            output="screen",
            parameters=[{"traj_server/time_forward": 1.0}],
            remappings=[
                ("position_cmd", f"/{robot}/flight/position_cmd"),
                ("planning/bspline", "planning/bspline"),
            ],
        ),
    ]


def generate_launch_description():
    robots = json.loads(os.environ.get("SWARMDECK_DRONE_ROBOTS", "[]"))
    max_vel = float(os.environ.get("SWARMDECK_DRONE_MAX_VEL", "3.0"))
    nodes = []
    for index, robot in enumerate(robots):
        nodes += ego_nodes(robot, index, max_vel, 3.0)
    return LaunchDescription(nodes)
```

- [ ] **Step 5: Write the probe**

Create `deploy/drone/ego_dds_probe.py`:

```python
#!/usr/bin/env python3
"""Measure EGO-Planner's command rate and latency on the running DDS.

Upstream EGO-Planner-Swarm's ros2_version README reports that FastDDS makes it
lag and recommends CycloneDDS. SwarmDeck measures before changing anything:
this probe flies a perfectly tracking virtual drone (odometry = the latest
PositionCommand) up and down a synthetic corridor for `--duration` seconds and
reports traj_server's command rate, gaps and age, and EGO's replan rate.

    python3 deploy/drone/ego_dds_probe.py --robot robot_0 --duration 60

Exit status 0 when healthy, 2 when a threshold fails.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time

import numpy as np

# What "healthy" means for the flight chain: traj_server at about 100 Hz, no
# gap longer than three control periods, commands delivered within 20 ms of
# being stamped, and at least one replan every two seconds while flying.
DDS_THRESHOLDS = {
    "rate_hz_min": 90.0,
    "gap_p99_s_max": 0.03,
    "age_p99_s_max": 0.02,
    "bspline_rate_hz_min": 0.5,
}


def corridor_points(
    center_x: float,
    half_length: float = 10.0,
    half_width: float = 3.0,
    height: float = 3.0,
    spacing: float = 0.2,
) -> np.ndarray:
    """Two walls at y = +/-half_width, `height` tall, around x = center_x."""
    xs = np.arange(center_x - half_length, center_x + half_length + 1e-9, spacing)
    zs = np.arange(0.0, height + 1e-9, spacing)
    grid_x, grid_z = np.meshgrid(xs, zs)
    walls = []
    for y in (-half_width, half_width):
        walls.append(
            np.column_stack(
                [grid_x.ravel(), np.full(grid_x.size, y), grid_z.ravel()]
            )
        )
    return np.vstack(walls).astype(np.float32)


def pack_xyz(points: np.ndarray) -> bytes:
    return np.ascontiguousarray(points, dtype="<f4").tobytes()


class ArrivalStats:
    """Arrival times and header stamps of one topic, in seconds."""

    def __init__(self) -> None:
        self.arrivals: list[float] = []
        self.ages: list[float] = []

    def add(self, arrival_s: float, stamp_s: float) -> None:
        self.arrivals.append(float(arrival_s))
        self.ages.append(float(arrival_s) - float(stamp_s))

    def summary(self, duration_s: float) -> dict:
        count = len(self.arrivals)
        gaps = np.diff(np.asarray(self.arrivals)) if count > 1 else np.array([])
        ages = np.asarray(self.ages)
        nan = float("nan")
        return {
            "count": count,
            "rate_hz": count / duration_s if duration_s > 0 else 0.0,
            "gap_p99_s": float(np.percentile(gaps, 99)) if gaps.size else nan,
            "gap_max_s": float(gaps.max()) if gaps.size else nan,
            "age_p50_s": float(np.percentile(ages, 50)) if ages.size else nan,
            "age_p99_s": float(np.percentile(ages, 99)) if ages.size else nan,
        }


def dds_verdict(
    commands: dict, bspline_rate_hz: float, thresholds: dict = DDS_THRESHOLDS
) -> list[str]:
    """Every threshold the run missed, in words; empty when healthy."""
    failures = []
    if not commands["rate_hz"] >= thresholds["rate_hz_min"]:
        failures.append(
            f"command rate {commands['rate_hz']:.1f} Hz < {thresholds['rate_hz_min']}"
        )
    if not commands["gap_p99_s"] <= thresholds["gap_p99_s_max"]:
        failures.append(
            f"command gap p99 {commands['gap_p99_s']:.3f} s > "
            f"{thresholds['gap_p99_s_max']}"
        )
    if not commands["age_p99_s"] <= thresholds["age_p99_s_max"]:
        failures.append(
            f"command age p99 {commands['age_p99_s']:.3f} s > "
            f"{thresholds['age_p99_s_max']}"
        )
    if not bspline_rate_hz >= thresholds["bspline_rate_hz_min"]:
        failures.append(
            f"replan rate {bspline_rate_hz:.2f} Hz < "
            f"{thresholds['bspline_rate_hz_min']}"
        )
    return failures


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--robot", default="robot_0")
    ap.add_argument("--duration", type=float, default=60.0)
    ap.add_argument("--goal-topic", default=None, help="default /<robot>/ego/goal")
    ap.add_argument("--start-z", type=float, default=1.2)
    args = ap.parse_args(argv)

    import rclpy
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry
    from quadrotor_msgs.msg import PositionCommand
    from sensor_msgs.msg import PointCloud2, PointField
    from traj_utils.msg import Bspline

    rclpy.init()
    node = rclpy.create_node("ego_dds_probe")
    robot = args.robot
    frame = f"{robot}/odom"
    goal_topic = args.goal_topic or f"/{robot}/ego/goal"
    pub_odom = node.create_publisher(Odometry, f"/{robot}/odom", 10)
    pub_cloud = node.create_publisher(PointCloud2, f"/{robot}/scan/points_odom", 10)
    pub_goal = node.create_publisher(PoseStamped, goal_topic, 10)
    state = {"pos": [0.0, 0.0, args.start_z], "vel": [0.0, 0.0, 0.0], "leg": 0}
    goals = [(18.0, 0.0, args.start_z), (2.0, 0.0, args.start_z)]
    commands = ArrivalStats()
    bsplines = []

    def wall_now() -> float:
        return time.time()

    def on_command(msg) -> None:
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        commands.add(wall_now(), stamp)
        state["pos"] = [msg.position.x, msg.position.y, msg.position.z]
        state["vel"] = [msg.velocity.x, msg.velocity.y, msg.velocity.z]

    node.create_subscription(
        PositionCommand, f"/{robot}/flight/position_cmd", on_command, 100
    )
    node.create_subscription(
        Bspline,
        f"/{robot}/ego/planning/bspline",
        lambda _msg: bsplines.append(wall_now()),
        10,
    )
    fields = [
        PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
        for i, n in enumerate("xyz")
    ]

    def publish_odom() -> None:
        odom = Odometry()
        odom.header.stamp = node.get_clock().now().to_msg()
        odom.header.frame_id = frame
        odom.child_frame_id = f"{robot}/base_link"
        (
            odom.pose.pose.position.x,
            odom.pose.pose.position.y,
            odom.pose.pose.position.z,
        ) = state["pos"]
        odom.pose.pose.orientation.w = 1.0
        (
            odom.twist.twist.linear.x,
            odom.twist.twist.linear.y,
            odom.twist.twist.linear.z,
        ) = state["vel"]
        pub_odom.publish(odom)

    def publish_cloud() -> None:
        points = corridor_points(state["pos"][0])
        cloud = PointCloud2()
        cloud.header.stamp = node.get_clock().now().to_msg()
        cloud.header.frame_id = frame
        cloud.height, cloud.width = 1, len(points)
        cloud.fields = fields
        cloud.is_bigendian = False
        cloud.point_step, cloud.row_step = 12, 12 * len(points)
        cloud.is_dense = True
        cloud.data = pack_xyz(points)
        pub_cloud.publish(cloud)

    def send_goal() -> None:
        x, y, z = goals[state["leg"] % 2]
        goal = PoseStamped()
        goal.header.stamp = node.get_clock().now().to_msg()
        goal.header.frame_id = frame
        goal.pose.position.x, goal.pose.position.y, goal.pose.position.z = x, y, z
        goal.pose.orientation.w = 1.0
        pub_goal.publish(goal)

    def check_arrival() -> None:
        x, y, _z = goals[state["leg"] % 2]
        if math.hypot(state["pos"][0] - x, state["pos"][1] - y) < 0.5:
            state["leg"] += 1
            send_goal()

    node.create_timer(0.01, publish_odom)
    node.create_timer(0.1, publish_cloud)
    node.create_timer(0.2, check_arrival)
    warmup_end = wall_now() + 5.0
    while wall_now() < warmup_end:
        rclpy.spin_once(node, timeout_sec=0.05)
    send_goal()
    start = wall_now()
    commands.arrivals.clear()
    commands.ages.clear()
    while wall_now() - start < args.duration:
        rclpy.spin_once(node, timeout_sec=0.01)
    duration = wall_now() - start
    summary = commands.summary(duration)
    replans = sum(1 for t in bsplines if t >= start)
    report = {
        "robot": robot,
        "duration_s": round(duration, 1),
        "commands": summary,
        "bspline_rate_hz": replans / duration,
        "legs": state["leg"],
    }
    failures = dds_verdict(summary, report["bspline_rate_hz"])
    report["failures"] = failures
    print(json.dumps(report, indent=2))
    node.destroy_node()
    rclpy.shutdown()
    return 2 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
```

- [ ] **Step 6: Run the tests**

Run: `server/.venv/bin/python -m pytest tests/deployment/test_drone_launch.py tests/deployment/test_ego_dds_probe.py -q`
Expected: 9 passed.

- [ ] **Step 7: Ship `deploy/drone` in the image**

In `deploy/docker/Dockerfile.drone`, runtime stage, replace

```dockerfile
WORKDIR /app
```

with

```dockerfile
COPY deploy/drone /app/deploy/drone
COPY deploy/dds /app/deploy/dds
WORKDIR /app
```

- [ ] **Step 8: Measure on tuf with FastDDS**

Upstream (before Task 9) listens for goals on the absolute `/move_base_simple/goal`, hence `--goal-topic`:

```bash
black --check --diff deploy/drone tests/deployment/test_drone_launch.py tests/deployment/test_ego_dds_probe.py
git add deploy/drone deploy/docker/Dockerfile.drone tests/deployment/test_drone_launch.py tests/deployment/test_ego_dds_probe.py
git commit -m "Launch EGO-Planner per drone and probe its rates on the running DDS"
git push tuf planning-refactor
ssh tuf 'cd ~/swarmdeck-ws/swarmdeck && docker build -f deploy/docker/Dockerfile.drone -t swarmdeck-drone:local . >/dev/null && for run in 1 2 3; do docker run --rm -e SWARMDECK_DRONE_ROBOTS="[\"robot_0\"]" -e FASTRTPS_DEFAULT_PROFILES_FILE=/app/deploy/dds/fastdds_large_data.xml swarmdeck-drone:local bash -lc "source /opt/ros/jazzy/setup.bash && source /opt/ego/install/setup.bash && (ros2 launch /app/deploy/drone/drone.launch.py > /tmp/launch.log 2>&1 &) && sleep 8 && python3 /app/deploy/drone/ego_dds_probe.py --robot robot_0 --duration 60 --goal-topic /move_base_simple/goal"; done'
```

Expected: three JSON reports. Record each run as a row in `docs/operations/drone-scout.md` (date, SwarmDeck commit, `EGO_REV`, "FastDDS probe, 60 s, perfect tracker", then `rate_hz`, `gap_p99_s`, `age_p99_s`, `bspline_rate_hz`, `legs`, and "healthy" or the failures).

- [ ] **Step 9: Operator decision gate (c)**

- All three runs healthy: FastDDS stays (the spec's default). Commit the rows:

```bash
git add docs/operations/drone-scout.md
git commit -m "Record EGO-Planner's rates on FastDDS"
```

- Any run fails a threshold: **stop and ask the operator** (`contact_supervisor`, reason `need_decision`) with the three reports, whether to switch EGO's nodes to CycloneDDS. If approved, apply exactly this, re-measure with the same command and record both sets:
  - `deploy/docker/Dockerfile.drone`, `deps` stage apt list: add `ros-jazzy-rmw-cyclonedds-cpp`;
  - the `drone` Compose service (created in Task 7) gets `RMW_IMPLEMENTATION: rmw_cyclonedds_cpp`; its nodes then talk to the FastDDS participants over UDP only (no shared memory);
  - the measurement command above adds `-e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`.

---

## Phase B — Delivery step 1: ARGoS drone profile, sensors and the setpoint bridge

### Task 4: Configurable flight limits and arming in the Jolt drone

**Repo:** ARGoS fork, branch `drone-scout`.

**Files:**
- Modify: `src/plugins/robots/drone/simulator/drone_flight_system_entity.h`, `.cpp`
- Modify: `src/plugins/robots/drone/simulator/drone_entity.cpp`
- Modify: `src/plugins/robots/drone/simulator/drone_flight_system_default_actuator.h`, `.cpp`
- Modify: `src/plugins/robots/drone/simulator/jolt_drone_model.h`, `.cpp`
- Create: `src/testing/jolt/drone_arm/{CMakeLists.txt,configuration.argos.in,controller.h,controller.cpp,loop_functions.h,loop_functions.cpp}`
- Create: `src/testing/jolt/drone_fast/{CMakeLists.txt,configuration.argos.in,loop_functions.h,loop_functions.cpp}`
- Create: `src/testing/jolt/drone_mesh/corridor_fast.argos.in`
- Modify: `src/testing/jolt/drone_mesh/CMakeLists.txt`, `src/testing/jolt/CMakeLists.txt`

**Interfaces:**
- Consumes: Task 1's `drone_mesh_controller` and `drone_mesh_loop_functions`.
- Produces: an optional `<flight_system max_xy_velocity="…" max_tilt="…" armed="true|false" />` child of `<drone>` (defaults 1.0 m/s, 0.5 rad, armed — every existing experiment is unchanged); `CDroneFlightSystemEntity::{Configure(TConfigurationNode&), SetArmed(bool), IsArmed(), IsArmedAtStart(), GetMaxXYVelocity(), GetMaxTilt()}`; `CCI_DroneFlightSystemActuator::Arm(bool, bool)` now switches the simulated motors (disarmed: no thrust, no torque). SwarmDeck (Task 5) writes `<flight_system max_xy_velocity="5.5" max_tilt="0.5" armed="false" />`.

- [ ] **Step 1: Write the failing arming test**

Create `src/testing/jolt/drone_arm/controller.h`:

```cpp
#ifndef JOLT_DRONE_ARM_CONTROLLER_H
#define JOLT_DRONE_ARM_CONTROLLER_H

#include <argos3/core/control_interface/ci_controller.h>

namespace argos {
   class CCI_DroneFlightSystemActuator;
}

using namespace argos;

/** Targets (0, 0, 1) throughout; arms at `arm_tick`, disarms at `disarm_tick` */
class CDroneArmController : public CCI_Controller {

public:

   virtual void Init(TConfigurationNode& t_tree);
   virtual void ControlStep();

private:

   CCI_DroneFlightSystemActuator* m_pcFlight = nullptr;
   UInt32 m_unTick = 0;
   UInt32 m_unArmTick = 0;
   UInt32 m_unDisarmTick = 0;

};

#endif
```

Create `src/testing/jolt/drone_arm/controller.cpp`:

```cpp
#include "controller.h"

#include <argos3/plugins/robots/drone/control_interface/ci_drone_flight_system_actuator.h>

void CDroneArmController::Init(TConfigurationNode& t_tree) {
   m_pcFlight = GetActuator<CCI_DroneFlightSystemActuator>("drone_flight_system");
   GetNodeAttribute(t_tree, "arm_tick", m_unArmTick);
   GetNodeAttribute(t_tree, "disarm_tick", m_unDisarmTick);
   m_pcFlight->SetTargetPosition(CVector3(0.0, 0.0, 1.0));
}

void CDroneArmController::ControlStep() {
   ++m_unTick;
   if(m_unTick == m_unArmTick) m_pcFlight->Arm(true, false);
   if(m_unTick == m_unDisarmTick) m_pcFlight->Arm(false, false);
}

REGISTER_CONTROLLER(CDroneArmController, "drone_arm_controller");
```

Create `src/testing/jolt/drone_arm/loop_functions.h`:

```cpp
#ifndef JOLT_DRONE_ARM_LOOP_FUNCTIONS_H
#define JOLT_DRONE_ARM_LOOP_FUNCTIONS_H

#include <argos3/core/simulator/loop_functions.h>

namespace argos {
   class CDroneEntity;
}

using namespace argos;

/**
 * A disarmed drone stays on the floor even with a target 1 m up; armed, it
 * climbs to the target; disarmed in the air, it falls: the motors are off.
 */
class CDroneArmLoopFunctions : public CLoopFunctions {

public:

   virtual void Init(TConfigurationNode& t_tree);
   virtual void PostStep();
   virtual bool IsExperimentFinished();

private:

   CDroneEntity* m_pcDrone = nullptr;

};

#endif
```

Create `src/testing/jolt/drone_arm/loop_functions.cpp`:

```cpp
#include "loop_functions.h"

#include <argos3/core/simulator/simulator.h>
#include <argos3/core/simulator/space/space.h>
#include <argos3/plugins/robots/drone/simulator/drone_entity.h>

#include <cmath>

void CDroneArmLoopFunctions::Init(TConfigurationNode& t_tree) {
   m_pcDrone = &dynamic_cast<CDroneEntity&>(GetSpace().GetEntity("drone"));
}

void CDroneArmLoopFunctions::PostStep() {
   UInt32 unTick = GetSpace().GetSimulationClock();
   Real fZ = m_pcDrone->GetEmbodiedEntity().GetOriginAnchor().Position.GetZ();
   if(unTick == 19 && fZ > 0.02) {
      THROW_ARGOSEXCEPTION("Disarmed drone left the floor (z = " << fZ << ")");
   }
   if(unTick == 100 && std::fabs(fZ - 1.0) > 0.1) {
      THROW_ARGOSEXCEPTION("Armed drone at z = " << fZ << " after 8 s, expected ~1");
   }
}

bool CDroneArmLoopFunctions::IsExperimentFinished() {
   if(GetSpace().GetSimulationClock() < 200) return false;
   Real fZ = m_pcDrone->GetEmbodiedEntity().GetOriginAnchor().Position.GetZ();
   if(fZ > 0.05) {
      THROW_ARGOSEXCEPTION("Drone disarmed in the air is still at z = " << fZ);
   }
   return true;
}

REGISTER_LOOP_FUNCTIONS(CDroneArmLoopFunctions, "drone_arm_loop_functions");
```

Create `src/testing/jolt/drone_arm/configuration.argos.in`:

```xml
<?xml version="1.0" ?>
<argos-configuration>

  <framework>
    <system threads="0" />
    <experiment length="0" ticks_per_second="10" random_seed="33" />
  </framework>

  <controllers>
    <drone_arm_controller library="@CMAKE_CURRENT_BINARY_DIR@/libdrone_arm_jolt_controller"
                          id="dac">
      <actuators>
        <drone_flight_system implementation="default" />
      </actuators>
      <sensors />
      <params arm_tick="20" disarm_tick="150" />
    </drone_arm_controller>
  </controllers>

  <loop_functions library="@CMAKE_CURRENT_BINARY_DIR@/libdrone_arm_jolt_loop_functions"
                  label="drone_arm_loop_functions" />

  <arena size="10, 4, 3" center="0,0,1.5">
    <drone id="drone">
      <body position="0,0,0" orientation="0,0,0" />
      <controller config="dac" />
      <flight_system armed="false" />
    </drone>
  </arena>

  <physics_engines>
    <jolt id="jolt" iterations="10" threads="1">
      <floor height="0" />
      <gravity g="9.81" />
    </jolt>
  </physics_engines>

  <media />

</argos-configuration>
```

Create `src/testing/jolt/drone_arm/CMakeLists.txt`:

```cmake
add_library(drone_arm_jolt_controller MODULE controller.h controller.cpp)
target_link_libraries(drone_arm_jolt_controller
  argos3core_${ARGOS_BUILD_FOR}
  argos3plugin_${ARGOS_BUILD_FOR}_drone)
add_library(drone_arm_jolt_loop_functions MODULE loop_functions.h loop_functions.cpp)
target_link_libraries(drone_arm_jolt_loop_functions
  argos3core_${ARGOS_BUILD_FOR}
  argos3plugin_${ARGOS_BUILD_FOR}_entities
  argos3plugin_${ARGOS_BUILD_FOR}_drone)
configure_file(
  ${CMAKE_CURRENT_SOURCE_DIR}/configuration.argos.in
  ${CMAKE_CURRENT_BINARY_DIR}/configuration.argos)
add_test(
  NAME jolt_drone_arm
  WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}
  COMMAND ${CMAKE_BINARY_DIR}/core/argos3 -zc configuration.argos)
set_tests_properties(jolt_drone_arm
  PROPERTIES ENVIRONMENT "ARGOS_PLUGIN_PATH=${ARGOS_PLUGIN_PATH}")
```

- [ ] **Step 2: Write the failing speed test**

`drone_fast` flies Task 1's `drone_mesh_controller` with a single waypoint, (20, 0, 1), far enough to reach full speed.

Create `src/testing/jolt/drone_fast/loop_functions.h`:

```cpp
#ifndef JOLT_DRONE_FAST_LOOP_FUNCTIONS_H
#define JOLT_DRONE_FAST_LOOP_FUNCTIONS_H

#include <argos3/core/simulator/loop_functions.h>

namespace argos {
   class CDroneEntity;
}

using namespace argos;

/** With max_xy_velocity = 5 the drone flies well past the 1 m/s default,
 *  stays within the tilt limit, and still settles on its target. */
class CDroneFastLoopFunctions : public CLoopFunctions {

public:

   virtual void Init(TConfigurationNode& t_tree);
   virtual void PostStep();
   virtual bool IsExperimentFinished();

private:

   CDroneEntity* m_pcDrone = nullptr;
   Real m_fPeakSpeed = 0.0;
   CVector3 m_cPrevious;

};

#endif
```

Create `src/testing/jolt/drone_fast/loop_functions.cpp`:

```cpp
#include "loop_functions.h"

#include <argos3/core/simulator/simulator.h>
#include <argos3/core/simulator/space/space.h>
#include <argos3/plugins/robots/drone/simulator/drone_entity.h>

#include <cmath>
#include <iostream>

void CDroneFastLoopFunctions::Init(TConfigurationNode& t_tree) {
   m_pcDrone = &dynamic_cast<CDroneEntity&>(GetSpace().GetEntity("drone"));
   m_cPrevious = m_pcDrone->GetEmbodiedEntity().GetOriginAnchor().Position;
}

void CDroneFastLoopFunctions::PostStep() {
   UInt32 unTick = GetSpace().GetSimulationClock();
   const SAnchor& sOrigin = m_pcDrone->GetEmbodiedEntity().GetOriginAnchor();
   CRadians cYaw, cPitch, cRoll;
   sOrigin.Orientation.ToEulerAngles(cYaw, cPitch, cRoll);
   if(std::fabs(cRoll.GetValue()) > 0.6 || std::fabs(cPitch.GetValue()) > 0.6) {
      THROW_ARGOSEXCEPTION("Drone lost attitude at tick " << unTick);
   }
   /* 100 ticks per second */
   Real fSpeed = std::hypot(sOrigin.Position.GetX() - m_cPrevious.GetX(),
                            sOrigin.Position.GetY() - m_cPrevious.GetY()) * 100.0;
   m_fPeakSpeed = std::max(m_fPeakSpeed, fSpeed);
   m_cPrevious = sOrigin.Position;
   if(unTick == 200 && sOrigin.Position.GetX() < 3.0) {
      THROW_ARGOSEXCEPTION("Drone at x = " << sOrigin.Position.GetX()
                           << " after 2 s; max_xy_velocity was not applied");
   }
}

bool CDroneFastLoopFunctions::IsExperimentFinished() {
   if(GetSpace().GetSimulationClock() < 1500) return false;
   const CVector3& cPosition = m_pcDrone->GetEmbodiedEntity().GetOriginAnchor().Position;
   std::cout << "[drone_fast] peak speed " << m_fPeakSpeed << " m/s, final "
             << cPosition << std::endl;
   if(m_fPeakSpeed < 4.0 || m_fPeakSpeed > 5.6) {
      THROW_ARGOSEXCEPTION("Peak speed " << m_fPeakSpeed << " m/s, expected ~5");
   }
   if(Distance(cPosition, CVector3(20.0, 0.0, 1.0)) > 0.15) {
      THROW_ARGOSEXCEPTION("Drone at " << cPosition << ", expected hover at ~(20, 0, 1)");
   }
   return true;
}

REGISTER_LOOP_FUNCTIONS(CDroneFastLoopFunctions, "drone_fast_loop_functions");
```

Create `src/testing/jolt/drone_fast/configuration.argos.in`:

```xml
<?xml version="1.0" ?>
<argos-configuration>

  <framework>
    <system threads="0" />
    <experiment length="0" ticks_per_second="100" random_seed="33" />
  </framework>

  <controllers>
    <drone_mesh_controller library="@DRONE_MESH_CONTROLLER@" id="dfc">
      <actuators>
        <drone_flight_system implementation="default" />
      </actuators>
      <sensors />
      <params waypoints="0:20,0,1" />
    </drone_mesh_controller>
  </controllers>

  <loop_functions library="@CMAKE_CURRENT_BINARY_DIR@/libdrone_fast_jolt_loop_functions"
                  label="drone_fast_loop_functions" />

  <arena size="30, 6, 4" center="10,0,2">
    <drone id="drone">
      <body position="0,0,0" orientation="0,0,0" />
      <controller config="dfc" />
      <flight_system max_xy_velocity="5" />
    </drone>
  </arena>

  <physics_engines>
    <jolt id="jolt" iterations="10" threads="1">
      <floor height="0" />
      <gravity g="9.81" />
    </jolt>
  </physics_engines>

  <media />

</argos-configuration>
```

Create `src/testing/jolt/drone_fast/CMakeLists.txt`:

```cmake
add_library(drone_fast_jolt_loop_functions MODULE loop_functions.h loop_functions.cpp)
target_link_libraries(drone_fast_jolt_loop_functions
  argos3core_${ARGOS_BUILD_FOR}
  argos3plugin_${ARGOS_BUILD_FOR}_entities
  argos3plugin_${ARGOS_BUILD_FOR}_drone)
add_dependencies(drone_fast_jolt_loop_functions drone_mesh_jolt_controller)
set(DRONE_MESH_CONTROLLER ${CMAKE_BINARY_DIR}/testing/jolt/drone_mesh/libdrone_mesh_jolt_controller)
configure_file(
  ${CMAKE_CURRENT_SOURCE_DIR}/configuration.argos.in
  ${CMAKE_CURRENT_BINARY_DIR}/configuration.argos)
add_test(
  NAME jolt_drone_fast
  WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}
  COMMAND ${CMAKE_BINARY_DIR}/core/argos3 -zc configuration.argos)
set_tests_properties(jolt_drone_fast
  PROPERTIES ENVIRONMENT "ARGOS_PLUGIN_PATH=${ARGOS_PLUGIN_PATH}")
```

Add the 5 m/s wall crash. Create `src/testing/jolt/drone_mesh/corridor_fast.argos.in`:

```xml
<?xml version="1.0" ?>
<!-- The corridor wall hit at speed: max_xy_velocity 5, 1.78 m to the wall.
     The drone must stop at the wall (continuous collision), not pass it. -->
<argos-configuration>

  <framework>
    <system threads="0" />
    <experiment length="0" ticks_per_second="100" random_seed="7" />
  </framework>

  <controllers>
    <drone_mesh_controller id="dmc"
                           library="@CMAKE_CURRENT_BINARY_DIR@/libdrone_mesh_jolt_controller">
      <actuators>
        <drone_flight_system implementation="default" />
      </actuators>
      <sensors />
      <params waypoints="0:0,0,1;300:0,6,1;900:0,0,1;1100:0,0,-0.3" />
    </drone_mesh_controller>
  </controllers>

  <loop_functions library="@CMAKE_CURRENT_BINARY_DIR@/libdrone_mesh_jolt_loop_functions"
                  label="drone_mesh_loop_functions"
                  drone="drone"
                  wall_from="300" wall_to="900"
                  wall_limit_y="1.83" wall_reach_y="1.6"
                  min_z="-0.05" end_tick="1500"
                  expect_final="0,0,0" final_tolerance="0.2" />

  <arena size="60,20,14" center="10,0,6">
    <mesh id="world" file="@DRONE_MESH_CORRIDOR@" />
    <drone id="drone">
      <body position="0,0,0.01" orientation="0,0,0" />
      <controller config="dmc" />
      <flight_system max_xy_velocity="5" />
    </drone>
  </arena>

  <physics_engines>
    <jolt id="jolt" iterations="10" threads="1">
      <gravity g="9.81" />
    </jolt>
  </physics_engines>

  <media />

</argos-configuration>
```

In `src/testing/jolt/drone_mesh/CMakeLists.txt`, inside the `if(TARGET mesh_jolt_assets)` block after the corridor test, add:

```cmake
  configure_file(
    ${CMAKE_CURRENT_SOURCE_DIR}/corridor_fast.argos.in
    ${CMAKE_CURRENT_BINARY_DIR}/corridor_fast.argos)
  add_test(
    NAME jolt_drone_mesh_corridor_fast
    WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}
    COMMAND ${CMAKE_BINARY_DIR}/core/argos3 -zc corridor_fast.argos)
  set_tests_properties(jolt_drone_mesh_corridor_fast
    PROPERTIES ENVIRONMENT "ARGOS_PLUGIN_PATH=${ARGOS_PLUGIN_PATH}")
```

In `src/testing/jolt/CMakeLists.txt`, after `add_subdirectory(drone_mesh)`:

```cmake
add_subdirectory(drone_arm)
add_subdirectory(drone_fast)
```

- [ ] **Step 3: Run the new tests to see them fail**

Run: `cmake --build build -j8 && ctest --test-dir build -R 'jolt_drone_(arm|fast|mesh_corridor_fast)' --output-on-failure`
Expected: `jolt_drone_arm` fails with "Disarmed drone left the floor" (Arm is a no-op today); `jolt_drone_fast` fails with "max_xy_velocity was not applied"; `jolt_drone_mesh_corridor_fast` may pass or fail (it still flies at 1 m/s until Step 4).

- [ ] **Step 4: Implement limits and arming in the flight system entity**

In `drone_flight_system_entity.h`, after `const CRadians& GetTargetYawAngle() const {...}` add:

```cpp
      /**
       * Reads the optional <flight_system> node of the drone entity:
       * max_xy_velocity (m/s, default 1), max_tilt (rad, default 0.5) and
       * armed (default true; false starts the drone with its motors off).
       */
      void Configure(TConfigurationNode& t_tree);

      void SetArmed(bool b_armed) {
         m_bArmed = b_armed;
      }

      bool IsArmed() const {
         return m_bArmed;
      }

      bool IsArmedAtStart() const {
         return m_bArmedAtStart;
      }

      Real GetMaxXYVelocity() const {
         return m_fMaxXYVelocity;
      }

      Real GetMaxTilt() const {
         return m_fMaxTilt;
      }
```

and in its `private:` section, after `CRadians m_fTargetYawAngle;`:

```cpp
      Real m_fMaxXYVelocity = 1.0;
      Real m_fMaxTilt = 0.5;
      bool m_bArmedAtStart = true;
      bool m_bArmed = true;
```

In `drone_flight_system_entity.cpp`, in `Reset()` after `m_fTargetYawAngle = CRadians::ZERO;` add `m_bArmed = m_bArmedAtStart;`, and before `REGISTER_STANDARD_SPACE_OPERATIONS_ON_ENTITY` add:

```cpp
   void CDroneFlightSystemEntity::Configure(TConfigurationNode& t_tree) {
      GetNodeAttributeOrDefault(t_tree, "max_xy_velocity", m_fMaxXYVelocity, m_fMaxXYVelocity);
      GetNodeAttributeOrDefault(t_tree, "max_tilt", m_fMaxTilt, m_fMaxTilt);
      GetNodeAttributeOrDefault(t_tree, "armed", m_bArmedAtStart, m_bArmedAtStart);
      if(m_fMaxXYVelocity <= 0.0) {
         THROW_ARGOSEXCEPTION("flight_system max_xy_velocity must be > 0, got " << m_fMaxXYVelocity);
      }
      if(m_fMaxTilt <= 0.0 || m_fMaxTilt >= 1.5) {
         THROW_ARGOSEXCEPTION("flight_system max_tilt must be in (0, 1.5) rad, got " << m_fMaxTilt);
      }
      m_bArmed = m_bArmedAtStart;
   }

   /****************************************/
   /****************************************/

```

In `drone_entity.cpp`, `Init`, after `AddComponent(*m_pcFlightSystemEntity);` add:

```cpp
         if(NodeExists(t_tree, "flight_system")) {
            m_pcFlightSystemEntity->Configure(GetNode(t_tree, "flight_system"));
         }
```

- [ ] **Step 5: Make `Arm` switch the motors**

In `drone_flight_system_default_actuator.h` replace

```cpp
      virtual void Arm(bool b_arm, bool b_bypass_safety_checks) {}
```

with

```cpp
      /** Motors on or off; applied to the flight system at the next Update */
      virtual void Arm(bool b_arm, bool b_bypass_safety_checks) {
         m_bArmed = b_arm;
      }

      virtual void Reset();
```

and in its `private:` section add `bool m_bArmed = true;` after `CDroneFlightSystemEntity* m_pcFlightSystemEntity;`.

In `drone_flight_system_default_actuator.cpp`, at the end of `SetRobot` add `m_bArmed = m_pcFlightSystemEntity->IsArmed();`; at the end of `Update()` add `m_pcFlightSystemEntity->SetArmed(m_bArmed);`; and after `Update()` add:

```cpp
   /****************************************/
   /****************************************/

   void CDroneFlightSystemDefaultActuator::Reset() {
      CCI_DroneFlightSystemActuator::Reset();
      m_bArmed = m_pcFlightSystemEntity->IsArmedAtStart();
   }
```

- [ ] **Step 6: Use the limits and arming in the Jolt model**

In `jolt_drone_model.h` delete the declarations `const static CRange<Real> ROLL_PITCH_LIMIT;` and `const static Real XY_VEL_MAX;`. In `jolt_drone_model.cpp` delete their definitions (`const CRange<Real> CJoltDroneModel::ROLL_PITCH_LIMIT = ...;` and `const Real CJoltDroneModel::XY_VEL_MAX = 1;`).

In `UpdatePhysics()`, replace

```cpp
      ReadBodyState();
      Real fGravity = 9.81;
```

with

```cpp
      ReadBodyState();
      if(!m_cFlightSystemEntity.IsArmed()) {
         /* motors off: no thrust and no torque, gravity and contacts only;
          * keep the controller at rest so arming starts from a clean state */
         m_cAngularVelocityCumulativeError.Set(0.0, 0.0, 0.0);
         m_fAltitudeCumulativeError = 0.0;
         m_cOrientationTargetPrev = m_cOrientation;
         m_fTargetPositionZPrev = m_cInputPosition.GetZ();
         return;
      }
      Real fGravity = 9.81;
      const Real fXYVelocityMax = m_cFlightSystemEntity.GetMaxXYVelocity();
      const CRange<Real> cTiltLimit(-m_cFlightSystemEntity.GetMaxTilt(),
                                    m_cFlightSystemEntity.GetMaxTilt());
```

then replace the two velocity-limit lines

```cpp
      CRange<Real> cVelocityLimitX(-XY_VEL_MAX * std::cos(fAzimuth),
                                   XY_VEL_MAX * std::cos(fAzimuth));
      CRange<Real> cVelocityLimitY(-XY_VEL_MAX * std::sin(fAzimuth),
                                   XY_VEL_MAX * std::sin(fAzimuth));
```

with

```cpp
      CRange<Real> cVelocityLimitX(-fXYVelocityMax * std::cos(fAzimuth),
                                   fXYVelocityMax * std::cos(fAzimuth));
      CRange<Real> cVelocityLimitY(-fXYVelocityMax * std::sin(fAzimuth),
                                   fXYVelocityMax * std::sin(fAzimuth));
```

and replace

```cpp
      ROLL_PITCH_LIMIT.TruncValue(fDesiredRollAngle);
      ROLL_PITCH_LIMIT.TruncValue(fDesiredPitchAngle);
```

with

```cpp
      cTiltLimit.TruncValue(fDesiredRollAngle);
      cTiltLimit.TruncValue(fDesiredPitchAngle);
```

- [ ] **Step 7: Run all drone tests**

Run: `cmake --build build -j8 && ctest --test-dir build -R '^jolt_drone' -V 2>&1 | grep -E '\[drone_|Passed|Failed|Test #'`
Expected: `jolt_drone_arm`, `jolt_drone_fast`, `jolt_drone_fly`, `jolt_drone_imu`, `jolt_drone_odometry`, `jolt_drone_mesh_corridor`, `jolt_drone_mesh_corridor_fast`, `jolt_drone_mesh_subt` pass; `[drone_fast] peak speed` between 4 and 5.6.

- [ ] **Step 8: Run the Jolt gate, commit and push**

```bash
ctest --test-dir build -R '^jolt_' -LE characterization --output-on-failure
git add src/plugins/robots/drone/simulator src/testing/jolt/CMakeLists.txt \
        src/testing/jolt/drone_arm src/testing/jolt/drone_fast \
        src/testing/jolt/drone_mesh/CMakeLists.txt src/testing/jolt/drone_mesh/corridor_fast.argos.in
git commit -m "Configure the Jolt drone's speed and tilt limits and switch its motors with Arm"
git push -u origin drone-scout
git rev-parse --short=8 HEAD
```

Keep the printed short SHA: Task 6 pins it as `ARGOS_REF`.

---

### Task 5: The `drone` profile, its lidar, and the session wiring

**Repo:** SwarmDeck `planning-refactor`.

**Files:**
- Modify: `swarmdeck_ros/src/swarmdeck_sim/scenario/spawn_fleet.py`
- Modify: `swarmdeck_ros/src/swarmdeck_sim/scenario/make_argos_session.py`
- Modify: `swarmdeck_ros/src/swarmdeck_bringup/launch/session.launch.py`
- Modify: `deploy/mgg/fleet.launch.py`
- Modify: `adapters/adapter_sim/adapter_sim.py` (`sim_tilt_thresholds`, `build_bridges`, new `planning_limits`)
- Modify: `autonomy/peer_mask.py` (`PEER_BODY_PROFILES`)
- Test: `swarmdeck_ros/src/swarmdeck_sim/test/test_spawn_fleet.py`, `test_make_argos_session.py`, `test_argos_bridge_banks.py`, `test_argos_bridge_cliff.py`
- Test: `swarmdeck_ros/src/swarmdeck_bringup/test/test_session_launch.py`, `tests/deployment/test_mgg_launch.py`, `adapters/test/test_adapter_sim_drone_profile.py` (new)

**Interfaces:**
- Consumes: Task 4's `<flight_system max_xy_velocity max_tilt armed>` entity node.
- Produces (in `spawn_fleet`):
  - `@dataclass(frozen=True) class FlightSpec(cruise_mps=3.0, max_mps=5.0, max_accel_mps2=3.0, max_yaw_rate_rps=1.5, height_band_m=(0.8, 2.5), takeoff_height_m=1.2, sim_velocity_limit_mps=5.5, sim_max_tilt_rad=0.5)`
  - `RobotSpec.flight: FlightSpec | None = None`, `RobotSpec.lidar_profile: str | None = None`, `RobotSpec.lidar_min_range: float = 0.0`
  - `LIDAR_PROFILES["drone_45"]` (1024 × 17 rings, ±45°, 30 m, 10 Hz); `ROBOT_PROFILES["drone"]` (`robot_type="iridia_drone"`, 0.5 × 0.5 m, `base_height=0.125`, lidar at `(0, 0, -0.08)` under the body, `lidar_min_range=0.45`)
  - `GROUND_PROFILES: dict[str, RobotSpec]`, `robot_lidar_spec(fleet_cfg, robot: RobotSpec) -> LidarSpec`, `is_aerial(platform: str) -> bool`
- Produces elsewhere: drones get no Nav2 (`session.launch.py`); MGG aerial parameters `aerial_overrides(spec, sensor_overrides, bounds_min, bounds_max) -> dict` (`deploy/mgg/fleet.launch.py`); `adapter_sim.planning_limits(platform) -> dict` (`planar_tolerance_m`, `max_inclination_rad`), with the tilt guard off for drones; a drone must use `drift` odometry (`make_argos_session` refuses `fast_livo2`, which needs wheel encoders).

- [ ] **Step 1: Write the failing profile tests**

In `swarmdeck_ros/src/swarmdeck_sim/test/test_spawn_fleet.py`, add `GROUND_PROFILES`, `FlightSpec`, `is_aerial` and `robot_lidar_spec` to the `from spawn_fleet import (...)` list, then change the parametrization of these ground-only tests (Gazebo SDF chassis, ground-lidar height, deck clearance) from `sorted(ROBOT_PROFILES)` to `sorted(GROUND_PROFILES)`: `test_every_platform_renders_valid_sdf_with_the_full_sensor_suite`, `test_no_placeholder_survives_rendering`, `test_drive_joints_exist_for_the_joints_the_plugin_names`, `test_every_mapping_lidar_height_is_measured_from_the_ground`, `test_the_mapping_lidar_clears_the_robots_own_deck`, `test_deck_geometry_is_declared_so_the_clearance_can_be_checked`, `test_the_camera_is_an_rgbd_sensor_on_the_topic_the_bridge_expects`, `test_the_camera_sits_where_the_adapter_believes_it_does`; and in `test_chassis_fragments_declare_every_required_section` loop over `GROUND_PROFILES` instead of `ROBOT_PROFILES`. Append:

```python
# ----------------------------------------------------------------- the drone


def test_the_drone_is_the_only_aerial_platform():
    assert [name for name in ROBOT_PROFILES if is_aerial(name)] == ["drone"]
    assert "drone" not in GROUND_PROFILES
    assert set(GROUND_PROFILES) == {"bunker", "scout_mini", "spot"}


def test_drone_limits_are_the_design_values():
    flight = robot_spec("drone").flight
    assert (flight.cruise_mps, flight.max_mps) == (3.0, 5.0)
    assert flight.height_band_m == (0.8, 2.5)
    assert flight.takeoff_height_m == 1.2
    # The simulator's own velocity clamp must not be what limits the drone.
    assert flight.sim_velocity_limit_mps > flight.max_mps


@pytest.mark.parametrize(
    "fields",
    [
        {"cruise_mps": 6.0},
        {"max_accel_mps2": 0.0},
        {"height_band_m": (2.5, 0.8)},
        {"takeoff_height_m": 3.0},
        {"sim_velocity_limit_mps": 4.0},
    ],
)
def test_inconsistent_flight_limits_are_refused(fields):
    with pytest.raises(ValueError):
        FlightSpec(**fields)


def test_drone_carries_its_own_wide_lidar_whatever_the_fleet_uses():
    fleet = {"lidar": {"profile": "os1_32"}}
    drone = robot_lidar_spec(fleet, robot_spec("drone"))
    assert drone == LIDAR_PROFILES["drone_45"]
    assert drone.vfov == pytest.approx(math.radians(45.0))
    assert drone.rings < LIDAR_PROFILES["os1_32"].rings
    assert drone.rate == 10.0
    assert robot_lidar_spec(fleet, robot_spec("spot")) == LIDAR_PROFILES["os1_32"]


def test_drone_lidar_is_under_the_body_and_ignores_its_own_frame():
    spec = robot_spec("drone")
    assert spec.lidar_z < 0.0
    # Every visual part of the drone lies within this range of the lidar.
    farthest_body_point = math.hypot(spec.length / 2.0, spec.deck_top - spec.lidar_z)
    assert spec.lidar_min_range > farthest_body_point
```

- [ ] **Step 2: Run them to see them fail**

Run: `server/.venv/bin/pytest swarmdeck_ros/src/swarmdeck_sim/test/test_spawn_fleet.py -q`
Expected: FAIL with `ImportError: cannot import name 'GROUND_PROFILES'`.

- [ ] **Step 3: Implement the profile**

In `spawn_fleet.py`, after `LIDAR_PROFILES["os1_32"] = ...` inside the `LIDAR_PROFILES` dict (before its closing brace), add:

```python
    # The drone's unit: under the body, a wide vertical field of view so it
    # sees floors and ceilings in shafts and pits, and fewer channels than the
    # ground robots' 33 rings to keep the rendering cost down.
    "drone_45": LidarSpec(
        h_samples=1024, rings=17, vfov=math.radians(45.0), range_max=30.0
    ),
```

Before `@dataclass(frozen=True)\nclass RobotSpec:` add:

```python
@dataclass(frozen=True)
class FlightSpec:
    """An aerial platform's flight envelope (drone scout design, §2 Limits).

    `cruise_mps` is what battery estimates assume and EGO-Planner flies by
    default; `max_mps` is the most it may be allowed. The Jolt drone's own
    position controller clamps its velocity target to `sim_velocity_limit_mps`,
    which therefore has to exceed `max_mps` or the simulator would set the
    speed instead of the planner.
    """

    cruise_mps: float = 3.0
    max_mps: float = 5.0
    max_accel_mps2: float = 3.0
    max_yaw_rate_rps: float = 1.5
    height_band_m: tuple[float, float] = (0.8, 2.5)
    takeoff_height_m: float = 1.2
    sim_velocity_limit_mps: float = 5.5
    sim_max_tilt_rad: float = 0.5

    def __post_init__(self) -> None:
        if not 0.0 < self.cruise_mps <= self.max_mps:
            raise ValueError(
                f"flight cruise {self.cruise_mps} m/s must be in (0, max {self.max_mps}]"
            )
        if self.sim_velocity_limit_mps < self.max_mps:
            raise ValueError("the simulator's velocity limit must reach max_mps")
        if self.max_accel_mps2 <= 0.0 or self.max_yaw_rate_rps <= 0.0:
            raise ValueError("flight acceleration and yaw-rate limits must be > 0")
        low, high = self.height_band_m
        if not 0.0 < low < high:
            raise ValueError(f"height band {self.height_band_m} must be 0 < low < high")
        if not low <= self.takeoff_height_m <= high:
            raise ValueError("takeoff height must lie inside the height band")
        if not 0.0 < self.sim_max_tilt_rad < 1.5:
            raise ValueError("sim_max_tilt_rad must be in (0, 1.5)")


```

In `class RobotSpec`, after `prox_fov: float = math.pi  # total horizontal sweep, radians` add:

```python
    # Set for aerial platforms only: they fly instead of driving, get no Nav2
    # and plan in MGG's aerial mode.
    flight: FlightSpec | None = None
    # A platform that carries its own lidar instead of the fleet's.
    lidar_profile: str | None = None
    # Returns nearer than this are the robot's own body and are dropped.
    lidar_min_range: float = 0.0
```

At the end of the `ROBOT_PROFILES` dict (after the `"spot"` entry) add:

```python
    # The IRIDIA drone of the ARGoS fork under Jolt. base_link is the body
    # centre (the Jolt body is a 0.25 m cylinder standing on the origin
    # anchor), so base_height is half its height; the lidar hangs under the
    # body. Its wide vertical sweep sees the rotors, hence lidar_min_range.
    # A drone has no wheels, no Nav2 and no step to climb.
    "drone": RobotSpec(
        chassis="drone",
        robot_type="iridia_drone",
        length=0.500,
        width=0.500,
        base_height=0.125,
        track_gauge=0.0,
        lidar_x=0.0,
        lidar_z=-0.080,
        camera_x=0.150,
        camera_z=0.000,
        prox_x=0.250,
        max_step_height=0.0,
        deck_top=0.125,
        deck_half_length=0.250,
        flight=FlightSpec(),
        lidar_profile="drone_45",
        lidar_min_range=0.45,
    ),
```

After the `ROBOT_PROFILES` dict (before `DEFAULT_ROBOT_PROFILE = "scout_mini"`) add:

```python
# Platforms that drive: Gazebo chassis fragments, Nav2 and ground MGG exist
# for these only.
GROUND_PROFILES: dict[str, RobotSpec] = {
    name: spec for name, spec in ROBOT_PROFILES.items() if spec.flight is None
}
```

After `def robot_spec(name: str) -> RobotSpec:` add:

```python
def is_aerial(platform: str) -> bool:
    return robot_spec(platform).flight is not None


def robot_lidar_spec(fleet_cfg: Mapping[str, Any] | None, robot: RobotSpec) -> LidarSpec:
    """The lidar `robot` carries: its platform's own profile when it names one,
    otherwise the fleet's `fleet.lidar`."""
    if robot.lidar_profile is None:
        return lidar_spec(fleet_cfg)
    if robot.lidar_profile not in LIDAR_PROFILES:
        raise ValueError(f"unknown platform lidar profile {robot.lidar_profile!r}")
    return LIDAR_PROFILES[robot.lidar_profile]
```

- [ ] **Step 4: Run the profile tests**

Run: `server/.venv/bin/pytest swarmdeck_ros/src/swarmdeck_sim/test/test_spawn_fleet.py -q`
Expected: all pass.

- [ ] **Step 5: Keep the Nav2 projection tests on the ground platforms**

In `swarmdeck_ros/src/swarmdeck_sim/test/test_argos_bridge_banks.py` and `test_argos_bridge_cliff.py`: change `from spawn_fleet import LIDAR_PROFILES, ROBOT_PROFILES` to `from spawn_fleet import GROUND_PROFILES, LIDAR_PROFILES, ROBOT_PROFILES`, and replace every `sorted(ROBOT_PROFILES)` with `sorted(GROUND_PROFILES)` (these tests exercise Nav2's proximity and cliff projections, which drones do not have). In `autonomy/peer_mask.py` add to `PEER_BODY_PROFILES`:

```python
    "drone": PeerBody(length=0.500, width=0.500, base_height=0.125, top_height=0.125),
```

Run: `server/.venv/bin/pytest swarmdeck_ros/src/swarmdeck_sim/test -q && server/.venv/bin/python -m pytest autonomy/tests/test_peer_mask.py -q`
Expected: all pass.

- [ ] **Step 6: Write the failing session tests**

Append to `swarmdeck_ros/src/swarmdeck_sim/test/test_make_argos_session.py`:

```python
# ----------------------------------------------------------------- the drone


def drone_config(tmp_path, odometry="drift"):
    path = tmp_path / "drone.yaml"
    path.write_text(
        "fleet:\n"
        "  robot_count: 2\n"
        "  robot_prefix: robot_\n"
        "  robot_type: bunker\n"
        "  robot_types: {robot_1: drone}\n"
        "  odometry: drift\n"
        f"  odometry_types: {{robot_1: {odometry}}}\n"
        "  lidar: {profile: vlp16}\n"
        "map:\n"
        "  start_poses:\n"
        "    robot_0: {x: 0.0, y: 0.0, yaw: 0.0}\n"
        "    robot_1: {x: 2.0, y: 0.0, yaw: 0.0}\n"
    )
    return path


def test_drone_flies_through_its_flight_system_not_wheels(tmp_path):
    tree = ElementTree.fromstring(mas.generate_argos_xml(drone_config(tmp_path)))
    drone = controllers(tree)["robot_1_ctrl"]
    assert drone.find("actuators/drone_flight_system") is not None
    assert drone.find("actuators/differential_steering") is None
    assert drone.find("sensors/drone_flight_system") is not None
    assert drone.find("sensors/differential_steering") is None
    ground = controllers(tree)["robot_0_ctrl"]
    assert ground.find("actuators/differential_steering") is not None


def test_drone_uses_its_own_lidar_under_the_body(tmp_path):
    tree = ElementTree.fromstring(mas.generate_argos_xml(drone_config(tmp_path)))
    lidar = controllers(tree)["robot_1_ctrl"].find("sensors/photorealistic_lidar")
    assert lidar.get("rings") == "17"
    assert lidar.get("vertical_fov") == "-45,45"
    spec = spawn_fleet.robot_spec("drone")
    x, y, z = (float(v) for v in lidar.get("position").split(","))
    assert z == pytest.approx(spec.base_height + spec.lidar_z)
    ground = controllers(tree)["robot_0_ctrl"].find("sensors/photorealistic_lidar")
    assert ground.get("rings") == str(spawn_fleet.LIDAR_PROFILES["vlp16"].rings)


def test_drone_entity_starts_disarmed_with_the_profile_limits(tmp_path):
    tree = ElementTree.fromstring(mas.generate_argos_xml(drone_config(tmp_path)))
    entity = tree.find("arena/drone[@id='robot_1']")
    flight = entity.find("flight_system")
    spec = spawn_fleet.robot_spec("drone").flight
    assert flight.get("armed") == "false"
    assert float(flight.get("max_xy_velocity")) == spec.sim_velocity_limit_mps
    assert float(flight.get("max_tilt")) == spec.sim_max_tilt_rad


def test_a_drone_on_the_wheel_fusing_estimator_is_refused(tmp_path):
    with pytest.raises(ValueError, match="drift"):
        mas.generate_argos_xml(drone_config(tmp_path, odometry="fast_livo2"))
```

Append to `swarmdeck_ros/src/swarmdeck_bringup/test/test_session_launch.py`:

```python
def test_drones_get_no_nav2():
    source = LAUNCH.read_text()
    skip = "        if robot.flight is not None:\n            continue\n"
    assert skip in source
    assert source.index(skip) < source.index('"/launch/nav.launch.py"')
```

Append to `tests/deployment/test_mgg_launch.py`:

```python
def test_sim_drone_plans_in_aerial_mode_with_its_own_lidar(
    launch_module, monkeypatch, tmp_path
):
    repo = Path(__file__).parents[2]
    monkeypatch.syspath_prepend(str(repo / "adapters/protocol"))
    monkeypatch.syspath_prepend(str(repo / "swarmdeck_ros/src"))
    config = tmp_path / "fleet.yaml"
    config.write_text("""fleet:
  robot_count: 2
  robot_type: bunker
  robot_types:
    robot_1: drone
  odometry_types:
    robot_1: drift
  lidar:
    profile: vlp16
""")
    monkeypatch.setenv("SWARMDECK_CONFIG", str(config))
    spec = importlib.util.spec_from_file_location(
        "mgg_drone_launch", repo / "deploy/mgg/fleet.launch.py"
    )
    fleet_module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(fleet_module)
    planners = [
        node
        for node in fleet_module.generate_launch_description()
        if getattr(node, "package", "") == "mgg_ros"
    ]
    ground, drone = (planner.parameters[-1] for planner in planners)
    assert drone["RobotParams.type"] == "kAerialRobot"
    assert drone["PlanningParams.v_max"] == 3.0
    assert drone["SensorParams.VLP16.fov"][1] == pytest.approx(math.radians(90.0))
    assert "PlanningParams.max_step_height" not in drone
    assert "RobotParams.type" not in ground
    assert ground["SensorParams.VLP16.fov"][1] == pytest.approx(2 * 0.2618)
```

Create `adapters/test/test_adapter_sim_drone_profile.py`:

```python
"""The simulation adapter's per-platform limits for the drone."""

import math


def test_drone_paths_may_climb_and_descend_freely(sim_module):
    limits = sim_module.planning_limits("drone")
    assert limits["max_inclination_rad"] == math.pi / 2.0
    ground = sim_module.planning_limits("scout_mini")
    assert ground["max_inclination_rad"] == math.radians(30.0)
    assert ground["planar_tolerance_m"] == 0.15


def test_the_tilt_guard_is_off_for_the_drone(sim_module):
    # A drone tilts to accelerate; its attitude is not a sign of climbing a wall.
    thresholds = sim_module.sim_tilt_thresholds({})
    assert thresholds["drone"] == {"tilt_limit_deg": 0.0, "tilt_terminal_deg": 0.0}
    assert thresholds["scout_mini"]["tilt_limit_deg"] == 25.0
```

- [ ] **Step 7: Run them to see them fail**

Run: `server/.venv/bin/pytest swarmdeck_ros/src/swarmdeck_sim/test/test_make_argos_session.py swarmdeck_ros/src/swarmdeck_bringup/test/test_session_launch.py adapters/test/test_adapter_sim_drone_profile.py -q && server/.venv/bin/python -m pytest tests/deployment/test_mgg_launch.py -q`
Expected: FAIL (drone controller still has wheels; no skip; no `planning_limits`; `KeyError: 'drone'` in `TERRAIN_LIMITS`).

- [ ] **Step 8: Generate the drone's controller and entity**

In `make_argos_session.py`, add `robot_lidar_spec` to the `from spawn_fleet import (...)` list. Replace the body of `controller_block` from `lidar_z = spec.base_height + spec.lidar_z` down to the final `return lines` with:

```python
    lidar_z = spec.base_height + spec.lidar_z
    camera_z = spec.base_height + spec.camera_z
    vfov_deg = math.degrees(lidar.vfov)
    h_res = 360.0 / lidar.h_samples
    # Four 90-degree faces must cover the extreme elevations at their
    # corners too, where the forward projection is reduced by cos(45°).
    # Keep one pixel of margin for the serialized angle and edge sampling.
    face_width = 512
    face_height = max(
        192, math.ceil(face_width * math.sqrt(2.0) * math.tan(lidar.vfov)) + 1
    )
    if spec.flight is not None:
        # The drone flies through its flight system (a PX4-offboard-shaped
        # actuator) and has no wheels to encode.
        drive_actuators = [
            f'{indent}    <drone_flight_system implementation="default" />',
        ]
        drive_sensors = [
            f'{indent}    <drone_flight_system implementation="default" />',
        ]
    else:
        drive_actuators = [
            f'{indent}    <differential_steering implementation="default" />',
        ]
        drive_sensors = [
            # The encoder noise is what makes wheel odometry worth fusing
            # rather than trusting. The medium dead-reckons Ultra-Fusion's
            # wheel channel from the covered distances this reports.
            f'{indent}    <differential_steering implementation="default"',
            f'{indent}                           vel_noise_range="-0.2:0.2"',
            f'{indent}                           dist_noise_range="-0.02:0.02" />',
        ]
    lines = [
        f'{indent}<swarmdeck_robot_controller id={_attr(rid + "_ctrl")}',
        f"{indent}    library={_attr(LIBRARY)}>",
        f"{indent}  <actuators>",
        *drive_actuators,
        f"{indent}  </actuators>",
        f"{indent}  <sensors>",
        f'{indent}    <positioning implementation="default" />',
        f'{indent}    <photorealistic_lidar implementation="default" medium="pr"',
        f'{indent}                          anchor="origin"',
        f"{indent}                          position={_attr(_vec(spec.lidar_x, 0.0, lidar_z))}",
        f'{indent}                          orientation="0,0,0"',
        f"{indent}                          rings={_attr(lidar.rings)}",
        f"{indent}                          vertical_fov={_attr(_vec(-vfov_deg, vfov_deg))}",
        f'{indent}                          horizontal_resolution={_attr(f"{h_res:.4f}")}',
        f'{indent}                          faces="4"',
        f"{indent}                          face_resolution={_attr(_vec(face_width, face_height))}",
        f"{indent}                          max_range={_attr(_fmt(lidar.range_max))}",
        # A real time-of-flight unit is specified around +/-3 cm. Zero noise
        # hands the scan matcher an accuracy it will never have on hardware.
        f'{indent}                          range_noise_std_dev="0.03"',
        *(
            [
                f"{indent}                          parked_framerate_divider={_attr(parked_lidar_divider)}",
                f"{indent}                          parked_after_ticks={_attr(TICKS_PER_SECOND)}",
            ]
            if parked_lidar_divider
            else []
        ),
        f"{indent}                          framerate_divider={_attr(_divider(lidar.rate))} />",
        f'{indent}    <photorealistic_camera implementation="default" medium="pr"',
        f'{indent}                           anchor="origin"',
        f"{indent}                           position={_attr(_vec(spec.camera_x, 0.0, camera_z))}",
        f'{indent}                           orientation="0,0,0"',
        f"{indent}                           resolution={_attr(_vec(*CAMERA_RESOLUTION))}",
        f"{indent}                           fov={_attr(_fmt(CAMERA_FOV_DEG))}",
        f'{indent}                           near="0.05" far="40"',
        f'{indent}                           modalities="rgb,depth"',
        f"{indent}                           framerate_divider={_attr(_divider(CAMERA_HZ))} />",
        f'{indent}    <imu implementation="default"',
        f'{indent}         gyro_noise_std_dev="0.002" accel_noise_std_dev="0.02"',
        f'{indent}         gyro_bias_walk_std_dev="0.0002" accel_bias_walk_std_dev="0.002" />',
        *drive_sensors,
        # The pose the whole ROS stack navigates on. See the module docstring.
        f"{indent}    <odometry {odometry_attrs} />",
        f"{indent}  </sensors>",
        f"{indent}  <params robot_id={_attr(rid)}",
        f"{indent}          track_gauge={_attr(_fmt(spec.track_gauge))}",
        f'{indent}          max_speed="150.0" />',
        f"{indent}</swarmdeck_robot_controller>",
    ]
    return lines
```

In `generate_argos_xml`, replace the controller loop

```python
    for rid, profile, odom_s in zip(robot_ids, types, odom_specs):
        lines.extend(
            controller_block(
                rid,
                profile,
                robot_spec(profile),
                lidar,
                odom_s,
                parked_lidar_divider=parked_divider,
            )
        )
```

with

```python
    for rid, profile, odom_s in zip(robot_ids, types, odom_specs):
        spec = robot_spec(profile)
        if spec.flight is not None and odom_s.medium == "uf":
            raise ValueError(
                f"{rid} is a {profile}: it has no wheel encoders for "
                f"{odom_s.name}'s wheel channel. Set fleet.odometry_types.{rid}: "
                "drift in the session config."
            )
        robot_lidar = robot_lidar_spec(fleet_cfg, spec)
        if robot_lidar.rings < MIN_LIDAR_RINGS or not math.isclose(
            _divider(robot_lidar.rate) * robot_lidar.rate, TICKS_PER_SECOND
        ):
            raise ValueError(
                f"{rid}'s lidar must have at least {MIN_LIDAR_RINGS} rings and "
                "a rate that divides the 100 Hz tick"
            )
        lines.extend(
            controller_block(
                rid,
                profile,
                spec,
                robot_lidar,
                odom_s,
                parked_lidar_divider=parked_divider,
            )
        )
```

In the robot entity loop, replace

```python
        lines.extend(
            [
                f"    <{entity} id={_attr(rid)}>",
                f"      <body position={_attr(_vec(x, y, z))} "
                f"orientation={_attr(_vec(yaw_deg, 0.0, 0.0))} />",
                f'      <controller config={_attr(rid + "_ctrl")} />',
                f"    </{entity}>",
            ]
        )
```

with

```python
        flight = robot_spec(profile).flight
        lines.extend(
            [
                f"    <{entity} id={_attr(rid)}>",
                f"      <body position={_attr(_vec(x, y, z))} "
                f"orientation={_attr(_vec(yaw_deg, 0.0, 0.0))} />",
                f'      <controller config={_attr(rid + "_ctrl")} />',
                *(
                    # Motors off until the adapter arms it: a landed drone
                    # rests on the ground and draws no battery.
                    [
                        f"      <flight_system max_xy_velocity="
                        f"{_attr(_fmt(flight.sim_velocity_limit_mps))} "
                        f"max_tilt={_attr(_fmt(flight.sim_max_tilt_rad))} "
                        'armed="false" />'
                    ]
                    if flight is not None
                    else []
                ),
                f"    </{entity}>",
            ]
        )
```

- [ ] **Step 9: No Nav2 for drones**

In `session.launch.py`, in the `for i in range(count):` loop, replace

```python
        ns = f"{prefix}{i}"
        robot = robot_spec(types[i])
        actions.append(
```

with

```python
        ns = f"{prefix}{i}"
        robot = robot_spec(types[i])
        # A drone flies EGO-Planner's trajectories (the `drone` service), not
        # Nav2's.
        if robot.flight is not None:
            continue
        actions.append(
```

- [ ] **Step 10: MGG in aerial mode for drones**

In `deploy/mgg/fleet.launch.py` add after `simulation_sensor_overrides`:

```python
def aerial_overrides(spec, sensor_overrides, bounds_min, bounds_max):
    """MGG's aerial mode for a drone: 3D exploration paths, none of the
    ground-only checks (terrain, turn room, departures, unobserved ground)."""
    return {
        "RobotParams.type": "kAerialRobot",
        "PlanningParams.v_max": spec.flight.cruise_mps,
        "PlanningParams.v_homing_max": spec.flight.cruise_mps,
        "PlanningParams.yaw_rate_max": spec.flight.max_yaw_rate_rps,
        "SensorParams.VLP16.center_offset": [spec.lidar_x, 0.0, spec.lidar_z],
        **sensor_overrides,
        "BoundedSpaceParams.Global.min_val": bounds_min,
        "BoundedSpaceParams.Global.max_val": bounds_max,
    }
```

In `generate_launch_description`, change the import to `from swarmdeck_sim.scenario.spawn_fleet import lidar_spec, robot_lidar_spec, robot_types, robot_spec`, delete the two lines `lidar = lidar_spec(fleet)` and `sensor_overrides = simulation_sensor_overrides(lidar)`, and replace the loop body from `spec = robot_spec(platform)` through the closing `)` of `nodes += module.robot_nodes(...)` with:

```python
        spec = robot_spec(platform)
        lidar = robot_lidar_spec(fleet, spec)
        sensor_overrides = simulation_sensor_overrides(lidar)
        bounds_min, bounds_max = global_bounds(config, robot)
        if spec.flight is not None:
            overrides = aerial_overrides(spec, sensor_overrides, bounds_min, bounds_max)
        else:
            initial_ground_reach = mola_initial_ground_reach(spec, lidar)
            terrain = TERRAIN_LIMITS[platform]
            overrides = {
                "SensorParams.VLP16.center_offset": [spec.lidar_x, 0.0, spec.lidar_z],
                **sensor_overrides,
                "PlanningParams.max_ground_height": spec.base_height
                + spec.max_step_height
                + 0.175,
                "PlanningParams.max_step_height": spec.max_step_height,
                "PlanningParams.edge_length_max": initial_ground_reach,
                # The lidar's ground blind radius: the root may hang that far
                # from the first supported vertex at a standing start.
                "hanging_root_edge_length_max": initial_ground_reach,
                "BoundedSpaceParams.Global.min_val": bounds_min,
                "BoundedSpaceParams.Global.max_val": bounds_max,
                "PlanningParams.max_inclination": math.radians(
                    terrain["max_inclination_deg"]
                ),
                "PlanningParams.max_cross_slope": math.radians(
                    MAX_CROSS_SLOPE_DEG.get(platform, DEFAULT_MAX_CROSS_SLOPE_DEG)
                ),
                "PlanningParams.max_footprint_tilt": math.radians(terrain["tilt_deg"]),
                "PlanningParams.max_footprint_step": terrain["step_m"],
                "PlanningParams.viewpoint_clearance_margin": (
                    VIEWPOINT_CLEARANCE_MARGIN_M[platform]
                ),
                "PlanningParams.departure_reverse_allowed": DEPARTURE_REVERSE_ALLOWED[
                    platform
                ],
            }
        nodes += module.robot_nodes(
            robot,
            f"{robot}/odom",
            f"/{robot}/odom",
            f"/{robot}/tf",
            f"/{robot}/tf_static",
            params,
            True,
            i + 1,
            [spec.length, spec.width, 2 * spec.base_height],
            overrides,
            peers=[name for name in names if name != robot],
            robot_poses=robot_poses,
        )
```

- [ ] **Step 11: Adapter limits**

In `adapters/adapter_sim/adapter_sim.py`, add `is_aerial` to the `from spawn_fleet import (...)` list. After `_checked_tilt_limit` add:

```python
def planning_limits(platform: str) -> dict[str, float]:
    """How steep a planner path segment may be for this platform.

    Ground robots accept their own step height or a 30 degree grade. A drone
    flies MGG's 3D paths, which may rise or drop vertically.
    """
    if is_aerial(platform):
        return {"planar_tolerance_m": 0.0, "max_inclination_rad": math.pi / 2.0}
    return {
        "planar_tolerance_m": robot_spec(platform).max_step_height,
        "max_inclination_rad": math.radians(30.0),
    }
```

In `sim_tilt_thresholds`, replace

```python
        if limit is None:
            limit = 35.0 if platform == "spot" else 25.0
        terminal = _sim_tilt_override(fleet_cfg, platform, "tilt_terminal_deg")
        if terminal is None:
            terminal = max(40.0 if platform == "spot" else 30.0, limit)
```

with

```python
        if limit is None:
            # A drone tilts to accelerate: 0 turns its tilt guard off.
            limit = 0.0 if is_aerial(platform) else 35.0 if platform == "spot" else 25.0
        terminal = _sim_tilt_override(fleet_cfg, platform, "tilt_terminal_deg")
        if terminal is None:
            terminal = (
                0.0
                if is_aerial(platform)
                else max(40.0 if platform == "spot" else 30.0, limit)
            )
```

In `build_bridges`, replace the two `"planar_tolerance_m": robot_spec(platform).max_step_height,` / `"max_inclination_rad": math.radians(30.0),` pairs (in `exploration_config` and in `planning_config`) with `**planning_limits(platform),`.

- [ ] **Step 12: Run everything touched**

Run:
```bash
server/.venv/bin/pytest -q
server/.venv/bin/python -m pytest tests/deployment autonomy/tests -q
black --check --diff .
```
Expected: all pass (the new drone tests included).

- [ ] **Step 13: Commit**

```bash
git add swarmdeck_ros/src/swarmdeck_sim/scenario/spawn_fleet.py \
  swarmdeck_ros/src/swarmdeck_sim/scenario/make_argos_session.py \
  swarmdeck_ros/src/swarmdeck_bringup/launch/session.launch.py \
  deploy/mgg/fleet.launch.py adapters/adapter_sim/adapter_sim.py autonomy/peer_mask.py \
  swarmdeck_ros/src/swarmdeck_sim/test/test_spawn_fleet.py \
  swarmdeck_ros/src/swarmdeck_sim/test/test_make_argos_session.py \
  swarmdeck_ros/src/swarmdeck_sim/test/test_argos_bridge_banks.py \
  swarmdeck_ros/src/swarmdeck_sim/test/test_argos_bridge_cliff.py \
  swarmdeck_ros/src/swarmdeck_bringup/test/test_session_launch.py \
  tests/deployment/test_mgg_launch.py adapters/test/test_adapter_sim_drone_profile.py
git commit -m "Add a drone profile with its own lidar, flight system and aerial planner"
```

---

### Task 6: The flight block on the ARGoS wire, the bridge node's flight topics, and the `ARGOS_REF` bump

**Repo:** SwarmDeck `planning-refactor`.

**Files:**
- Modify: `argos/CMakeLists.txt`
- Modify: `argos/controllers/swarmdeck_robot_controller.h`, `.cpp`
- Modify: `argos/loop_functions/swarmdeck_bridge_loop_functions.h`, `.cpp`
- Modify: `swarmdeck_ros/src/swarmdeck_sim/nodes/swarmdeck_argos_bridge.py`
- Modify: `swarmdeck_ros/src/swarmdeck_sim/test/test_argos_bridge_packets.py` (packets end with an empty flight block)
- Create: `swarmdeck_ros/src/swarmdeck_sim/test/test_argos_bridge_flight.py`
- Modify: `deploy/docker/Dockerfile.argos`, `deploy/compose/docker-compose.yml` (`ARGOS_REF`), `docs/architecture/simulation.md`, `deploy/patches/argos/README.md` (the pin they quote)

**Interfaces:**
- Consumes: Task 4's `CDroneFlightSystemEntity::{IsArmed, GetPositionReading, GetOrientationReading}` and `CCI_DroneFlightSystemActuator::{SetTargetPosition, SetTargetYawAngle, Arm, SetOffboardMode}`; Task 5's `proximity_spec` platform geometry, `RobotSpec.flight`, `RobotSpec.lidar_min_range`.
- Produces:
  - Wire: observation magic `SDB3`, each robot ending with `has_flight:u8 [colliding:u8 armed:u8]`; command magic `SDCM2`, each robot ending with `has_flight:u8 [target:4f64 (x, y, z of the origin anchor in the world, yaw) armed:u8]`.
  - Controller: `CSwarmdeckRobotController::{HasFlightSystem(), SetFlightCommand(const CVector3& c_home_target, Real f_home_yaw, bool b_armed)}`.
  - ROS topics per drone (all under `/<robot>/`): subscribes `flight/target_pose` (`geometry_msgs/PoseStamped`, base_link target in `<robot>/odom`) and `flight/arm` (`std_msgs/Bool`); publishes `flight/collision` and `flight/armed` (`std_msgs/Bool`, every exchange), `scan/points_odom` (`sensor_msgs/PointCloud2` x,y,z float32 in `<robot>/odom`, hits beyond `lidar_min_range`) and `scan/origin_odom` (`geometry_msgs/PointStamped`, the lidar origin in `<robot>/odom`, same stamp). All robots' lidar hits nearer than `lidar_min_range` are dropped.
  - Python: `yaw_of_wxyz(qw, qx, qy, qz) -> float`, `odom_target_to_world(target, est_pose, gt_pose, base_height) -> tuple[float, float, float, float]`, `odom_frame_hits(raw: bytes, nav_pose, lidar_x, lidar_z, min_range) -> tuple[np.ndarray, np.ndarray]`, `RobotInterface.flight_command_world() -> tuple | None`.

- [ ] **Step 1: Write the failing Python tests**

Create `swarmdeck_ros/src/swarmdeck_sim/test/test_argos_bridge_flight.py`:

```python
"""The drone's flight block and odom-frame cloud, without ROS or ARGoS."""

import io
import math
import struct
import sys
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "nodes"))
import swarmdeck_argos_bridge as bridge  # noqa: E402


def pose(x, y, z, yaw):
    return (x, y, z, math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)) + (0.0,) * 6


def test_without_drift_the_world_target_is_the_odom_target():
    here = pose(1.0, 2.0, 1.2, 0.3)
    x, y, z, yaw = bridge.odom_target_to_world((4.0, 2.0, 1.5, 0.3), here, here, 0.125)
    assert (x, y, yaw) == (pytest.approx(4.0), pytest.approx(2.0), pytest.approx(0.3))
    # The flight system steers the origin anchor, base_height under base_link.
    assert z == pytest.approx(1.5 - 0.125)


def test_drifted_odometry_keeps_the_target_where_the_drone_sees_it():
    """Odometry believes (0, 0) heading 0; the drone is really at (10, 5)
    heading 90 degrees. A target 2 m ahead in odometry is 2 m ahead in the
    world: (10, 7)."""
    est = pose(0.0, 0.0, 1.0, 0.0)
    truth = pose(10.0, 5.0, 1.0, math.pi / 2)
    x, y, z, yaw = bridge.odom_target_to_world((2.0, 0.0, 1.0, 0.0), est, truth, 0.0)
    assert (x, y, z) == (pytest.approx(10.0), pytest.approx(7.0), pytest.approx(1.0))
    assert yaw == pytest.approx(math.pi / 2)


def raw_hits(rows):
    points = np.zeros(len(rows), dtype=bridge.LIDAR_DTYPE)
    for i, (rng, x, y, z, hit) in enumerate(rows):
        points[i] = (rng, x, y, z, 0, hit)
    return points.tobytes()


def test_odom_cloud_applies_the_mount_and_pose_and_drops_self_returns():
    raw = raw_hits(
        [
            (3.0, 3.0, 0.0, 0.0, 1),  # a wall 3 m ahead of the lidar
            (0.3, 0.0, 0.0, 0.3, 1),  # the drone's own rotor
            (30.0, 30.0, 0.0, 0.0, 0),  # no return
        ]
    )
    nav = pose(1.0, 0.0, 2.0, math.pi / 2)
    points, origin = bridge.odom_frame_hits(raw, nav, 0.0, -0.08, 0.45)
    assert points.shape == (1, 3) and points.dtype == np.float32
    # Heading +y: 3 m ahead of a lidar 0.08 m under base_link.
    assert points[0] == pytest.approx([1.0, 3.0, 1.92], abs=1e-5)
    assert origin == pytest.approx([1.0, 0.0, 1.92])


class Socket:
    def __init__(self, data):
        self.data = io.BytesIO(data)

    def recv(self, count):
        return self.data.read(min(count, 3))


def test_flight_observation_reports_collision_and_arming(monkeypatch):
    robot = NS(pub_collision=Mock(), pub_armed=Mock())
    node = bridge.ArgosBridge.__new__(bridge.ArgosBridge)
    monkeypatch.setattr(bridge, "Bool", lambda data: NS(data=data), raising=False)
    node._read_flight(Socket(struct.pack("<BB", 1, 0)), robot)
    assert robot.pub_collision.publish.call_args.args[0].data is True
    assert robot.pub_armed.publish.call_args.args[0].data is False


def test_commands_carry_a_flight_block_for_drones_only():
    ground = NS(velocity_at=lambda now: (0.1, 0.0), pending_teleport=None, aerial=False)
    drone = NS(
        velocity_at=lambda now: (0.0, 0.0),
        pending_teleport=None,
        aerial=True,
        flight_command_world=lambda: (1.0, 2.0, 0.5, 0.25, True),
    )
    node = NS(robots={"g": ground, "d": drone}, world_reset_pending=False)
    sock = Mock()
    bridge.ArgosBridge._send_commands(node, sock, 7, ["g", "d"], 1.0)
    data = sock.sendall.call_args.args[0]
    assert data[:5] == b"SDCM2"
    body = io.BytesIO(data[13:])
    for expected in ("g", "d"):
        (length,) = struct.unpack("<B", body.read(1))
        assert body.read(length).decode() == expected
        body.read(8 + 1)  # velocity, no teleport
        (has_flight,) = struct.unpack("<B", body.read(1))
        if expected == "g":
            assert has_flight == 0
        else:
            assert has_flight == 1
            assert struct.unpack("<4dB", body.read(33)) == (1.0, 2.0, 0.5, 0.25, 1)
    assert body.read(1) == b"\x00"  # no world reset


def test_a_drone_without_poses_or_target_sends_no_flight_block():
    robot = bridge.RobotInterface.__new__(bridge.RobotInterface)
    robot.flight_target = None
    robot.flight_armed = False
    robot.last_odom_pose = pose(0, 0, 0, 0)
    robot.last_truth_pose = pose(0, 0, 0, 0)
    robot.base_height = 0.125
    assert robot.flight_command_world() is None
    robot.flight_target = (1.0, 0.0, 1.0, 0.0)
    robot.last_truth_pose = None
    assert robot.flight_command_world() is None
```

In `test_argos_bridge_packets.py`, function `packet()`, change the last line of the returned expression from

```python
        + struct.pack("<f", 2.0)
    )
```

to

```python
        + struct.pack("<f", 2.0)
        + b"\x00"  # No flight system.
    )
```

- [ ] **Step 2: Run them to see them fail**

Run: `server/.venv/bin/pytest swarmdeck_ros/src/swarmdeck_sim/test/test_argos_bridge_flight.py swarmdeck_ros/src/swarmdeck_sim/test/test_argos_bridge_packets.py -q`
Expected: FAIL (`AttributeError: module 'swarmdeck_argos_bridge' has no attribute 'odom_target_to_world'`, and the packet tests fail on the extra byte).

- [ ] **Step 3: Implement the bridge node's side**

In `swarmdeck_argos_bridge.py`:

1. In the ROS import block add `PointStamped, PoseStamped` to the `geometry_msgs.msg` import and `Bool` to the `std_msgs.msg` import (`from std_msgs.msg import Bool, String`).
2. Change `OBSERVATION_MAGIC = b"SDB2"` to `OBSERVATION_MAGIC = b"SDB3"` and `COMMAND_MAGIC = b"SDCMD"` to `COMMAND_MAGIC = b"SDCM2"`.
3. After `_base_pose_from_origin` add:

```python
def yaw_of_wxyz(qw: float, qx: float, qy: float, qz: float) -> float:
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def odom_target_to_world(
    target: tuple[float, float, float, float],
    est_pose: tuple[float, ...],
    gt_pose: tuple[float, ...],
    base_height: float,
) -> tuple[float, float, float, float]:
    """A base_link target in the drone's drifting odometry frame, in the world.

    EGO-Planner and the adapter plan in `<robot>/odom`, which drifts from the
    world. The target is kept where the drone sees it: its offset from the
    odometry pose is applied to the true pose, rotated by the yaw drift. The
    result is the origin anchor (base_height under base_link) the ARGoS flight
    system steers.
    """
    est_yaw = yaw_of_wxyz(*est_pose[3:7])
    gt_yaw = yaw_of_wxyz(*gt_pose[3:7])
    drift = gt_yaw - est_yaw
    dx, dy = target[0] - est_pose[0], target[1] - est_pose[1]
    cos_d, sin_d = math.cos(drift), math.sin(drift)
    x = gt_pose[0] + cos_d * dx - sin_d * dy
    y = gt_pose[1] + sin_d * dx + cos_d * dy
    z = gt_pose[2] + (target[2] - est_pose[2]) - base_height
    return x, y, z, target[3] + drift


def odom_frame_hits(
    raw: bytes, nav_pose, lidar_x: float, lidar_z: float, min_range: float
) -> tuple[np.ndarray, np.ndarray]:
    """The scan's returns and the lidar origin in the odometry frame.

    EGO-Planner's rolling map takes an odom-frame cloud with its sensor origin
    (for ray casting free space). Returns nearer than `min_range` are the
    drone's own body and are dropped.
    """
    arr = np.frombuffer(raw, dtype=LIDAR_DTYPE)
    keep = (arr["hit"] != 0) & (arr["range"] >= min_range)
    local = np.column_stack(
        [arr["x"][keep] + lidar_x, arr["y"][keep], arr["z"][keep] + lidar_z]
    ).astype(np.float64)
    qw, qx, qy, qz = (float(v) for v in nav_pose[3:7])
    rotation = np.array(
        [
            [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
            [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
            [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)],
        ]
    )
    translation = np.array(nav_pose[:3], dtype=np.float64)
    points = (local @ rotation.T + translation).astype(np.float32)
    origin = rotation @ np.array([lidar_x, 0.0, lidar_z]) + translation
    return points, origin
```

4. In `proximity_spec`, add two entries to the returned dict:

```python
        "aerial": spec.flight is not None,
        "lidar_min_range": spec.lidar_min_range,
```

5. In `_project_rays`, replace `hit_mask = arr["hit"] != 0` with

```python
    # Returns nearer than the platform's minimum range are its own body.
    hit_mask = (arr["hit"] != 0) & (
        arr["range"] >= getattr(robot, "lidar_min_range", 0.0)
    )
```

6. In `RobotInterface.__init__`, after `self.footprint_half_extents = (...)` add:

```python
        self.aerial = bool(spec.get("aerial", False))
        self.lidar_min_range = float(spec.get("lidar_min_range", 0.0))
        # The drone's latest target, in `<ns>/odom`, as (x, y, z, yaw) of
        # base_link, and whether its motors should run.
        self.flight_target: Optional[tuple] = None
        self.flight_armed = False
        self.last_truth_pose: Optional[tuple] = None
```

and after `self.pub_tf = node.create_publisher(...)` add:

```python
        if self.aerial:
            self.pub_collision = node.create_publisher(
                Bool, f"/{ns}/flight/collision", reliable
            )
            self.pub_armed = node.create_publisher(Bool, f"/{ns}/flight/armed", reliable)
            self.pub_points_odom = node.create_publisher(
                PointCloud2, f"/{ns}/scan/points_odom", reliable
            )
            self.pub_origin_odom = node.create_publisher(
                PointStamped, f"/{ns}/scan/origin_odom", reliable
            )
            node.create_subscription(
                PoseStamped, f"/{ns}/flight/target_pose", self._on_flight_target, reliable
            )
            node.create_subscription(Bool, f"/{ns}/flight/arm", self._on_flight_arm, reliable)
```

and add these methods to `RobotInterface` (after `velocity_at`):

```python
    def _on_flight_target(self, msg) -> None:
        p, q = msg.pose.position, msg.pose.orientation
        self.flight_target = (p.x, p.y, p.z, yaw_of_wxyz(q.w, q.x, q.y, q.z))

    def _on_flight_arm(self, msg) -> None:
        self.flight_armed = bool(msg.data)
        if self.flight_armed and self.flight_target is None and self.last_odom_pose:
            # Armed with nowhere to go: hold where it is.
            pose = self.last_odom_pose
            self.flight_target = (*pose[:3], yaw_of_wxyz(*pose[3:7]))

    def flight_command_world(self):
        """(x, y, z, yaw, armed) for the loop function, or None to keep the last."""
        if (
            self.flight_target is None
            or self.last_odom_pose is None
            or self.last_truth_pose is None
        ):
            return None
        return (
            *odom_target_to_world(
                self.flight_target,
                self.last_odom_pose,
                self.last_truth_pose,
                self.base_height,
            ),
            self.flight_armed,
        )
```

7. In `_read_ground_truth`, after `gt_pose = _base_pose_from_origin(tuple(gt), robot.base_height)` add `robot.last_truth_pose = gt_pose`.
8. In `_read_robot`, after the camera block (`if _read_flag(sock): self._read_camera(...)`) add:

```python
        if _read_flag(sock):
            self._read_flight(sock, robot)
```

and add the method (after `_read_imu`):

```python
    def _read_flight(self, sock, robot: RobotInterface) -> None:
        colliding, armed = struct.unpack("<BB", recv_exact(sock, 2))
        robot.pub_collision.publish(Bool(data=bool(colliding)))
        robot.pub_armed.publish(Bool(data=bool(armed)))
```

9. In `_read_lidar`, after `self._publish_scan(robot, products, demand, scan_stamp, scan_tick_valid)` add:

```python
        if getattr(robot, "aerial", False) and scan_tick_valid:
            self._publish_odom_cloud(robot, raw, scan_tick, scan_stamp)
```

and add the method:

```python
    def _publish_odom_cloud(self, robot: RobotInterface, raw, scan_tick, stamp) -> None:
        """The scan in the odometry frame, with its origin, for EGO-Planner."""
        if robot.pub_points_odom.get_subscription_count() == 0:
            return
        nav_pose = _capture_pose(robot, scan_tick)
        if nav_pose is None:
            return
        points, origin = odom_frame_hits(
            raw, nav_pose, robot.lidar_x, robot.lidar_z, robot.lidar_min_range
        )
        cloud = PointCloud2()
        cloud.header.stamp = stamp
        cloud.header.frame_id = robot.frame_odom
        cloud.height, cloud.width = 1, len(points)
        cloud.fields = LIDAR_POINT_FIELDS[:3]
        cloud.is_bigendian = False
        cloud.point_step, cloud.row_step = 12, 12 * len(points)
        cloud.is_dense = True
        cloud.data = points.tobytes()
        robot.pub_points_odom.publish(cloud)
        marker = PointStamped()
        marker.header.stamp = stamp
        marker.header.frame_id = robot.frame_odom
        marker.point = Point(x=float(origin[0]), y=float(origin[1]), z=float(origin[2]))
        robot.pub_origin_odom.publish(marker)
```

10. In `_send_commands`, after the teleport block (after `robot.pending_teleport = None`) and before the loop ends, add:

```python
            flight = robot.flight_command_world() if getattr(robot, "aerial", False) else None
            if flight is None:
                out += struct.pack("<B", 0)
            else:
                out += struct.pack("<B", 1)
                out += struct.pack("<4d", *flight[:4])
                out += struct.pack("<B", 1 if flight[4] else 0)
```

11. Update the module docstring's wire note: "`SDB3`/`SDCM2` — the flight block was added after `SDB2`; see the loop function."

- [ ] **Step 4: Run the Python tests**

Run: `server/.venv/bin/pytest swarmdeck_ros/src/swarmdeck_sim/test -q`
Expected: all pass.

- [ ] **Step 5: Implement the C++ side**

`argos/CMakeLists.txt`: in `target_link_libraries(swarmdeck_argos ...)` add `argos3plugin_${ARGOS_BUILD_FOR}_drone` after `argos3plugin_${ARGOS_BUILD_FOR}_genericrobot`.

`argos/controllers/swarmdeck_robot_controller.h`: add `class CCI_DroneFlightSystemActuator;` to the forward declarations; in `public:` after `SetVelocity` add:

```cpp
   /** True for a drone: it declares the drone_flight_system actuator */
   bool HasFlightSystem() const { return m_pcFlight != nullptr; }

   /** The drone's target in its home frame and whether its motors run.
    *  Until the first call it holds where it is, disarmed. */
   void SetFlightCommand(const CVector3& c_home_target, Real f_home_yaw, bool b_armed);
```

and in `private:` add:

```cpp
   CCI_DroneFlightSystemActuator* m_pcFlight = nullptr;
   CVector3 m_cFlightTarget;
   Real m_fFlightYaw = 0.0;
   bool m_bArmed = false;
   bool m_bHaveFlightCommand = false;
```

`argos/controllers/swarmdeck_robot_controller.cpp`: add `#include <argos3/plugins/robots/drone/control_interface/ci_drone_flight_system_actuator.h>`; in `Init`, after the wheels lookup:

```cpp
   try {
      m_pcFlight = GetActuator<CCI_DroneFlightSystemActuator>("drone_flight_system");
      m_pcFlight->SetOffboardMode(true);
   }
   catch(CARGoSException&) {
      m_pcFlight = nullptr;
   }
```

replace the first line of `ControlStep` (`if(m_pcWheels == nullptr) return;`) with:

```cpp
   if(m_pcFlight != nullptr) {
      if(m_bHaveFlightCommand) {
         m_pcFlight->SetTargetPosition(m_cFlightTarget);
         m_pcFlight->SetTargetYawAngle(m_fFlightYaw);
      }
      m_pcFlight->Arm(m_bArmed, false);
      return;
   }
   if(m_pcWheels == nullptr) return;
```

add the method:

```cpp
void CSwarmdeckRobotController::SetFlightCommand(const CVector3& c_home_target,
                                                 Real f_home_yaw,
                                                 bool b_armed) {
   m_cFlightTarget = c_home_target;
   m_fFlightYaw = f_home_yaw;
   m_bArmed = b_armed;
   m_bHaveFlightCommand = true;
}
```

and in `Reset()` add `m_bHaveFlightCommand = false; m_bArmed = false;`.

`argos/loop_functions/swarmdeck_bridge_loop_functions.h`: add `class CDroneFlightSystemEntity;` to the `argos` forward declarations and `std::vector<CDroneFlightSystemEntity*> m_vecFlightSystems;` after `m_vecEmbodiedEntities`.

`argos/loop_functions/swarmdeck_bridge_loop_functions.cpp`:

1. Update the wire comment: after the camera line of `robot := ...` add `has_flight:u8 [ colliding:u8 armed:u8 ]`; in `cmd := ...` append `has_flight:u8 [ target:4f64(x,y,z,yaw world) armed:u8 ]`; change the magic paragraph to say "SDB3"/"SDCM2" (the flight block followed "SDB2"/"SDCMD").
2. `#include <argos3/plugins/robots/drone/simulator/drone_flight_system_entity.h>`.
3. Magics: `kObservationMagic[4] = {'S', 'D', 'B', '3'}`, `kCommandMagic[5] = {'S', 'D', 'C', 'M', '2'}`.
4. Before `CSwarmdeckBridgeLoopFunctions::CSwarmdeckBridgeLoopFunctions()` add:

```cpp
namespace {
   /* The drone's flight system works in its home frame, its pose when it was
    * created or last moved. Its readings give the drone in that frame and the
    * body gives it in the world; together they give the home pose, and with
    * it the home-frame target for a world target. */
   void WorldTargetToHome(const CVector3& c_world_target, Real f_world_yaw,
                          const CVector3& c_body_position,
                          const CQuaternion& c_body_orientation,
                          const CDroneFlightSystemEntity& c_flight,
                          CVector3& c_home_target, Real& f_home_yaw) {
      CRadians cBodyYaw, cPitch, cRoll;
      c_body_orientation.ToEulerAngles(cBodyYaw, cPitch, cRoll);
      Real fHomeYaw = cBodyYaw.GetValue() - c_flight.GetOrientationReading().GetZ();
      CVector3 cReading(c_flight.GetPositionReading());
      cReading.RotateZ(CRadians(fHomeYaw));
      CVector3 cHome = c_body_position - cReading;
      c_home_target = c_world_target - cHome;
      c_home_target.RotateZ(CRadians(-fHomeYaw));
      f_home_yaw = f_world_yaw - fHomeYaw;
   }
}

```

5. In `Init`, clear `m_vecFlightSystems` with the others and, after `m_vecEmbodiedEntities.push_back(&cEmbodied);`, add:

```cpp
         m_vecFlightSystems.push_back(
            pcComposable->HasComponent("flight_system")
               ? &pcComposable->GetComponent<CDroneFlightSystemEntity>("flight_system")
               : nullptr);
```

6. In `PostStep`, after the camera block (end of the per-robot loop body) add:

```cpp
      /* --- flight ---------------------------------------------------------- */
      CDroneFlightSystemEntity* pcFlight = m_vecFlightSystems[i];
      UInt8 unHasFlight = (pcFlight != nullptr) ? 1 : 0;
      Append(&unHasFlight, sizeof(unHasFlight));
      if(unHasFlight) {
         /* Contact with anything that is a model, the world mesh included.
          * Resting on the ground is contact too; the adapter judges it by
          * flight state. */
         UInt8 unColliding = pcEmbodied->IsCollidingWithSomething() ? 1 : 0;
         UInt8 unArmed = pcFlight->IsArmed() ? 1 : 0;
         Append(&unColliding, sizeof(unColliding));
         Append(&unArmed, sizeof(unArmed));
      }
```

7. In `HandleCommands`, after the teleport receive block add:

```cpp
      UInt8 unFlightFlag = 0;
      RecvAll(&unFlightFlag, sizeof(unFlightFlag));
      double fFlightTarget[4] = {0, 0, 0, 0};
      UInt8 unArmed = 0;
      if(unFlightFlag) {
         RecvAll(fFlightTarget, sizeof(fFlightTarget));
         RecvAll(&unArmed, sizeof(unArmed));
      }
```

and inside the `if(m_vecRobotIds[r] == strId)` block, after the teleport handling, add:

```cpp
            if(unFlightFlag && m_vecFlightSystems[r] != nullptr) {
               const SAnchor& sOrigin = m_vecEmbodiedEntities[r]->GetOriginAnchor();
               CVector3 cHomeTarget;
               Real fHomeYaw = 0.0;
               WorldTargetToHome(CVector3(fFlightTarget[0], fFlightTarget[1], fFlightTarget[2]),
                                 fFlightTarget[3], sOrigin.Position, sOrigin.Orientation,
                                 *m_vecFlightSystems[r], cHomeTarget, fHomeYaw);
               m_vecControllers[r]->SetFlightCommand(cHomeTarget, fHomeYaw, unArmed != 0);
            }
```

- [ ] **Step 6: Build the SwarmDeck module against the fork**

```bash
cmake -S argos -B /tmp/swarmdeck-argos-drone -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PREFIX_PATH=$HOME/Projects/swarmdeck-lanes/argos-drone/build
cmake --build /tmp/swarmdeck-argos-drone -j8
```

Expected: `libswarmdeck_argos.so` links. If ARGoS is not installed on the workstation, run this step on tuf in Step 8 (the image build compiles the module).

- [ ] **Step 7: Pin the fork**

With the SHA printed at the end of Task 4 (call it `NEWREF`, 8 hex digits): in `deploy/docker/Dockerfile.argos` replace `ARG ARGOS_REF=9e2826f0` with `ARG ARGOS_REF=NEWREF` and extend the comment above it with "drone-scout: the drone's configurable flight limits and arming (Task 4 of the drone scout plan)". In `deploy/compose/docker-compose.yml` replace `ARGOS_REF: "${ARGOS_REF:-9e2826f0}"` with `ARGOS_REF: "${ARGOS_REF:-NEWREF}"`. In `docs/architecture/simulation.md` and `deploy/patches/argos/README.md` replace "currently `9e2826f0`" with "currently `NEWREF`" and add ", the drone's flight limits and arming" to the list of what the pin carries.

- [ ] **Step 8: Build the image on tuf and commit**

```bash
server/.venv/bin/pytest swarmdeck_ros/src/swarmdeck_sim/test -q
black swarmdeck_ros/src/swarmdeck_sim/nodes/swarmdeck_argos_bridge.py swarmdeck_ros/src/swarmdeck_sim/test/test_argos_bridge_flight.py
black --check --diff .
git add argos/CMakeLists.txt argos/controllers argos/loop_functions \
  swarmdeck_ros/src/swarmdeck_sim/nodes/swarmdeck_argos_bridge.py \
  swarmdeck_ros/src/swarmdeck_sim/test/test_argos_bridge_flight.py \
  swarmdeck_ros/src/swarmdeck_sim/test/test_argos_bridge_packets.py \
  deploy/docker/Dockerfile.argos deploy/compose/docker-compose.yml \
  docs/architecture/simulation.md deploy/patches/argos/README.md
git commit -m "Carry drone flight commands and contacts on the ARGoS bridge"
git push tuf planning-refactor
ssh tuf 'cd ~/swarmdeck-ws/swarmdeck && docker build -f deploy/docker/Dockerfile.argos -t swarmdeck-argos:local . 2>&1 | tail -n 5'
```

Expected: the image builds (the fork at `NEWREF`, `apply_steps.py` and `apply_parked_lidar.py` still apply, and `libswarmdeck_argos.so` links against the drone plugin).

---

### Task 7: The setpoint bridge and the `drone` Compose service

**Repo:** SwarmDeck `planning-refactor`.

**Files:**
- Create: `swarmdeck_ros/src/swarmdeck_sim/nodes/drone_setpoint.py`
- Create: `swarmdeck_ros/src/swarmdeck_sim/nodes/drone_setpoint_bridge.py`
- Create: `swarmdeck_ros/src/swarmdeck_sim/test/test_drone_setpoint.py`
- Modify: `deploy/drone/drone.launch.py` (drones from the session config, plus the setpoint bridge)
- Modify: `tests/deployment/test_drone_launch.py`
- Modify: `deploy/compose/docker-compose.yml` (`drone` service)
- Modify: `deploy/simulation_launch.py` (start `drone` when the fleet has one)
- Modify: `server/tests/test_sim_up.py`

**Interfaces:**
- Consumes: EGO's `/<robot>/flight/position_cmd` (`quadrotor_msgs/PositionCommand`, Task 3); the ARGoS bridge's `/<robot>/flight/target_pose` (Task 6); `spawn_fleet.robot_types`, `robot_spec`, `is_aerial`, `FlightSpec` (Task 5).
- Produces:
  - `drone_setpoint`: `SOURCE_ADAPTER = "adapter"`, `SOURCE_EGO = "ego"`, statuses `STATUS_ADAPTER`, `STATUS_EGO`, `STATUS_WAITING`, `STATUS_LOST` (`"adapter"`, `"ego"`, `"waiting"`, `"lost"`), `@dataclass(frozen=True) Setpoint(x, y, z, yaw)`, `@dataclass(frozen=True) EgoCommand(x, y, z, vx, vy, vz, yaw, trajectory_id)`, `class SetpointRelay(lead_s=0.0, timeout_s=0.5)` with `set_source(source, now)`, `adapter_setpoint(setpoint, now)`, `ego_command(command, now)`, `output(now) -> tuple[Setpoint | None, str]`, property `source`.
  - Node topics under `/<robot>/flight/`: subscribes `setpoint_source` (`std_msgs/String`, transient-local), `adapter_setpoint` (`geometry_msgs/PoseStamped` in `<robot>/odom`), `position_cmd`; publishes `target_pose` at 50 Hz and `setpoint_status` (`std_msgs/String`, transient-local, on change). Lead from `--lead-s` (default `SWARMDECK_DRONE_LEAD_S`, else 0.0).
  - `drone.launch.py`: `drone_robots(config: dict, count: int | None = None) -> list[tuple[str, int, RobotSpec]]`, `ego_speed(flight: FlightSpec, override: str | None) -> float`, `setpoint_bridge_process(robot: str)`.
  - Compose service `drone` (profile `argos`, `network_mode: service:sim`, `ipc: service:sim`); `simulation_launch.AERIAL_PLATFORMS = frozenset({"drone"})`.

- [ ] **Step 1: Write the failing relay tests**

Create `swarmdeck_ros/src/swarmdeck_sim/test/test_drone_setpoint.py`:

```python
"""The setpoint relay between EGO-Planner and the simulated drone."""

import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "nodes"))
from drone_setpoint import (  # noqa: E402
    SOURCE_ADAPTER,
    SOURCE_EGO,
    STATUS_ADAPTER,
    STATUS_EGO,
    STATUS_LOST,
    STATUS_WAITING,
    EgoCommand,
    Setpoint,
    SetpointRelay,
)


def command(x, trajectory_id=5, vx=0.0):
    return EgoCommand(x, 0.0, 1.2, vx, 0.0, 0.0, 0.1, trajectory_id)


def test_adapter_setpoints_pass_through():
    relay = SetpointRelay()
    assert relay.output(0.0) == (None, STATUS_ADAPTER)
    relay.adapter_setpoint(Setpoint(1.0, 2.0, 1.2, 0.0), 0.0)
    assert relay.output(0.1) == (Setpoint(1.0, 2.0, 1.2, 0.0), STATUS_ADAPTER)
    # EGO commands are ignored while the adapter owns the drone.
    relay.ego_command(command(9.0), 0.1)
    assert relay.output(0.2)[0] == Setpoint(1.0, 2.0, 1.2, 0.0)


def test_switching_to_ego_waits_for_a_new_trajectory():
    """traj_server repeats its last trajectory's end forever; that end may be
    wherever the drone was before it landed. Only a newer trajectory flies."""
    relay = SetpointRelay()
    relay.adapter_setpoint(Setpoint(0.0, 0.0, 1.2, 0.0), 0.0)
    relay.ego_command(command(30.0, trajectory_id=5), 0.0)
    relay.set_source(SOURCE_EGO, 0.1)
    relay.ego_command(command(30.0, trajectory_id=5), 0.2)
    assert relay.output(0.2) == (Setpoint(0.0, 0.0, 1.2, 0.0), STATUS_WAITING)
    relay.ego_command(command(0.5, trajectory_id=6), 0.3)
    assert relay.output(0.3) == (Setpoint(0.5, 0.0, 1.2, 0.1), STATUS_EGO)
    assert relay.source == SOURCE_EGO


def test_ego_targets_lead_along_the_commanded_velocity():
    relay = SetpointRelay(lead_s=1.0)
    relay.set_source(SOURCE_EGO, 0.0)
    relay.ego_command(command(2.0, vx=5.0), 0.0)
    target, status = relay.output(0.01)
    assert status == STATUS_EGO
    assert target.x == pytest.approx(7.0)


def test_lost_setpoints_hold_the_last_position_without_lead():
    relay = SetpointRelay(lead_s=1.0, timeout_s=0.5)
    relay.set_source(SOURCE_EGO, 0.0)
    relay.ego_command(command(2.0, vx=5.0), 0.0)
    assert relay.output(0.6) == (Setpoint(2.0, 0.0, 1.2, 0.1), STATUS_LOST)
    # A fresh command resumes.
    relay.ego_command(command(2.1, vx=0.0, trajectory_id=6), 0.7)
    assert relay.output(0.7)[1] == STATUS_EGO


def test_non_finite_ego_commands_are_dropped_and_hold_continues():
    relay = SetpointRelay(timeout_s=0.5)
    relay.set_source(SOURCE_EGO, 0.0)
    relay.ego_command(command(2.0), 0.0)
    relay.ego_command(EgoCommand(math.nan, 0.0, 1.2, 0.0, 0.0, 0.0, 0.0, 9), 0.1)
    relay.ego_command(EgoCommand(3.0, 0.0, math.inf, 0.0, 0.0, 0.0, 0.0, 9), 0.2)
    assert relay.output(0.3) == (Setpoint(2.0, 0.0, 1.2, 0.1), STATUS_EGO)
    assert relay.output(0.6) == (Setpoint(2.0, 0.0, 1.2, 0.1), STATUS_LOST)


def test_back_to_the_adapter_hands_over_at_once():
    relay = SetpointRelay()
    relay.set_source(SOURCE_EGO, 0.0)
    relay.ego_command(command(2.0), 0.0)
    relay.adapter_setpoint(Setpoint(1.0, 1.0, 1.0, 0.0), 0.1)
    relay.set_source(SOURCE_ADAPTER, 0.1)
    assert relay.output(0.1) == (Setpoint(1.0, 1.0, 1.0, 0.0), STATUS_ADAPTER)


def test_unknown_source_is_refused():
    with pytest.raises(ValueError):
        SetpointRelay().set_source("px4", 0.0)
```

- [ ] **Step 2: Run them to see them fail**

Run: `server/.venv/bin/pytest swarmdeck_ros/src/swarmdeck_sim/test/test_drone_setpoint.py -q`
Expected: FAIL with `ModuleNotFoundError: No module named 'drone_setpoint'`.

- [ ] **Step 3: Write the relay**

Create `swarmdeck_ros/src/swarmdeck_sim/nodes/drone_setpoint.py`:

```python
"""Which setpoint the simulated drone flies to, and what happens when it stops.

The drone has two sources. The adapter flies it directly while it takes off,
lands or hovers; EGO-Planner flies it along a trajectory, through traj_server's
PositionCommand at about 100 Hz. The relay forwards one of them:

- adapter: its latest setpoint, as sent;
- ego: the latest PositionCommand, led along its velocity by `lead_s` so the
  simulated position controller (proportional on position) does not trail at
  speed. Switching to ego waits for a trajectory newer than any seen before
  the switch, because traj_server keeps repeating its last trajectory's end,
  which can be anywhere the drone flew before. If commands stop for
  `timeout_s`, the drone holds the last commanded position (hover) and the
  status says `lost`.

Non-finite values are never forwarded. No ROS in this module.
"""

from __future__ import annotations

from dataclasses import astuple, dataclass
import math

SOURCE_ADAPTER = "adapter"
SOURCE_EGO = "ego"
STATUS_ADAPTER = "adapter"
STATUS_EGO = "ego"
STATUS_WAITING = "waiting"
STATUS_LOST = "lost"


@dataclass(frozen=True)
class Setpoint:
    x: float
    y: float
    z: float
    yaw: float

    def finite(self) -> bool:
        return all(math.isfinite(value) for value in astuple(self))


@dataclass(frozen=True)
class EgoCommand:
    x: float
    y: float
    z: float
    vx: float
    vy: float
    vz: float
    yaw: float
    trajectory_id: int

    def finite(self) -> bool:
        return all(math.isfinite(value) for value in astuple(self)[:7])


class SetpointRelay:
    def __init__(self, lead_s: float = 0.0, timeout_s: float = 0.5) -> None:
        self._lead_s = max(0.0, float(lead_s))
        self._timeout_s = max(0.05, float(timeout_s))
        self._source = SOURCE_ADAPTER
        self._adapter: Setpoint | None = None
        self._held: Setpoint | None = None
        self._ego: tuple[EgoCommand, float] | None = None
        self._newest_trajectory = -1
        self._gate = -1

    @property
    def source(self) -> str:
        return self._source

    def set_source(self, source: str, now: float) -> None:
        if source not in (SOURCE_ADAPTER, SOURCE_EGO):
            raise ValueError(f"unknown setpoint source {source!r}")
        if source == SOURCE_EGO and self._source != SOURCE_EGO:
            self._gate = self._newest_trajectory
            self._ego = None
        self._source = source

    def adapter_setpoint(self, setpoint: Setpoint, now: float) -> None:
        if setpoint.finite():
            self._adapter = setpoint

    def ego_command(self, command: EgoCommand, now: float) -> None:
        if not command.finite():
            return
        self._newest_trajectory = max(self._newest_trajectory, command.trajectory_id)
        if self._source != SOURCE_EGO or command.trajectory_id <= self._gate:
            return
        self._ego = (command, now)

    def output(self, now: float) -> tuple[Setpoint | None, str]:
        if self._source == SOURCE_ADAPTER:
            self._held = self._adapter
            return self._adapter, STATUS_ADAPTER
        if self._ego is None:
            return self._held, STATUS_WAITING
        command, received = self._ego
        position = Setpoint(command.x, command.y, command.z, command.yaw)
        self._held = position
        if now - received > self._timeout_s:
            return position, STATUS_LOST
        lead = self._lead_s
        return (
            Setpoint(
                command.x + command.vx * lead,
                command.y + command.vy * lead,
                command.z + command.vz * lead,
                command.yaw,
            ),
            STATUS_EGO,
        )
```

- [ ] **Step 4: Run the relay tests**

Run: `server/.venv/bin/pytest swarmdeck_ros/src/swarmdeck_sim/test/test_drone_setpoint.py -q`
Expected: 7 passed.

- [ ] **Step 5: Write the node**

Create `swarmdeck_ros/src/swarmdeck_sim/nodes/drone_setpoint_bridge.py`:

```python
#!/usr/bin/env python3
"""Hand EGO-Planner's PositionCommand (or the adapter's setpoint) to the
simulated drone, through the ARGoS bridge's /<robot>/flight/target_pose.

    python3 drone_setpoint_bridge.py --robot robot_4 [--lead-s 1.0]

Runs in the `drone` container, which has quadrotor_msgs. On real hardware the
same PositionCommand goes to PX4 offboard through MAVROS instead; this node is
the simulation's side of that interface. It keeps the wall clock: EGO-Planner
stamps and times its commands on it.
"""

from __future__ import annotations

import argparse
import os
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from drone_setpoint import EgoCommand, Setpoint, SetpointRelay  # noqa: E402


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--robot", required=True)
    ap.add_argument(
        "--lead-s",
        type=float,
        default=float(os.environ.get("SWARMDECK_DRONE_LEAD_S") or 0.0),
    )
    ap.add_argument("--timeout-s", type=float, default=0.5)
    ap.add_argument("--rate", type=float, default=50.0)
    args = ap.parse_args(argv)

    import math

    import rclpy
    from geometry_msgs.msg import PoseStamped
    from quadrotor_msgs.msg import PositionCommand
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import String

    rclpy.init()
    node = rclpy.create_node(f"{args.robot}_setpoint_bridge")
    relay = SetpointRelay(args.lead_s, args.timeout_s)
    frame = f"{args.robot}/odom"
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pub_target = node.create_publisher(
        PoseStamped, f"/{args.robot}/flight/target_pose", 10
    )
    pub_status = node.create_publisher(
        String, f"/{args.robot}/flight/setpoint_status", latched
    )
    last_status = [None]

    def yaw_of(q) -> float:
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def on_source(msg) -> None:
        try:
            relay.set_source(msg.data, time.monotonic())
        except ValueError as exc:
            node.get_logger().warn(str(exc))

    def on_adapter(msg) -> None:
        p = msg.pose.position
        relay.adapter_setpoint(
            Setpoint(p.x, p.y, p.z, yaw_of(msg.pose.orientation)), time.monotonic()
        )

    def on_command(msg) -> None:
        relay.ego_command(
            EgoCommand(
                msg.position.x,
                msg.position.y,
                msg.position.z,
                msg.velocity.x,
                msg.velocity.y,
                msg.velocity.z,
                msg.yaw,
                int(msg.trajectory_id),
            ),
            time.monotonic(),
        )

    def tick() -> None:
        setpoint, status = relay.output(time.monotonic())
        if setpoint is not None:
            target = PoseStamped()
            target.header.stamp = node.get_clock().now().to_msg()
            target.header.frame_id = frame
            target.pose.position.x = setpoint.x
            target.pose.position.y = setpoint.y
            target.pose.position.z = setpoint.z
            target.pose.orientation.z = math.sin(setpoint.yaw / 2.0)
            target.pose.orientation.w = math.cos(setpoint.yaw / 2.0)
            pub_target.publish(target)
        if status != last_status[0]:
            last_status[0] = status
            pub_status.publish(String(data=status))
            if status == "lost":
                node.get_logger().warn(
                    f"[{args.robot}] no PositionCommand for {args.timeout_s} s; hovering"
                )

    node.create_subscription(
        String, f"/{args.robot}/flight/setpoint_source", on_source, latched
    )
    node.create_subscription(
        PoseStamped, f"/{args.robot}/flight/adapter_setpoint", on_adapter, 10
    )
    node.create_subscription(
        PositionCommand, f"/{args.robot}/flight/position_cmd", on_command, 100
    )
    node.create_timer(1.0 / args.rate, tick)
    node.get_logger().info(f"[{args.robot}] setpoint bridge, lead {args.lead_s} s")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
```

- [ ] **Step 6: Write the failing launch and sim-up tests**

Append to `tests/deployment/test_drone_launch.py`:

```python
def write_config(tmp_path, types):
    config = tmp_path / "fleet.yaml"
    lines = ["fleet:", "  robot_count: 3", "  robot_type: bunker", "  robot_types:"]
    lines += [f"    {robot}: {platform}" for robot, platform in types.items()]
    config.write_text("\n".join(lines) + "\n")
    return config


def test_only_drones_get_ego_in_fleet_order(drone_launch, tmp_path):
    import yaml

    config = yaml.safe_load(write_config(tmp_path, {"robot_2": "drone"}).read_text())
    robots = drone_launch.drone_robots(config)
    assert [(robot, drone_id) for robot, drone_id, _spec in robots] == [("robot_2", 0)]


def test_ego_speed_defaults_to_cruise_and_never_exceeds_max(drone_launch):
    from swarmdeck_sim.scenario.spawn_fleet import robot_spec

    flight = robot_spec("drone").flight
    assert drone_launch.ego_speed(flight, None) == 3.0
    assert drone_launch.ego_speed(flight, "5") == 5.0
    assert drone_launch.ego_speed(flight, "9") == 5.0


def test_each_drone_gets_ego_and_a_setpoint_bridge(drone_launch, tmp_path, monkeypatch):
    monkeypatch.delenv("SWARMDECK_DRONE_ROBOTS", raising=False)
    monkeypatch.setenv(
        "SWARMDECK_CONFIG", str(write_config(tmp_path, {"robot_1": "drone"}))
    )
    nodes = drone_launch.generate_launch_description()
    assert [getattr(n, "executable", None) for n in nodes] == [
        "ego_planner_node",
        "traj_server",
        None,
    ]
    bridge = nodes[2]
    assert bridge.cmd[1].endswith("drone_setpoint_bridge.py")
    assert bridge.cmd[2:] == ["--robot", "robot_1"]
```

Append to `server/tests/test_sim_up.py`:

```python
def test_the_drone_service_starts_only_with_a_drone(tmp_path):
    ground = tmp_path / "ground.yaml"
    ground.write_text("fleet:\n  robot_count: 2\n  robot_prefix: robot_\n")
    spec = launch.build_spec(arguments("--scenario", str(ground), "--drift"), "test")
    assert "drone" not in spec["services"]
    aerial = tmp_path / "aerial.yaml"
    aerial.write_text(
        "fleet:\n  robot_count: 2\n  robot_prefix: robot_\n"
        "  robot_types:\n    robot_1: drone\n"
    )
    spec = launch.build_spec(arguments("--scenario", str(aerial), "--drift"), "test")
    assert "drone" in spec["services"]
    assert "drone" in spec["reset_services"]
    assert "drone:" in Path(spec["compose_files"][-1]).read_text()


def test_the_launcher_knows_every_aerial_platform():
    import sys

    sys.path.insert(0, str(REPO / "swarmdeck_ros/src/swarmdeck_sim/scenario"))
    sys.path.insert(0, str(REPO / "adapters/protocol"))
    from spawn_fleet import ROBOT_PROFILES

    aerial = {name for name, spec in ROBOT_PROFILES.items() if spec.flight is not None}
    assert launch.AERIAL_PLATFORMS == aerial
```

- [ ] **Step 7: Run them to see them fail**

Run: `server/.venv/bin/python -m pytest tests/deployment/test_drone_launch.py -q && server/.venv/bin/pytest server/tests/test_sim_up.py -q`
Expected: FAIL (`AttributeError: ... 'drone_robots'`, `'drone' not in services`).

- [ ] **Step 8: Drive the launch from the session config**

In `deploy/drone/drone.launch.py`, change the imports to

```python
import json
import os
import sys
from pathlib import Path

import yaml
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node
```

add after `BROADCAST_TOPIC`:

```python
ROS_SRC = Path(os.environ.get("SWARMDECK_ROS_SRC", "/app/swarmdeck_ros/src"))
sys.path.insert(0, str(ROS_SRC))
sys.path.insert(0, os.environ.get("SWARMDECK_PROTOCOL_SRC", "/app/adapters/protocol"))
```

add after `ego_nodes`:

```python
def drone_robots(config, count=None):
    """(robot, EGO drone id, spec) for each drone of the session, in fleet
    order. EGO numbers its drones 0..n-1 and each waits for the previous
    one's trajectory at start, so ids follow the drones, not the fleet."""
    from swarmdeck_sim.scenario.spawn_fleet import robot_spec, robot_types

    fleet = config["fleet"]
    count = int(count or fleet.get("robot_count", 4))
    prefix = fleet.get("robot_prefix", "robot_")
    drones = []
    for i, platform in enumerate(robot_types(fleet, count, prefix)):
        spec = robot_spec(platform)
        if spec.flight is not None:
            drones.append((f"{prefix}{i}", len(drones), spec))
    return drones


def ego_speed(flight, override):
    """EGO's speed limit: the platform's cruise speed unless the session asks
    for more, never above its maximum."""
    speed = float(override) if override else flight.cruise_mps
    return min(max(speed, 0.5), flight.max_mps)


def setpoint_bridge_process(robot):
    return ExecuteProcess(
        cmd=[
            "python3",
            str(ROS_SRC / "swarmdeck_sim/nodes/drone_setpoint_bridge.py"),
            "--robot",
            robot,
        ],
        name=f"{robot}_setpoint_bridge",
        output="screen",
    )
```

and replace `generate_launch_description` with:

```python
def generate_launch_description():
    probe_robots = os.environ.get("SWARMDECK_DRONE_ROBOTS")
    if probe_robots:
        # ego_dds_probe.py: EGO alone, no simulator, no setpoint bridge.
        max_vel = float(os.environ.get("SWARMDECK_DRONE_MAX_VEL", "3.0"))
        nodes = []
        for index, robot in enumerate(json.loads(probe_robots)):
            nodes += ego_nodes(robot, index, max_vel, 3.0)
        return LaunchDescription(nodes)
    with open(os.environ.get("SWARMDECK_CONFIG", "/app/configs/4robot.yaml")) as stream:
        config = yaml.safe_load(stream)
    count = os.environ.get("SWARMDECK_ROBOT_COUNT") or None
    override = os.environ.get("SWARMDECK_DRONE_SPEED_MPS") or None
    nodes = []
    for robot, drone_id, spec in drone_robots(config, count):
        speed = ego_speed(spec.flight, override)
        nodes += ego_nodes(robot, drone_id, speed, spec.flight.max_accel_mps2)
        nodes.append(setpoint_bridge_process(robot))
    return LaunchDescription(nodes)
```

In the fixture of `tests/deployment/test_drone_launch.py`, the fake `launch.actions` module already provides `ExecuteProcess`; `test_robots_come_from_the_environment` still covers the probe path.

- [ ] **Step 9: The Compose service and the launcher**

In `deploy/compose/docker-compose.yml`, after the `mgg:` service add:

```yaml
  # EGO-Planner-Swarm and the setpoint bridge for each drone of the fleet
  # (docs/operations/drone-scout.md). Started by sim-up only when the
  # scenario has a drone.
  drone:
    profiles: ["argos"]
    build:
      context: ../..
      dockerfile: deploy/docker/Dockerfile.drone
    image: swarmdeck-drone:local
    network_mode: service:sim
    ipc: service:sim
    environment:
      ROS_DOMAIN_ID: "${SWARMDECK_TEST_DOMAIN:-173}"
      FASTRTPS_DEFAULT_PROFILES_FILE: /app/deploy/dds/fastdds_large_data.xml
      SWARMDECK_CONFIG: "${SWARMDECK_CONFIG:-/app/configs/4robot.yaml}"
      SWARMDECK_ROBOT_COUNT: "${SWARMDECK_ROBOT_COUNT:-}"
      # Lead of the setpoint along EGO's commanded velocity (Task 8 measures it).
      SWARMDECK_DRONE_LEAD_S: "${SWARMDECK_DRONE_LEAD_S:-0.0}"
      # Empty: the drone profile's cruise speed.
      SWARMDECK_DRONE_SPEED_MPS: "${SWARMDECK_DRONE_SPEED_MPS:-}"
    volumes:
      - ../../configs:/app/configs:ro
      - ../drone:/app/deploy/drone:ro
      - ../dds:/app/deploy/dds:ro
      - ../../swarmdeck_ros/src:/app/swarmdeck_ros/src:ro
      - ../../adapters/protocol:/app/adapters/protocol:ro
    command: ["bash", "-lc", "source /opt/ros/jazzy/setup.bash && source /opt/ego/install/setup.bash && exec ros2 launch /app/deploy/drone/drone.launch.py"]
    depends_on:
      sim:
        condition: service_started
    restart: unless-stopped
```

The image needs PyYAML for the launch: in `deploy/docker/Dockerfile.drone`, `deps` stage apt list, add `python3-yaml`.

In `deploy/simulation_launch.py`:
- after `MAX_SIMULATION_PEERS = 4` add

```python
# Platforms that fly (spawn_fleet's profiles with a FlightSpec). The host has
# no simulation package to import; server/tests/test_sim_up.py keeps the two
# in step.
AERIAL_PLATFORMS = frozenset({"drone"})
```

- add `"drone",` to `OPTIONAL_SIMULATION_SERVICES`;
- in `custom_config_overlay`, change `for service in ("server", "sim", "mgg"):` to `for service in ("server", "sim", "mgg", "drone"):`;
- in `build_spec`, after `peers = [f"peer{index}" for index in range(count)]` add

```python
    platforms = platforms_from_config(source, names)
    flying = any(platform in AERIAL_PLATFORMS for platform in platforms.values())
```

  add `*(["drone"] if flying else []),` after `"mgg",` in `services`, and use `"robot_platforms": platforms,` in the returned dict.

- [ ] **Step 10: Document the setpoint interface**

Append to `docs/operations/drone-scout.md`:

```markdown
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
```

- [ ] **Step 11: Run the tests and commit**

```bash
server/.venv/bin/pytest -q
server/.venv/bin/python -m pytest tests/deployment -q
black deploy/drone deploy/simulation_launch.py swarmdeck_ros/src/swarmdeck_sim/nodes/drone_setpoint.py swarmdeck_ros/src/swarmdeck_sim/nodes/drone_setpoint_bridge.py swarmdeck_ros/src/swarmdeck_sim/test/test_drone_setpoint.py tests/deployment/test_drone_launch.py server/tests/test_sim_up.py
black --check --diff .
git add swarmdeck_ros/src/swarmdeck_sim/nodes/drone_setpoint.py \
  swarmdeck_ros/src/swarmdeck_sim/nodes/drone_setpoint_bridge.py \
  swarmdeck_ros/src/swarmdeck_sim/test/test_drone_setpoint.py \
  deploy/drone/drone.launch.py deploy/docker/Dockerfile.drone \
  deploy/compose/docker-compose.yml deploy/simulation_launch.py \
  tests/deployment/test_drone_launch.py server/tests/test_sim_up.py docs/operations/drone-scout.md
git commit -m "Relay EGO-Planner's setpoints to the simulated drone from a drone service"
```

Expected before the commit: all tests pass.

---

### Task 8: The scripted flight check in SubT

**Repo:** SwarmDeck `planning-refactor`.

**Files:**
- Create: `swarmdeck_ros/src/swarmdeck_sim/nodes/drone_flight_check.py`
- Create: `swarmdeck_ros/src/swarmdeck_sim/test/test_drone_flight_check.py`
- Create: `configs/1drone_subt.yaml`
- Modify: `deploy/simulation_launch.py` (`ALIASES["drone_subt"]`)
- Modify: `deploy/compose/docker-compose.yml` (`SWARMDECK_DRONE_LEAD_S` default, after measuring)
- Modify: `docs/operations/drone-scout.md` (how to run the check, results)

**Interfaces:**
- Consumes: Task 6's `/<robot>/flight/{arm,armed,collision}`, `/<robot>/ground_truth`, `/<robot>/odom`, `/<robot>/imu`, `/<robot>/scan/points`, `/<robot>/camera/image`, `/clock`; Task 7's `/<robot>/flight/{setpoint_source,adapter_setpoint,position_cmd,setpoint_status}`.
- Produces: `line_command(start: tuple[float, float], speed: float, length: float, t: float) -> tuple[float, float, float, float, bool]`, `tracking_summary(errors: list[float]) -> dict`, `rate_hz(count: int, span_s: float) -> float`, `SENSOR_RATE_MIN_HZ: dict`, `check_failures(report: dict) -> list[str]`, `main()`; scenario alias `drone_subt` → `configs/1drone_subt.yaml`; the measured default for `SWARMDECK_DRONE_LEAD_S`.

- [ ] **Step 1: Write the failing helper tests**

Create `swarmdeck_ros/src/swarmdeck_sim/test/test_drone_flight_check.py`:

```python
"""Pure parts of the scripted drone flight check."""

import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "nodes"))
import drone_flight_check as check  # noqa: E402


def test_line_command_moves_at_speed_then_stops_at_the_end():
    x, y, vx, vy, done = check.line_command((2.0, 0.0), 5.0, 20.0, 1.0)
    assert (x, y, vx, vy, done) == (7.0, 0.0, 5.0, 0.0, False)
    x, y, vx, vy, done = check.line_command((2.0, 0.0), 5.0, 20.0, 9.0)
    assert (x, vx, done) == (22.0, 0.0, True)


def test_tracking_summary():
    summary = check.tracking_summary([0.1] * 95 + [1.0] * 5)
    assert summary["mean_m"] == pytest.approx(0.145)
    assert summary["p95_m"] == pytest.approx(0.1, abs=0.05)
    assert summary["max_m"] == 1.0
    assert math.isnan(check.tracking_summary([])["mean_m"])


def test_rates_are_per_simulated_second():
    assert check.rate_hz(100, 10.0) == 10.0
    assert check.rate_hz(5, 0.0) == 0.0


def good_report():
    return {
        "takeoff_reached": True,
        "hover": {"drift_m": 0.05, "z_std_m": 0.01},
        "wall": {"collided": True, "max_world_y": 5.3},
        "landed": {"disarmed": True, "height_m": 0.01},
        "rates_hz": {"odom": 10.0, "imu": 10.0, "lidar": 10.0, "camera": 5.0},
    }


def test_a_good_flight_has_no_failures():
    assert check.check_failures(good_report()) == []


@pytest.mark.parametrize(
    "path, value, words",
    [
        (("takeoff_reached",), False, "take-off"),
        (("hover", "drift_m"), 0.5, "hover"),
        (("wall", "collided"), False, "collision"),
        (("wall", "max_world_y"), 6.0, "wall"),
        (("landed", "disarmed"), False, "land"),
        (("rates_hz", "lidar"), 4.0, "lidar"),
    ],
)
def test_each_failure_is_named(path, value, words):
    report = good_report()
    target = report
    for key in path[:-1]:
        target = target[key]
    target[path[-1]] = value
    assert any(words in failure for failure in check.check_failures(report))
```

- [ ] **Step 2: Run them to see them fail**

Run: `server/.venv/bin/pytest swarmdeck_ros/src/swarmdeck_sim/test/test_drone_flight_check.py -q`
Expected: FAIL with `ModuleNotFoundError: No module named 'drone_flight_check'`.

- [ ] **Step 3: Write the check**

Create `swarmdeck_ros/src/swarmdeck_sim/nodes/drone_flight_check.py`:

```python
#!/usr/bin/env python3
"""Fly the simulated drone through a scripted check and report as JSON.

Runs in the `drone` container of a `sim-up --scenario drone_subt` stack (the
drone alone in the SubT hangar, facing the tunnel):

    docker exec swarmdeck-drone-1 bash -lc 'source /opt/ros/jazzy/setup.bash \
      && source /opt/ego/install/setup.bash \
      && python3 /app/swarmdeck_ros/src/swarmdeck_sim/nodes/drone_flight_check.py \
         --robot robot_0 --speeds 3 5'

Phases: arm and take off to 1.2 m; hover 5 s; for each speed, a straight
PositionCommand line through the gate into the tunnel (the setpoint bridge in
`ego` mode, with its configured lead) and back; into the hangar wall at 1 m/s
(a crash must be reported); land and disarm. Sensor rates are counted per
simulated second. Coordinates are the drone's odometry frame, which starts at
its spawn pose (world x = -14.5, y = 0, facing +x); the hangar wall is at
world y = +5.5.

Exit status 0 when every check passes, 2 otherwise. Tracking error is
reported, not gated.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time

import numpy as np

TAKEOFF_HEIGHT_M = 1.2
HOVER_DRIFT_MAX_M = 0.2
HOVER_Z_STD_MAX_M = 0.05
WALL_WORLD_Y = 5.5
WALL_PENETRATION_MAX_M = 0.05
LANDED_HEIGHT_MAX_M = 0.05
# Nominal rates: every exchange (10 Hz) for odometry, IMU and lidar, 5 Hz for
# the camera; 90 % of it is healthy.
SENSOR_RATE_MIN_HZ = {"odom": 9.0, "imu": 9.0, "lidar": 9.0, "camera": 4.5}
LINE_START = (2.0, 0.0)  # odom: world x = -12.5, in front of the gate
LINE_LENGTH_M = 24.0  # to world x = 11.5, inside the first tunnel tile


def line_command(start, speed, length, t):
    """(x, y, vx, vy, done): a constant-speed line along +x, then a stop."""
    travelled = speed * t
    if travelled >= length:
        return start[0] + length, start[1], 0.0, 0.0, True
    return start[0] + travelled, start[1], speed, 0.0, False


def tracking_summary(errors):
    if not errors:
        nan = float("nan")
        return {"mean_m": nan, "p95_m": nan, "max_m": nan, "samples": 0}
    values = np.asarray(errors, dtype=float)
    return {
        "mean_m": float(values.mean()),
        "p95_m": float(np.percentile(values, 95)),
        "max_m": float(values.max()),
        "samples": int(values.size),
    }


def rate_hz(count, span_s):
    return count / span_s if span_s > 0.0 else 0.0


def check_failures(report):
    failures = []
    if not report["takeoff_reached"]:
        failures.append("take-off height not reached")
    hover = report["hover"]
    if not hover["drift_m"] <= HOVER_DRIFT_MAX_M:
        failures.append(f"hover drifted {hover['drift_m']:.2f} m")
    if not hover["z_std_m"] <= HOVER_Z_STD_MAX_M:
        failures.append(f"hover height varied by {hover['z_std_m']:.3f} m")
    wall = report["wall"]
    if not wall["collided"]:
        failures.append("no collision reported at the hangar wall")
    if not wall["max_world_y"] <= WALL_WORLD_Y + WALL_PENETRATION_MAX_M:
        failures.append(f"passed the wall to y = {wall['max_world_y']:.2f}")
    landed = report["landed"]
    if not (landed["disarmed"] and landed["height_m"] <= LANDED_HEIGHT_MAX_M):
        failures.append("did not land and disarm")
    for sensor, minimum in SENSOR_RATE_MIN_HZ.items():
        rate = report["rates_hz"][sensor]
        if not rate >= minimum:
            failures.append(f"{sensor} at {rate:.1f} Hz < {minimum}")
    return failures


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--robot", default="robot_0")
    ap.add_argument("--speeds", type=float, nargs="+", default=[3.0, 5.0])
    args = ap.parse_args(argv)

    import rclpy
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry
    from quadrotor_msgs.msg import PositionCommand
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import Image, Imu, PointCloud2
    from std_msgs.msg import Bool, String

    rclpy.init()
    node = rclpy.create_node("drone_flight_check")
    r = args.robot
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pub_source = node.create_publisher(String, f"/{r}/flight/setpoint_source", latched)
    pub_setpoint = node.create_publisher(PoseStamped, f"/{r}/flight/adapter_setpoint", 10)
    pub_arm = node.create_publisher(Bool, f"/{r}/flight/arm", 10)
    pub_command = node.create_publisher(PositionCommand, f"/{r}/flight/position_cmd", 10)
    state = {
        "odom": None,
        "truth": None,
        "collided": False,
        "armed": False,
        "sim": 0.0,
        "counts": {"odom": 0, "imu": 0, "lidar": 0, "camera": 0},
    }

    def on_odom(msg):
        p = msg.pose.pose.position
        state["odom"] = (p.x, p.y, p.z, msg.twist.twist.linear.z)
        state["counts"]["odom"] += 1

    def on_truth(msg):
        p = msg.pose.pose.position
        state["truth"] = (p.x, p.y, p.z)

    def counter(name):
        def count(_msg):
            state["counts"][name] += 1

        return count

    node.create_subscription(Odometry, f"/{r}/odom", on_odom, 10)
    node.create_subscription(Odometry, f"/{r}/ground_truth", on_truth, 10)
    node.create_subscription(
        Bool,
        f"/{r}/flight/collision",
        lambda m: state.__setitem__("collided", state["collided"] or m.data),
        10,
    )
    node.create_subscription(
        Bool, f"/{r}/flight/armed", lambda m: state.__setitem__("armed", m.data), 10
    )
    node.create_subscription(Imu, f"/{r}/imu", counter("imu"), 10)
    node.create_subscription(PointCloud2, f"/{r}/scan/points", counter("lidar"), 10)
    node.create_subscription(
        Image, f"/{r}/camera/image", counter("camera"), qos_profile_sensor_data
    )
    node.create_subscription(
        Clock,
        "/clock",
        lambda m: state.__setitem__("sim", m.clock.sec + m.clock.nanosec * 1e-9),
        10,
    )

    def spin_for(seconds, until=None):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.01)
            if until is not None and until():
                return True
        return False

    def setpoint(x, y, z):
        msg = PoseStamped()
        msg.header.frame_id = f"{r}/odom"
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = x, y, z
        msg.pose.orientation.w = 1.0
        pub_setpoint.publish(msg)

    def hold(x, y, z, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            setpoint(x, y, z)
            spin_for(0.05)

    spin_for(20.0, until=lambda: state["odom"] is not None and state["truth"])
    if state["odom"] is None:
        print(json.dumps({"error": f"no odometry on /{r}/odom"}))
        return 2
    x0, y0, z0, _ = state["odom"]
    cruise_z = z0 + TAKEOFF_HEIGHT_M
    sim_start = state["sim"]
    for name in state["counts"]:
        state["counts"][name] = 0
    pub_source.publish(String(data="adapter"))
    setpoint(x0, y0, cruise_z)
    pub_arm.publish(Bool(data=True))
    report = {"robot": r, "speeds": {}}
    reached = False
    end = time.monotonic() + 15.0
    while time.monotonic() < end and not reached:
        setpoint(x0, y0, cruise_z)
        spin_for(0.05)
        reached = abs(state["odom"][2] - cruise_z) < 0.1
    report["takeoff_reached"] = reached

    samples = []
    end = time.monotonic() + 5.0
    while time.monotonic() < end:
        setpoint(x0, y0, cruise_z)
        spin_for(0.05)
        samples.append(state["odom"][:3])
    xy = np.asarray([s[:2] for s in samples])
    report["hover"] = {
        "drift_m": float(np.max(np.hypot(xy[:, 0] - x0, xy[:, 1] - y0))),
        "z_std_m": float(np.std([s[2] for s in samples])),
    }

    trajectory = 0
    for speed in args.speeds:
        hold(*LINE_START, cruise_z, 6.0)
        trajectory += 1
        pub_source.publish(String(data="ego"))
        start = time.monotonic()
        errors = []
        done = False
        while not done:
            t = time.monotonic() - start
            x, y, vx, vy, done = line_command(LINE_START, speed, LINE_LENGTH_M, t)
            command = PositionCommand()
            command.header.stamp = node.get_clock().now().to_msg()
            command.position.x, command.position.y, command.position.z = x, y, cruise_z
            command.velocity.x, command.velocity.y = vx, vy
            command.trajectory_id = trajectory
            pub_command.publish(command)
            spin_for(0.01)
            if t > 1.0 and not done:
                ox, oy = state["odom"][:2]
                errors.append(math.hypot(ox - x, oy - y))
        report["speeds"][str(speed)] = tracking_summary(errors)
        end_x = LINE_START[0] + LINE_LENGTH_M
        setpoint(end_x, LINE_START[1], cruise_z)
        pub_source.publish(String(data="adapter"))
        hold(end_x, LINE_START[1], cruise_z, 3.0)
        hold(*LINE_START, cruise_z, 12.0)

    hold(x0, y0, cruise_z, 8.0)
    state["collided"] = False
    max_y = -math.inf
    end = time.monotonic() + 15.0
    while time.monotonic() < end:
        setpoint(x0, y0 + 7.0, cruise_z)
        spin_for(0.05)
        max_y = max(max_y, state["truth"][1])
    report["wall"] = {"collided": state["collided"], "max_world_y": max_y}
    hold(x0, y0, cruise_z, 10.0)

    z = cruise_z
    while z > z0 - 0.3:
        z -= 0.3 * 0.05
        setpoint(x0, y0, z)
        spin_for(0.05)
    hold(x0, y0, z0 - 0.3, 2.0)
    pub_arm.publish(Bool(data=False))
    spin_for(3.0)
    report["landed"] = {
        "disarmed": not state["armed"],
        "height_m": float(state["odom"][2] - z0),
    }
    span = state["sim"] - sim_start
    report["rates_hz"] = {
        name: rate_hz(count, span) for name, count in state["counts"].items()
    }
    report["sim_span_s"] = span
    failures = check_failures(report)
    report["failures"] = failures
    print(json.dumps(report, indent=2))
    node.destroy_node()
    rclpy.try_shutdown()
    return 2 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
```

- [ ] **Step 4: Run the helper tests**

Run: `server/.venv/bin/pytest swarmdeck_ros/src/swarmdeck_sim/test/test_drone_flight_check.py -q`
Expected: 10 passed.

- [ ] **Step 5: Add the drone-only SubT scenario**

Create `configs/1drone_subt.yaml`:

```yaml
# SwarmDeck session config: the drone alone in the DARPA SubT Finals hangar,
# for the scripted flight check (swarmdeck_sim/nodes/drone_flight_check.py).
# It starts where robot_0 of 4robot_subt_finals.yaml stands, centred on the
# gate at y = 0 and facing the tunnel (+x).
name: 1drone_subt
seed: 20260801
world: subt_finals

fleet:
  robot_count: 1
  robot_prefix: robot_
  robot_type: drone
  # The drone has no wheels for Fast-LIVO2's wheel channel.
  odometry: drift
  floodlight: true
  lidar:
    profile: os1_32

map:
  start_poses:
    robot_0: {x: -14.5, y: 0.0, z: 0.05, yaw: 0.0}

alerts:
  unattended_threshold_s: 45
  nav_failure: true
  adapter_disconnect: true

video:
  width: 640
  height: 480
  fps: 15

recording:
  enabled: false
  output_dir: sessions
```

In `deploy/simulation_launch.py`, `ALIASES`, add `"drone_subt": "configs/1drone_subt.yaml",`.

- [ ] **Step 6: Run the check on tuf with no lead, then with lead**

```bash
black swarmdeck_ros/src/swarmdeck_sim/nodes/drone_flight_check.py swarmdeck_ros/src/swarmdeck_sim/test/test_drone_flight_check.py
git add swarmdeck_ros/src/swarmdeck_sim/nodes/drone_flight_check.py \
  swarmdeck_ros/src/swarmdeck_sim/test/test_drone_flight_check.py \
  configs/1drone_subt.yaml deploy/simulation_launch.py
git commit -m "Check the simulated drone's flight, crash detection and sensors in SubT"
git push tuf planning-refactor
ssh tuf 'cd ~/swarmdeck-ws/swarmdeck && SWARMDECK_DRONE_LEAD_S=0 ./scripts/sim-up --scenario drone_subt --render gpu --odometry drift'
```

Wait for the stack (`docker logs swarmdeck-sim-1 2>&1 | grep "ARGoS connected"`), confirm the real-time factor (`server/.venv/bin/python scripts/profile_stack.py` on tuf, or `ros2 topic hz /clock` in the sim container: 10 Hz of `/clock` = real time), then:

```bash
ssh tuf "docker exec swarmdeck-drone-1 bash -lc 'source /opt/ros/jazzy/setup.bash && source /opt/ego/install/setup.bash && python3 /app/swarmdeck_ros/src/swarmdeck_sim/nodes/drone_flight_check.py --robot robot_0 --speeds 3 5'" | tee /tmp/drone-check-lead0.json
ssh tuf 'cd ~/swarmdeck-ws/swarmdeck && ./scripts/sim-up --down && SWARMDECK_DRONE_LEAD_S=1.0 ./scripts/sim-up --scenario drone_subt --render gpu --odometry drift'
ssh tuf "docker exec swarmdeck-drone-1 bash -lc 'source /opt/ros/jazzy/setup.bash && source /opt/ego/install/setup.bash && python3 /app/swarmdeck_ros/src/swarmdeck_sim/nodes/drone_flight_check.py --robot robot_0 --speeds 3 5'" | tee /tmp/drone-check-lead1.json
ssh tuf 'cd ~/swarmdeck-ws/swarmdeck && ./scripts/sim-up --down'
```

Expected: both runs exit 0 (take-off, hover, wall collision reported and the wall held, landed and disarmed, sensor rates). With `lead_s = 0` the Jolt position controller (proportional gain 1 on position) trails by about the speed in metres; `lead_s = 1.0` (1/gain) should cut the tracking error. A run that fails a gated check is a defect in Tasks 4–7: debug it (superpowers:systematic-debugging) before continuing.

- [ ] **Step 7: Choose the lead and record**

"Too large" is a p95 tracking error above 0.5 m at 5 m/s (the drone's width, and EGO's clearance `optimization/dist0`). Set the default of `SWARMDECK_DRONE_LEAD_S` in the `drone` service of `deploy/compose/docker-compose.yml` to the lead whose 5 m/s p95 is lower (`"${SWARMDECK_DRONE_LEAD_S:-1.0}"` if the lead wins). In `docs/operations/drone-scout.md` add a "Scripted flight check" section with the `docker exec` command above, and one measurement row per run: date, SwarmDeck commit, `ARGOS_REF`, lead, "scripted check, SubT hangar/tunnel", then take-off, hover drift, wall max y, landed, the 3 and 5 m/s mean/p95/max tracking error, and the four sensor rates. Then:

```bash
git add deploy/compose/docker-compose.yml docs/operations/drone-scout.md
git commit -m "Lead the drone's setpoints by the measured amount and record the flight check"
```

---

## Phase C — Delivery step 2: EGO-Planner packaged

### Task 9: EGO's SwarmDeck interface: a namespaced 3D goal, cancel, and its FSM state

**Repo:** EGO fork `~/Projects/ego-planner-swarm`, branch `swarmdeck`; then SwarmDeck `planning-refactor` (pin).

**Files (EGO fork):**
- Modify: `src/planner/plan_manage/include/ego_planner/ego_replan_fsm.h`
- Modify: `src/planner/plan_manage/src/ego_replan_fsm.cpp`
- Modify: `src/planner/plan_manage/CMakeLists.txt`, `src/planner/plan_manage/package.xml`

**Files (SwarmDeck):** `deploy/docker/Dockerfile.drone` (`EGO_REV`), `docs/operations/drone-scout.md`.

**Interfaces:**
- Consumes: upstream `EGOReplanFSM` (`waypointCallback`, `planNextWaypoint`, `changeFSMExecState`, `execFSMCallback`).
- Produces (topics relative to the planner node's namespace `/<robot>/ego`):
  - `goal` (`geometry_msgs/PoseStamped`, odom frame): any finite x, y, **z** (upstream forced z = 1.0 and refused z < −0.1, which rules out pits); a new goal is taken in any state without blocking the executor (upstream spun inside the callback until `EXEC_TRAJ`, which never came while a plan kept failing), and restores the configured fail-safe.
  - `cancel` (`std_msgs/Empty`): drop the target, back to `WAIT_TARGET`.
  - `planning/fsm_state` (`std_msgs/String`, transient-local, depth 1): the state name (`INIT`, `WAIT_TARGET`, `GEN_NEW_TRAJ`, `REPLAN_TRAJ`, `EXEC_TRAJ`, `EMERGENCY_STOP`, `SEQUENTIAL_START`) on every change and once a second.
  - SwarmDeck consumers: `adapters/ego_route.py` (Task 13) reads these state names; `adapters/adapter_sim/drone_bridge.py` (Task 15) publishes `goal` and `cancel`.

- [ ] **Step 1: Declare the new members**

In `ego_replan_fsm.h`, add `#include "std_msgs/msg/string.hpp"` after `#include "std_msgs/msg/empty.hpp"`. After `bool enable_fail_safe_;` add:

```cpp
    bool configured_fail_safe_;
```

After `rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr trigger_sub_;` add:

```cpp
    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr cancel_sub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr fsm_state_pub_;
```

After `void printFSMExecState();` add:

```cpp
    /* SwarmDeck: the FSM state, for the adapter to follow a goal */
    void publishFSMState();
    void cancelCallback(const std::shared_ptr<const std_msgs::msg::Empty> &msg);
```

- [ ] **Step 2: Implement them**

In `ego_replan_fsm.cpp`, `init`:
- after `node_->get_parameter("fsm/fail_safe", enable_fail_safe_);` add `configured_fail_safe_ = enable_fail_safe_;`;
- after `data_disp_pub_ = node_->create_publisher<...>("planning/data_display", 100);` add

```cpp
    fsm_state_pub_ = node_->create_publisher<std_msgs::msg::String>(
        "planning/fsm_state", rclcpp::QoS(1).transient_local());
```

- in the `MANUAL_TARGET` branch replace `"/move_base_simple/goal",` with `"goal",` and after that subscription add

```cpp
      cancel_sub_ = node_->create_subscription<std_msgs::msg::Empty>(
          "cancel",
          1,
          [this](const std::shared_ptr<const std_msgs::msg::Empty> &msg)
          {
            this->cancelCallback(msg);
          });
```

In `planNextWaypoint`, replace

```cpp
      /*** FSM状态转换 ***/
      if (exec_state_ == WAIT_TARGET)
        changeFSMExecState(GEN_NEW_TRAJ, "TRIG");
      else
      {
        while (exec_state_ != EXEC_TRAJ)
        {
          rclcpp::spin_some(node_);
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        changeFSMExecState(REPLAN_TRAJ, "TRIG");
      }
```

with

```cpp
      /*** FSM state change (SwarmDeck: never block the executor) ***/
      enable_fail_safe_ = configured_fail_safe_;
      if (exec_state_ == INIT)
      {
        // WAIT_TARGET takes the target once odometry has arrived.
      }
      else if (exec_state_ == EXEC_TRAJ)
        changeFSMExecState(REPLAN_TRAJ, "TRIG");
      else
        changeFSMExecState(GEN_NEW_TRAJ, "TRIG");
```

Replace the body of `waypointCallback` with:

```cpp
    const auto &p = msg->pose.position;
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
      return;

    cout << "Triggered!" << endl;

    init_pt_ = odom_pos_;
    have_trigger_ = true;

    planNextWaypoint(Eigen::Vector3d(p.x, p.y, p.z));
```

In `changeFSMExecState`, after the `cout << "[" + pos_call + "]: from " ...` line add:

```cpp
    if (int(new_state) != pre_s)
      publishFSMState();
```

In `execFSMCallback`, inside `if (fsm_num == 100) {`, after `printFSMExecState();` add `publishFSMState();`.

After `printFSMExecState()` add:

```cpp
  void EGOReplanFSM::publishFSMState()
  {
    static const string state_str[7] = {"INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "REPLAN_TRAJ", "EXEC_TRAJ", "EMERGENCY_STOP", "SEQUENTIAL_START"};
    std_msgs::msg::String msg;
    msg.data = state_str[int(exec_state_)];
    fsm_state_pub_->publish(msg);
  }

  void EGOReplanFSM::cancelCallback(const std::shared_ptr<const std_msgs::msg::Empty> &)
  {
    have_target_ = false;
    if (exec_state_ != INIT)
      changeFSMExecState(WAIT_TARGET, "CANCEL");
  }
```

Add `#include <cmath>` at the top of `ego_replan_fsm.cpp`.

- [ ] **Step 3: Declare the dependency**

In `src/planner/plan_manage/CMakeLists.txt` add `find_package(std_msgs REQUIRED)` after `find_package(rclcpp REQUIRED)`, and add `std_msgs` to the `ament_target_dependencies(ego_planner_node ...)` list. In `src/planner/plan_manage/package.xml` add `<depend>std_msgs</depend>` after `<depend>rclcpp</depend>`.

- [ ] **Step 4: Build on tuf**

Run from the fork: `/tmp/ego-fork/tuf-run.sh build`
Expected: every package finished, no new warnings in `plan_manage` (the packages build with `-Wall -Wextra -Wpedantic`).

- [ ] **Step 5: Commit, push and pin**

```bash
cd ~/Projects/ego-planner-swarm
git add src/planner/plan_manage
git commit -m "Take 3D goals and cancels on namespaced topics and publish the FSM state"
git push origin swarmdeck
git rev-parse HEAD
```

In SwarmDeck, set `ARG EGO_REV=` in `deploy/docker/Dockerfile.drone` to the printed SHA.

- [ ] **Step 6: Smoke-test the interface on tuf**

The probe's default goal topic is now `/<robot>/ego/goal`:

```bash
cd ~/Projects/swarmdeck
server/.venv/bin/python -m pytest tests/deployment/test_drone_image.py -q
git add deploy/docker/Dockerfile.drone
git commit -m "Pin EGO-Planner with SwarmDeck's goal, cancel and FSM-state topics"
git push tuf planning-refactor
ssh tuf 'cd ~/swarmdeck-ws/swarmdeck && docker build -f deploy/docker/Dockerfile.drone -t swarmdeck-drone:local . >/dev/null && docker run --rm -e SWARMDECK_DRONE_ROBOTS="[\"robot_0\"]" -e FASTRTPS_DEFAULT_PROFILES_FILE=/app/deploy/dds/fastdds_large_data.xml swarmdeck-drone:local bash -lc "source /opt/ros/jazzy/setup.bash && source /opt/ego/install/setup.bash && (ros2 launch /app/deploy/drone/drone.launch.py > /tmp/launch.log 2>&1 &) && sleep 8 && (timeout 70 ros2 topic echo /robot_0/ego/planning/fsm_state std_msgs/msg/String > /tmp/fsm.log &) && python3 /app/deploy/drone/ego_dds_probe.py --robot robot_0 --duration 60; sort /tmp/fsm.log | uniq -c"'
```

Expected: the probe report with `legs` ≥ 4 (goals on the namespaced topic are flown) and the FSM log listing `data: EXEC_TRAJ`, `data: WAIT_TARGET` (or `REPLAN_TRAJ`) lines. Add a measurement row to `docs/operations/drone-scout.md` ("probe on the SwarmDeck interface", the probe numbers) and commit it with message "Record the EGO interface smoke test".

---

### Task 10: The rolling grid map

**Repo:** EGO fork, branch `swarmdeck`; then SwarmDeck `planning-refactor` (launch parameters, probe, pin).

**Files (EGO fork):**
- Create: `src/planner/plan_env/include/plan_env/rolling_window.h`
- Replace: `src/planner/plan_env/include/plan_env/grid_map.h`, `src/planner/plan_env/src/grid_map.cpp`
- Create: `src/planner/plan_env/test/test_rolling_window.cpp`, `src/planner/plan_env/test/test_grid_map_rolling.cpp`
- Modify: `src/planner/plan_env/CMakeLists.txt`, `src/planner/plan_env/package.xml`

**Files (SwarmDeck):** `deploy/drone/drone.launch.py`, `deploy/drone/ego_dds_probe.py`, `tests/deployment/test_drone_launch.py`, `deploy/docker/Dockerfile.drone` (`EGO_REV`), `docs/operations/drone-scout.md`.

**Interfaces:**
- Consumes: the only `GridMap` members used outside `plan_env` (checked with `grep -rn "grid_map_->\|map->" src/planner`): `initMap(rclcpp::Node::SharedPtr)`, `getInflateOccupancy(Eigen::Vector3d)` (callers treat any non-zero value, including −1 outside the map, as occupied), `getResolution()`, `getOdomDepthTimeout()`, and `GridMap::Ptr`.
- Produces:
  - `class RollingWindow` (header-only): `RollingWindow(double resolution, const Eigen::Vector3i& size)`, `resolution()`, `size()`, `cells()`, `minIndex()`, `maxIndex()`, `indexOf(const Eigen::Vector3d&)`, `centerOf(const Eigen::Vector3i&)`, `contains(...)` (index or position), `clamp(...)`, `address(...)`, `minBound()`, `maxBound()`, `recenter(const Eigen::Vector3d&) -> std::vector<RollingWindow::Box>` (`Box = std::pair<Eigen::Vector3i, Eigen::Vector3i>`, inclusive).
  - `GridMap`: `using OccupancyValue = float`, `recenter(const Eigen::Vector3d&)`, `inputCloud(const std::vector<Eigen::Vector3d>& points, const Eigen::Vector3d& sensor_origin)`, `bufferCells()`, `windowMin()`, `windowMax()`, plus the members above. Parameters `grid_map/window_size_{x,y,z}` (default 24, 24, 8 m), `grid_map/resolution` (0.1); `grid_map/map_size_*` still declared and ignored. Topics `grid_map/odom` (recentres), `grid_map/cloud` + `grid_map/cloud_origin` (exact-time pair, odom frame). The depth-image inputs of upstream are removed: SwarmDeck feeds lidar only.
  - SwarmDeck remap `grid_map/cloud_origin` → `/<robot>/scan/origin_odom` (Task 6 publishes it).

- [ ] **Step 1: Write the failing window tests**

Create `src/planner/plan_env/test/test_rolling_window.cpp`:

```cpp
// The rolling window's index arithmetic (SwarmDeck drone scout design §3.3).

#include <gtest/gtest.h>

#include <set>

#include "plan_env/rolling_window.h"

namespace {

std::set<std::size_t> addresses(const RollingWindow& w, int x_from, int x_to) {
  std::set<std::size_t> out;
  for (int x = x_from; x <= x_to; ++x)
    for (int y = w.minIndex()(1); y <= w.maxIndex()(1); ++y)
      for (int z = w.minIndex()(2); z <= w.maxIndex()(2); ++z)
        out.insert(w.address(Eigen::Vector3i(x, y, z)));
  return out;
}

TEST(RollingWindow, EveryVoxelInsideHasItsOwnAddress) {
  RollingWindow w(0.1, Eigen::Vector3i(4, 5, 3));
  w.recenter(Eigen::Vector3d(-1.23, 7.8, 0.4));
  const std::set<std::size_t> all = addresses(w, w.minIndex()(0), w.maxIndex()(0));
  EXPECT_EQ(all.size(), w.cells());
  EXPECT_LT(*all.rbegin(), w.cells());
}

TEST(RollingWindow, IndicesFloorNegativeCoordinates) {
  RollingWindow w(0.1, Eigen::Vector3i(4, 4, 4));
  EXPECT_EQ(w.indexOf(Eigen::Vector3d(-0.05, 0.05, -0.15)), Eigen::Vector3i(-1, 0, -2));
}

TEST(RollingWindow, MovingEntersOnlyNewSlabsInTheStorageOfTheLeavingOnes) {
  RollingWindow w(1.0, Eigen::Vector3i(4, 4, 4));
  w.recenter(Eigen::Vector3d(0.5, 0.5, 0.5));  // indices [-2, 1] on each axis
  const std::set<std::size_t> leaving = addresses(w, -2, -1);
  const auto entered = w.recenter(Eigen::Vector3d(2.5, 0.5, 0.5));  // x in [0, 3]
  ASSERT_EQ(entered.size(), 1u);
  EXPECT_EQ(entered[0].first, Eigen::Vector3i(2, -2, -2));
  EXPECT_EQ(entered[0].second, Eigen::Vector3i(3, 1, 1));
  EXPECT_EQ(addresses(w, 2, 3), leaving);
  EXPECT_FALSE(w.contains(Eigen::Vector3i(-1, 0, 0)));
  EXPECT_TRUE(w.contains(Eigen::Vector3i(3, 1, 1)));
}

TEST(RollingWindow, StayingPutEntersNothingAndAJumpEntersEverything) {
  RollingWindow w(1.0, Eigen::Vector3i(4, 4, 4));
  w.recenter(Eigen::Vector3d(0.5, 0.5, 0.5));
  EXPECT_TRUE(w.recenter(Eigen::Vector3d(0.9, 0.1, 0.6)).empty());
  const auto entered = w.recenter(Eigen::Vector3d(100.5, 0.5, 0.5));
  ASSERT_EQ(entered.size(), 1u);
  EXPECT_EQ(entered[0].first, w.minIndex());
  EXPECT_EQ(entered[0].second, w.maxIndex());
}

TEST(RollingWindow, BoundsAndClampAreTheWindow) {
  RollingWindow w(0.1, Eigen::Vector3i(240, 240, 80));
  w.recenter(Eigen::Vector3d::Zero());
  EXPECT_TRUE(w.minBound().isApprox(Eigen::Vector3d(-12.0, -12.0, -4.0)));
  EXPECT_TRUE(w.maxBound().isApprox(Eigen::Vector3d(12.0, 12.0, 4.0)));
  EXPECT_EQ(w.clamp(Eigen::Vector3i(500, -500, 0)), Eigen::Vector3i(119, -120, 0));
  EXPECT_EQ(w.cells(), 240u * 240u * 80u);
}

}  // namespace
```

Create `src/planner/plan_env/test/test_grid_map_rolling.cpp`:

```cpp
// The rolling grid map (SwarmDeck drone scout design §3.3): occupancy stays
// correct as the window moves, the edges are blocked, and memory does not
// depend on the mission size.

#include <gtest/gtest.h>

#include <memory>
#include <string>
#include <type_traits>

#include <rclcpp/rclcpp.hpp>

#include "plan_env/grid_map.h"

namespace {

class RollingGridMap : public ::testing::Test {
 protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  GridMap::Ptr make(double map_size = 50.0) {
    rclcpp::NodeOptions options;
    options.parameter_overrides({
        {"grid_map/resolution", 0.1},
        {"grid_map/window_size_x", 4.0},
        {"grid_map/window_size_y", 4.0},
        {"grid_map/window_size_z", 2.0},
        {"grid_map/map_size_x", map_size},
        {"grid_map/map_size_y", map_size},
        {"grid_map/map_size_z", map_size},
        {"grid_map/obstacles_inflation", 0.0},
        {"grid_map/max_ray_length", 3.0},
        {"grid_map/p_hit", 0.9},
        {"grid_map/p_miss", 0.3},
        {"grid_map/virtual_ceil_height", -1.0},
    });
    node_ = std::make_shared<rclcpp::Node>(
        "grid_map_test_" + std::to_string(next_node_++), options);
    auto map = std::make_shared<GridMap>();
    map->initMap(node_);
    return map;
  }

  static void observe(GridMap& map, const Eigen::Vector3d& point,
                      const Eigen::Vector3d& origin = Eigen::Vector3d::Zero()) {
    for (int i = 0; i < 3; ++i) map.inputCloud({point}, origin);
  }

  rclcpp::Node::SharedPtr node_;
  static int next_node_;
};

int RollingGridMap::next_node_ = 0;

TEST_F(RollingGridMap, LogOddsAreStoredAsFloat) {
  static_assert(std::is_same<GridMap::OccupancyValue, float>::value,
                "log-odds must be float");
  SUCCEED();
}

TEST_F(RollingGridMap, MemoryFollowsTheWindowNotTheMission) {
  EXPECT_EQ(make(50.0)->bufferCells(), 40u * 40u * 20u);
  EXPECT_EQ(make(5000.0)->bufferCells(), 40u * 40u * 20u);
}

TEST_F(RollingGridMap, AnObstacleStaysWhileInsideAndIsForgottenOnceItLeaves) {
  auto map = make();
  map->recenter(Eigen::Vector3d::Zero());  // x in [-2, 2)
  const Eigen::Vector3d wall(1.05, 0.05, 0.05);
  observe(*map, wall);
  EXPECT_EQ(map->getInflateOccupancy(wall), 1);
  map->recenter(Eigen::Vector3d(1.5, 0.0, 0.0));  // x in [-0.5, 3.5)
  EXPECT_EQ(map->getInflateOccupancy(wall), 1);
  map->recenter(Eigen::Vector3d(3.5, 0.0, 0.0));  // x in [1.5, 5.5)
  EXPECT_EQ(map->getInflateOccupancy(wall), -1);
  map->recenter(Eigen::Vector3d::Zero());  // it re-enters, unknown
  EXPECT_EQ(map->getInflateOccupancy(wall), 0);
  EXPECT_TRUE(map->isUnknown(wall));
}

TEST_F(RollingGridMap, NoAliasingAcrossTheWrap) {
  auto map = make();
  map->recenter(Eigen::Vector3d::Zero());
  const Eigen::Vector3d behind(-1.05, 0.05, 0.05);  // index -11
  observe(*map, behind);
  map->recenter(Eigen::Vector3d(1.5, 0.0, 0.0));
  // Index 29 is stored where -11 was (40 voxels apart).
  const Eigen::Vector3d ahead(2.95, 0.05, 0.05);
  EXPECT_EQ(map->getInflateOccupancy(ahead), 0);
  observe(*map, ahead, Eigen::Vector3d(1.5, 0.0, 0.0));
  EXPECT_EQ(map->getInflateOccupancy(ahead), 1);
  EXPECT_EQ(map->getInflateOccupancy(behind), -1);
}

TEST_F(RollingGridMap, OutsideTheWindowIsBlockedAndInsideUnknownIsFree) {
  auto map = make();
  map->recenter(Eigen::Vector3d::Zero());
  // Planners treat any non-zero value as occupied: a path across the edge
  // stops at the edge instead of running into unmapped space.
  EXPECT_EQ(map->getInflateOccupancy(Eigen::Vector3d(2.5, 0.0, 0.0)), -1);
  EXPECT_EQ(map->getInflateOccupancy(Eigen::Vector3d(0.0, 0.0, 1.5)), -1);
  EXPECT_EQ(map->getInflateOccupancy(Eigen::Vector3d(1.5, 0.0, 0.0)), 0);
}

TEST_F(RollingGridMap, OnlyPointsInsideTheWindowAreFedIn) {
  auto map = make();
  map->recenter(Eigen::Vector3d::Zero());
  observe(*map, Eigen::Vector3d(10.0, 0.05, 0.05));
  EXPECT_TRUE(map->isUnknown(Eigen::Vector3d(1.05, 0.05, 0.05)));
  EXPECT_EQ(map->getInflateOccupancy(Eigen::Vector3d(1.95, 0.05, 0.05)), 0);
}

TEST_F(RollingGridMap, FreeSpaceIsCarvedUpToTheReturn) {
  auto map = make();
  map->recenter(Eigen::Vector3d::Zero());
  observe(*map, Eigen::Vector3d(1.55, 0.05, 0.05));
  EXPECT_FALSE(map->isUnknown(Eigen::Vector3d(0.75, 0.05, 0.05)));
  EXPECT_EQ(map->getOccupancy(Eigen::Vector3d(0.75, 0.05, 0.05)), 0);
  EXPECT_EQ(map->getOccupancy(Eigen::Vector3d(1.55, 0.05, 0.05)), 1);
}

}  // namespace
```

- [ ] **Step 2: Register the tests**

In `src/planner/plan_env/package.xml`, after `<depend>message_filters</depend>` add `<depend>sensor_msgs</depend>`, and after the two `test_depend` lines add `<test_depend>ament_cmake_gtest</test_depend>`.

In `src/planner/plan_env/CMakeLists.txt`, add `find_package(sensor_msgs REQUIRED)` after `find_package(message_filters REQUIRED)`, add `sensor_msgs` to `ament_target_dependencies(plan_env ...)`, and before `ament_package()` add:

```cmake
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_rolling_window test/test_rolling_window.cpp)
  ament_add_gtest(test_grid_map_rolling test/test_grid_map_rolling.cpp)
  target_link_libraries(test_grid_map_rolling plan_env ${PCL_LIBRARIES})
  ament_target_dependencies(test_grid_map_rolling
    rclcpp nav_msgs geometry_msgs sensor_msgs message_filters pcl_conversions)
endif()
```

- [ ] **Step 3: Run them to see them fail**

Run from the fork: `/tmp/ego-fork/tuf-run.sh test plan_env 'test_rolling_window|test_grid_map_rolling'`
Expected: compile error, `plan_env/rolling_window.h: No such file or directory`.

- [ ] **Step 4: Write the window**

Create `src/planner/plan_env/include/plan_env/rolling_window.h`:

```cpp
#ifndef PLAN_ENV_ROLLING_WINDOW_H
#define PLAN_ENV_ROLLING_WINDOW_H

#include <Eigen/Core>

#include <cmath>
#include <cstddef>
#include <utility>
#include <vector>

/**
 * A box of voxels of fixed size that follows the drone (SwarmDeck).
 *
 * Voxels have global integer indices, floor(position / resolution), so a
 * voxel keeps its index as the window moves. Each index is stored at its
 * index modulo the window size along each axis: the buffers never move or
 * grow, whatever the size of the mission. Recentring returns the boxes of
 * indices that have just entered; their storage held voxels that have just
 * left, and the caller clears it.
 */
class RollingWindow
{
public:
  /** Inclusive min and max global index. */
  using Box = std::pair<Eigen::Vector3i, Eigen::Vector3i>;

  RollingWindow() = default;
  RollingWindow(double resolution, const Eigen::Vector3i &size)
      : resolution_(resolution), inv_resolution_(1.0 / resolution),
        size_(size.cwiseMax(Eigen::Vector3i::Ones())) {}

  double resolution() const { return resolution_; }
  const Eigen::Vector3i &size() const { return size_; }
  std::size_t cells() const
  {
    return std::size_t(size_(0)) * std::size_t(size_(1)) * std::size_t(size_(2));
  }
  const Eigen::Vector3i &minIndex() const { return min_; }
  Eigen::Vector3i maxIndex() const { return min_ + size_ - Eigen::Vector3i::Ones(); }

  Eigen::Vector3i indexOf(const Eigen::Vector3d &pos) const
  {
    return Eigen::Vector3i(int(std::floor(pos(0) * inv_resolution_)),
                           int(std::floor(pos(1) * inv_resolution_)),
                           int(std::floor(pos(2) * inv_resolution_)));
  }

  Eigen::Vector3d centerOf(const Eigen::Vector3i &index) const
  {
    return (index.cast<double>() + Eigen::Vector3d::Constant(0.5)) * resolution_;
  }

  bool contains(const Eigen::Vector3i &index) const
  {
    return (index.array() >= min_.array()).all() &&
           (index.array() <= maxIndex().array()).all();
  }

  bool contains(const Eigen::Vector3d &pos) const { return contains(indexOf(pos)); }

  Eigen::Vector3i clamp(const Eigen::Vector3i &index) const
  {
    return index.cwiseMax(min_).cwiseMin(maxIndex());
  }

  /** Storage address of an index; only meaningful when contains(index). */
  std::size_t address(const Eigen::Vector3i &index) const
  {
    const std::size_t x = wrap(index(0), size_(0));
    const std::size_t y = wrap(index(1), size_(1));
    const std::size_t z = wrap(index(2), size_(2));
    return (x * std::size_t(size_(1)) + y) * std::size_t(size_(2)) + z;
  }

  Eigen::Vector3d minBound() const { return min_.cast<double>() * resolution_; }
  Eigen::Vector3d maxBound() const
  {
    return (maxIndex() + Eigen::Vector3i::Ones()).cast<double>() * resolution_;
  }

  /** Centre the window on `pos`; returns the boxes of indices that entered. */
  std::vector<Box> recenter(const Eigen::Vector3d &pos)
  {
    const Eigen::Vector3i next = indexOf(pos) - size_ / 2;
    std::vector<Box> entered;
    if (!placed_ || ((next - min_).cwiseAbs().array() >= size_.array()).any())
    {
      placed_ = true;
      min_ = next;
      entered.emplace_back(min_, maxIndex());
      return entered;
    }
    if (next == min_)
      return entered;
    const Eigen::Vector3i old_min = min_;
    const Eigen::Vector3i old_max = maxIndex();
    min_ = next;
    const Eigen::Vector3i new_max = maxIndex();
    for (int axis = 0; axis < 3; ++axis)
    {
      const int shift = next(axis) - old_min(axis);
      if (shift == 0)
        continue;
      Eigen::Vector3i lo = min_;
      Eigen::Vector3i hi = new_max;
      if (shift > 0)
        lo(axis) = old_max(axis) + 1;
      else
        hi(axis) = old_min(axis) - 1;
      entered.emplace_back(lo, hi);
    }
    return entered;
  }

private:
  static std::size_t wrap(int value, int modulus)
  {
    const int remainder = value % modulus;
    return std::size_t(remainder < 0 ? remainder + modulus : remainder);
  }

  double resolution_ = 0.1;
  double inv_resolution_ = 10.0;
  Eigen::Vector3i size_ = Eigen::Vector3i::Ones();
  Eigen::Vector3i min_ = Eigen::Vector3i::Zero();
  bool placed_ = false;
};

#endif
```

- [ ] **Step 5: Replace the grid map header**

Replace `src/planner/plan_env/include/plan_env/grid_map.h` with:

```cpp
#ifndef _GRID_MAP_H
#define _GRID_MAP_H

#include <Eigen/Eigen>
#include <Eigen/StdVector>

#include <chrono>
#include <cstddef>
#include <iostream>
#include <memory>
#include <queue>
#include <string>
#include <vector>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/exact_time.h>
#include <message_filters/synchronizer.h>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

#include <plan_env/raycast.h>
#include <plan_env/rolling_window.h>

using namespace std;

/*
 * SwarmDeck's rolling occupancy map. Upstream allocated dense arrays for the
 * whole mission box (about 15 bytes per cell, fixed origin: roughly 9 GB for
 * the SubT world at 0.1 m). Here the arrays cover a window centred on the
 * drone (24 x 24 x 8 m at 0.1 m by default, about 11 bytes per cell), indexed
 * modulo the window (RollingWindow), whatever the mission size. Voxels
 * leaving the window are forgotten; everything outside it reads as blocked.
 * Input is the lidar cloud in the odometry frame with its sensor origin; only
 * points inside the window are fused, by ray casting into float log-odds.
 */

struct MappingParameters
{
  Eigen::Vector3d window_size_;
  double resolution_;
  double obstacles_inflation_;
  string frame_id_;
  double p_hit_, p_miss_, p_min_, p_max_, p_occ_;
  float prob_hit_log_, prob_miss_log_, clamp_min_log_, clamp_max_log_, min_occupancy_log_;
  float unknown_flag_;
  double max_ray_length_;
  double virtual_ceil_height_;
  double visualization_truncate_height_;
  double sensor_timeout_;
};

struct MappingData
{
  vector<float> occupancy_buffer_;
  vector<char> occupancy_buffer_inflate_;
  vector<short> count_hit_, count_hit_and_miss_;
  vector<char> flag_traverse_, flag_rayend_;
  char raycast_num_;
  queue<Eigen::Vector3i> cache_voxel_;
  vector<Eigen::Vector3d> points_;
  Eigen::Vector3d sensor_pos_;
  Eigen::Vector3i local_bound_min_, local_bound_max_;
  bool has_odom_, has_cloud_, local_updated_, flag_sensor_timeout_;
  std::chrono::steady_clock::time_point last_cloud_;

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

class GridMap
{
public:
  typedef std::shared_ptr<GridMap> Ptr;
  using OccupancyValue = float;

  enum
  {
    INVALID_IDX = -10000
  };

  GridMap() {}
  ~GridMap() {}

  void initMap(rclcpp::Node::SharedPtr node);

  /** Centre the window on the drone; voxels leaving it are forgotten. */
  void recenter(const Eigen::Vector3d &pos);
  /** Fuse one scan: points in the odometry frame, cast from `sensor_origin`. */
  void inputCloud(const vector<Eigen::Vector3d> &points, const Eigen::Vector3d &sensor_origin);

  std::size_t bufferCells() const { return window_.cells(); }
  Eigen::Vector3d windowMin() const { return window_.minBound(); }
  Eigen::Vector3d windowMax() const { return window_.maxBound(); }

  inline int getInflateOccupancy(Eigen::Vector3d pos);
  inline int getOccupancy(Eigen::Vector3d pos);
  inline bool isInMap(const Eigen::Vector3d &pos);
  inline bool isInMap(const Eigen::Vector3i &idx);
  inline bool isUnknown(const Eigen::Vector3d &pos);
  inline void posToIndex(const Eigen::Vector3d &pos, Eigen::Vector3i &id);
  inline void indexToPos(const Eigen::Vector3i &id, Eigen::Vector3d &pos);
  inline double getResolution();

  bool odomValid() { return md_.has_odom_; }
  /** True while no lidar cloud has arrived for grid_map/odom_depth_timeout s */
  bool getOdomDepthTimeout() { return md_.flag_sensor_timeout_; }

  void publishMap();
  void publishMapInflate(bool all_info = false);

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

private:
  typedef message_filters::sync_policies::ExactTime<sensor_msgs::msg::PointCloud2,
                                                    geometry_msgs::msg::PointStamped>
      SyncPolicyCloudOrigin;
  typedef shared_ptr<message_filters::Synchronizer<SyncPolicyCloudOrigin>> SynchronizerCloudOrigin;

  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr odom);
  void cloudOriginCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &cloud,
                           const geometry_msgs::msg::PointStamped::ConstSharedPtr &origin);
  void checkSensorTimeout();
  void resetBox(const Eigen::Vector3i &min_id, const Eigen::Vector3i &max_id);
  int setCacheOccupancy(const Eigen::Vector3d &pos, int occ);
  void raycastProcess();
  void clearAndInflateLocalMap();

  MappingParameters mp_;
  MappingData md_;
  RollingWindow window_;

  rclcpp::Node::SharedPtr node_;
  shared_ptr<message_filters::Subscriber<sensor_msgs::msg::PointCloud2>> cloud_sub_;
  shared_ptr<message_filters::Subscriber<geometry_msgs::msg::PointStamped>> origin_sub_;
  SynchronizerCloudOrigin sync_cloud_origin_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_inf_pub_;
  rclcpp::TimerBase::SharedPtr timeout_timer_;
  rclcpp::TimerBase::SharedPtr vis_timer_;
};

inline int GridMap::getInflateOccupancy(Eigen::Vector3d pos)
{
  const Eigen::Vector3i id = window_.indexOf(pos);
  if (!window_.contains(id))
    return -1;
  return int(md_.occupancy_buffer_inflate_[window_.address(id)]);
}

inline int GridMap::getOccupancy(Eigen::Vector3d pos)
{
  const Eigen::Vector3i id = window_.indexOf(pos);
  if (!window_.contains(id))
    return -1;
  return md_.occupancy_buffer_[window_.address(id)] > mp_.min_occupancy_log_ ? 1 : 0;
}

inline bool GridMap::isInMap(const Eigen::Vector3d &pos) { return window_.contains(pos); }

inline bool GridMap::isInMap(const Eigen::Vector3i &idx) { return window_.contains(idx); }

inline bool GridMap::isUnknown(const Eigen::Vector3d &pos)
{
  const Eigen::Vector3i id = window_.indexOf(pos);
  if (!window_.contains(id))
    return true;
  return md_.occupancy_buffer_[window_.address(id)] < mp_.clamp_min_log_ - 1e-3f;
}

inline void GridMap::posToIndex(const Eigen::Vector3d &pos, Eigen::Vector3i &id)
{
  id = window_.indexOf(pos);
}

inline void GridMap::indexToPos(const Eigen::Vector3i &id, Eigen::Vector3d &pos)
{
  pos = window_.centerOf(id);
}

inline double GridMap::getResolution() { return mp_.resolution_; }

#endif
```

- [ ] **Step 6: Replace the grid map implementation**

Replace `src/planner/plan_env/src/grid_map.cpp` with:

```cpp
#include "plan_env/grid_map.h"

#include <algorithm>
#include <cmath>

namespace
{
  float logOdds(double probability)
  {
    return static_cast<float>(std::log(probability / (1.0 - probability)));
  }
} // namespace

void GridMap::initMap(rclcpp::Node::SharedPtr node)
{
  node_ = node;

  node_->declare_parameter("grid_map/resolution", 0.1);
  node_->declare_parameter("grid_map/window_size_x", 24.0);
  node_->declare_parameter("grid_map/window_size_y", 24.0);
  node_->declare_parameter("grid_map/window_size_z", 8.0);
  // Upstream's whole-mission box: still declared so launch files written
  // for upstream load, and ignored, because memory follows the window alone.
  node_->declare_parameter("grid_map/map_size_x", -1.0);
  node_->declare_parameter("grid_map/map_size_y", -1.0);
  node_->declare_parameter("grid_map/map_size_z", -1.0);
  node_->declare_parameter("grid_map/obstacles_inflation", 0.1);
  node_->declare_parameter("grid_map/p_hit", 0.70);
  node_->declare_parameter("grid_map/p_miss", 0.35);
  node_->declare_parameter("grid_map/p_min", 0.12);
  node_->declare_parameter("grid_map/p_max", 0.97);
  node_->declare_parameter("grid_map/p_occ", 0.80);
  node_->declare_parameter("grid_map/max_ray_length", 8.0);
  node_->declare_parameter("grid_map/virtual_ceil_height", -1.0);
  node_->declare_parameter("grid_map/visualization_truncate_height", 100.0);
  node_->declare_parameter("grid_map/frame_id", std::string("world"));
  node_->declare_parameter("grid_map/odom_depth_timeout", 1.0);

  node_->get_parameter("grid_map/resolution", mp_.resolution_);
  node_->get_parameter("grid_map/window_size_x", mp_.window_size_(0));
  node_->get_parameter("grid_map/window_size_y", mp_.window_size_(1));
  node_->get_parameter("grid_map/window_size_z", mp_.window_size_(2));
  node_->get_parameter("grid_map/obstacles_inflation", mp_.obstacles_inflation_);
  node_->get_parameter("grid_map/p_hit", mp_.p_hit_);
  node_->get_parameter("grid_map/p_miss", mp_.p_miss_);
  node_->get_parameter("grid_map/p_min", mp_.p_min_);
  node_->get_parameter("grid_map/p_max", mp_.p_max_);
  node_->get_parameter("grid_map/p_occ", mp_.p_occ_);
  node_->get_parameter("grid_map/max_ray_length", mp_.max_ray_length_);
  node_->get_parameter("grid_map/virtual_ceil_height", mp_.virtual_ceil_height_);
  node_->get_parameter("grid_map/visualization_truncate_height", mp_.visualization_truncate_height_);
  node_->get_parameter("grid_map/frame_id", mp_.frame_id_);
  node_->get_parameter("grid_map/odom_depth_timeout", mp_.sensor_timeout_);

  mp_.prob_hit_log_ = logOdds(mp_.p_hit_);
  mp_.prob_miss_log_ = logOdds(mp_.p_miss_);
  mp_.clamp_min_log_ = logOdds(mp_.p_min_);
  mp_.clamp_max_log_ = logOdds(mp_.p_max_);
  mp_.min_occupancy_log_ = logOdds(mp_.p_occ_);
  mp_.unknown_flag_ = 0.01f;

  Eigen::Vector3i voxels;
  for (int i = 0; i < 3; ++i)
    voxels(i) = std::max(1, int(std::ceil(mp_.window_size_(i) / mp_.resolution_ - 1e-9)));
  window_ = RollingWindow(mp_.resolution_, voxels);

  const std::size_t cells = window_.cells();
  md_.occupancy_buffer_.assign(cells, mp_.clamp_min_log_ - mp_.unknown_flag_);
  md_.occupancy_buffer_inflate_.assign(cells, 0);
  md_.count_hit_.assign(cells, 0);
  md_.count_hit_and_miss_.assign(cells, 0);
  md_.flag_traverse_.assign(cells, -1);
  md_.flag_rayend_.assign(cells, -1);
  md_.raycast_num_ = 0;
  md_.has_odom_ = false;
  md_.has_cloud_ = false;
  md_.local_updated_ = false;
  md_.flag_sensor_timeout_ = false;
  md_.sensor_pos_.setZero();
  window_.recenter(Eigen::Vector3d::Zero());
  md_.local_bound_min_ = window_.minIndex();
  md_.local_bound_max_ = window_.minIndex();

  odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
      "grid_map/odom", 10, std::bind(&GridMap::odomCallback, this, std::placeholders::_1));
  cloud_sub_ = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::PointCloud2>>(
      node_, "grid_map/cloud", rclcpp::QoS(10).get_rmw_qos_profile());
  origin_sub_ = std::make_shared<message_filters::Subscriber<geometry_msgs::msg::PointStamped>>(
      node_, "grid_map/cloud_origin", rclcpp::QoS(10).get_rmw_qos_profile());
  sync_cloud_origin_ = std::make_shared<message_filters::Synchronizer<SyncPolicyCloudOrigin>>(
      SyncPolicyCloudOrigin(20), *cloud_sub_, *origin_sub_);
  sync_cloud_origin_->registerCallback(
      std::bind(&GridMap::cloudOriginCallback, this, std::placeholders::_1, std::placeholders::_2));

  timeout_timer_ = node_->create_wall_timer(std::chrono::milliseconds(50),
                                            std::bind(&GridMap::checkSensorTimeout, this));
  vis_timer_ = node_->create_wall_timer(std::chrono::milliseconds(110), [this]() {
    publishMapInflate(true);
    publishMap();
  });

  map_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("grid_map/occupancy", 10);
  map_inf_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("grid_map/occupancy_inflate", 10);

  RCLCPP_INFO(node_->get_logger(), "rolling grid map: %d x %d x %d voxels of %.2f m (%zu cells)",
              voxels(0), voxels(1), voxels(2), mp_.resolution_, cells);
}

void GridMap::recenter(const Eigen::Vector3d &pos)
{
  for (const RollingWindow::Box &box : window_.recenter(pos))
    resetBox(box.first, box.second);
  md_.local_bound_min_ = window_.clamp(md_.local_bound_min_);
  md_.local_bound_max_ = window_.clamp(md_.local_bound_max_);
}

void GridMap::resetBox(const Eigen::Vector3i &min_id, const Eigen::Vector3i &max_id)
{
  for (int x = min_id(0); x <= max_id(0); ++x)
    for (int y = min_id(1); y <= max_id(1); ++y)
      for (int z = min_id(2); z <= max_id(2); ++z)
      {
        const std::size_t address = window_.address(Eigen::Vector3i(x, y, z));
        md_.occupancy_buffer_[address] = mp_.clamp_min_log_ - mp_.unknown_flag_;
        md_.occupancy_buffer_inflate_[address] = 0;
        md_.count_hit_[address] = 0;
        md_.count_hit_and_miss_[address] = 0;
        md_.flag_traverse_[address] = -1;
        md_.flag_rayend_[address] = -1;
      }
}

void GridMap::odomCallback(const nav_msgs::msg::Odometry::SharedPtr odom)
{
  const auto &p = odom->pose.pose.position;
  if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
    return;
  md_.has_odom_ = true;
  recenter(Eigen::Vector3d(p.x, p.y, p.z));
}

void GridMap::cloudOriginCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &cloud,
                                  const geometry_msgs::msg::PointStamped::ConstSharedPtr &origin)
{
  pcl::PointCloud<pcl::PointXYZ> latest;
  pcl::fromROSMsg(*cloud, latest);
  vector<Eigen::Vector3d> points;
  points.reserve(latest.points.size());
  for (const pcl::PointXYZ &pt : latest.points)
    points.emplace_back(pt.x, pt.y, pt.z);
  inputCloud(points, Eigen::Vector3d(origin->point.x, origin->point.y, origin->point.z));
}

void GridMap::inputCloud(const vector<Eigen::Vector3d> &points, const Eigen::Vector3d &sensor_origin)
{
  md_.has_cloud_ = true;
  md_.last_cloud_ = std::chrono::steady_clock::now();
  md_.flag_sensor_timeout_ = false;
  if (!sensor_origin.allFinite() || !window_.contains(sensor_origin))
    return;
  md_.sensor_pos_ = sensor_origin;
  md_.points_.clear();
  for (const Eigen::Vector3d &point : points)
    if (point.allFinite() && window_.contains(point))
      md_.points_.push_back(point);
  if (md_.points_.empty())
    return;
  raycastProcess();
  if (md_.local_updated_)
    clearAndInflateLocalMap();
  md_.local_updated_ = false;
}

void GridMap::checkSensorTimeout()
{
  if (!md_.has_cloud_)
    return;
  const double gap =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - md_.last_cloud_).count();
  md_.flag_sensor_timeout_ = gap > mp_.sensor_timeout_;
  if (md_.flag_sensor_timeout_)
    RCLCPP_ERROR_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                          "no lidar cloud for %.1f s", gap);
}

int GridMap::setCacheOccupancy(const Eigen::Vector3d &pos, int occ)
{
  const Eigen::Vector3i id = window_.indexOf(pos);
  if (!window_.contains(id))
    return INVALID_IDX;
  const int address = int(window_.address(id));
  md_.count_hit_and_miss_[address] += 1;
  if (md_.count_hit_and_miss_[address] == 1)
    md_.cache_voxel_.push(id);
  if (occ == 1)
    md_.count_hit_[address] += 1;
  return address;
}

void GridMap::raycastProcess()
{
  md_.raycast_num_ += 1;
  Eigen::Vector3d low = md_.sensor_pos_;
  Eigen::Vector3d high = md_.sensor_pos_;
  RayCaster raycaster;
  const Eigen::Vector3d half(0.5, 0.5, 0.5);
  Eigen::Vector3d ray_pt;

  for (Eigen::Vector3d pt_w : md_.points_)
  {
    int vox_idx;
    const double length = (pt_w - md_.sensor_pos_).norm();
    if (length > mp_.max_ray_length_)
    {
      pt_w = (pt_w - md_.sensor_pos_) / length * mp_.max_ray_length_ + md_.sensor_pos_;
      vox_idx = setCacheOccupancy(pt_w, 0);
    }
    else
    {
      vox_idx = setCacheOccupancy(pt_w, 1);
    }
    low = low.cwiseMin(pt_w);
    high = high.cwiseMax(pt_w);

    if (vox_idx != INVALID_IDX)
    {
      if (md_.flag_rayend_[vox_idx] == md_.raycast_num_)
        continue;
      md_.flag_rayend_[vox_idx] = md_.raycast_num_;
    }

    raycaster.setInput(pt_w / mp_.resolution_, md_.sensor_pos_ / mp_.resolution_);
    while (raycaster.step(ray_pt))
    {
      const Eigen::Vector3d tmp = (ray_pt + half) * mp_.resolution_;
      vox_idx = setCacheOccupancy(tmp, 0);
      if (vox_idx != INVALID_IDX)
      {
        if (md_.flag_traverse_[vox_idx] == md_.raycast_num_)
          break;
        md_.flag_traverse_[vox_idx] = md_.raycast_num_;
      }
    }
  }

  md_.local_bound_min_ = window_.clamp(window_.indexOf(low));
  md_.local_bound_max_ = window_.clamp(window_.indexOf(high));
  md_.local_updated_ = true;

  while (!md_.cache_voxel_.empty())
  {
    const Eigen::Vector3i idx = md_.cache_voxel_.front();
    md_.cache_voxel_.pop();
    const std::size_t address = window_.address(idx);
    const float update =
        md_.count_hit_[address] >= md_.count_hit_and_miss_[address] - md_.count_hit_[address]
            ? mp_.prob_hit_log_
            : mp_.prob_miss_log_;
    md_.count_hit_[address] = md_.count_hit_and_miss_[address] = 0;

    float &value = md_.occupancy_buffer_[address];
    if (update >= 0 && value >= mp_.clamp_max_log_)
      continue;
    if (update <= 0 && value <= mp_.clamp_min_log_)
    {
      value = mp_.clamp_min_log_;
      continue;
    }
    value = std::min(std::max(value + update, mp_.clamp_min_log_), mp_.clamp_max_log_);
  }
}

void GridMap::clearAndInflateLocalMap()
{
  const int step = int(std::ceil(mp_.obstacles_inflation_ / mp_.resolution_ - 1e-9));
  const Eigen::Vector3i margin = Eigen::Vector3i::Constant(step);
  // Inflation is recomputed where it can have changed: the updated box plus
  // the inflation radius; occupied voxels up to one more radius out feed it.
  const Eigen::Vector3i clear_min = window_.clamp(md_.local_bound_min_ - margin);
  const Eigen::Vector3i clear_max = window_.clamp(md_.local_bound_max_ + margin);
  const Eigen::Vector3i scan_min = window_.clamp(md_.local_bound_min_ - 2 * margin);
  const Eigen::Vector3i scan_max = window_.clamp(md_.local_bound_max_ + 2 * margin);

  for (int x = clear_min(0); x <= clear_max(0); ++x)
    for (int y = clear_min(1); y <= clear_max(1); ++y)
      for (int z = clear_min(2); z <= clear_max(2); ++z)
        md_.occupancy_buffer_inflate_[window_.address(Eigen::Vector3i(x, y, z))] = 0;

  for (int x = scan_min(0); x <= scan_max(0); ++x)
    for (int y = scan_min(1); y <= scan_max(1); ++y)
      for (int z = scan_min(2); z <= scan_max(2); ++z)
      {
        if (md_.occupancy_buffer_[window_.address(Eigen::Vector3i(x, y, z))] <= mp_.min_occupancy_log_)
          continue;
        for (int dx = -step; dx <= step; ++dx)
          for (int dy = -step; dy <= step; ++dy)
            for (int dz = -step; dz <= step; ++dz)
            {
              const Eigen::Vector3i neighbour(x + dx, y + dy, z + dz);
              if (window_.contains(neighbour))
                md_.occupancy_buffer_inflate_[window_.address(neighbour)] = 1;
            }
      }

  // Optional ceiling to limit flight height (odometry-frame z; off below -0.5).
  if (mp_.virtual_ceil_height_ > -0.5)
  {
    const int ceil_z = int(std::floor(mp_.virtual_ceil_height_ / mp_.resolution_)) - 1;
    if (ceil_z >= window_.minIndex()(2) && ceil_z <= window_.maxIndex()(2))
      for (int x = clear_min(0); x <= clear_max(0); ++x)
        for (int y = clear_min(1); y <= clear_max(1); ++y)
          md_.occupancy_buffer_inflate_[window_.address(Eigen::Vector3i(x, y, ceil_z))] = 1;
  }
}

void GridMap::publishMap()
{
  if (map_pub_->get_subscription_count() <= 0)
    return;
  pcl::PointCloud<pcl::PointXYZ> cloud;
  for (int x = md_.local_bound_min_(0); x <= md_.local_bound_max_(0); ++x)
    for (int y = md_.local_bound_min_(1); y <= md_.local_bound_max_(1); ++y)
      for (int z = md_.local_bound_min_(2); z <= md_.local_bound_max_(2); ++z)
      {
        const Eigen::Vector3i id(x, y, z);
        if (md_.occupancy_buffer_[window_.address(id)] < mp_.min_occupancy_log_)
          continue;
        const Eigen::Vector3d pos = window_.centerOf(id);
        if (pos(2) > mp_.visualization_truncate_height_)
          continue;
        cloud.push_back(pcl::PointXYZ(pos(0), pos(1), pos(2)));
      }
  cloud.width = cloud.points.size();
  cloud.height = 1;
  cloud.is_dense = true;
  cloud.header.frame_id = mp_.frame_id_;
  sensor_msgs::msg::PointCloud2 cloud_msg;
  pcl::toROSMsg(cloud, cloud_msg);
  map_pub_->publish(cloud_msg);
}

void GridMap::publishMapInflate(bool all_info)
{
  if (map_inf_pub_->get_subscription_count() <= 0)
    return;
  const Eigen::Vector3i low = all_info ? window_.minIndex() : md_.local_bound_min_;
  const Eigen::Vector3i high = all_info ? window_.maxIndex() : md_.local_bound_max_;
  pcl::PointCloud<pcl::PointXYZ> cloud;
  for (int x = low(0); x <= high(0); ++x)
    for (int y = low(1); y <= high(1); ++y)
      for (int z = low(2); z <= high(2); ++z)
      {
        const Eigen::Vector3i id(x, y, z);
        if (md_.occupancy_buffer_inflate_[window_.address(id)] == 0)
          continue;
        const Eigen::Vector3d pos = window_.centerOf(id);
        if (pos(2) > mp_.visualization_truncate_height_)
          continue;
        cloud.push_back(pcl::PointXYZ(pos(0), pos(1), pos(2)));
      }
  cloud.width = cloud.points.size();
  cloud.height = 1;
  cloud.is_dense = true;
  cloud.header.frame_id = mp_.frame_id_;
  sensor_msgs::msg::PointCloud2 cloud_msg;
  pcl::toROSMsg(cloud, cloud_msg);
  map_inf_pub_->publish(cloud_msg);
}
```

- [ ] **Step 7: Run the tests and the full build**

Run from the fork:
```bash
/tmp/ego-fork/tuf-run.sh test plan_env 'test_rolling_window|test_grid_map_rolling'
```
Expected: `test_rolling_window` (5 tests) and `test_grid_map_rolling` (7 tests) pass, and the whole `ego_planner` tree builds. If a package fails only for a header `grid_map.h` used to include (upstream pulled in `cv_bridge/cv_bridge.h`, `message_filters/time_synchronizer.h`, `<random>` and `<tuple>`), add that include to the file that uses it and rebuild.

- [ ] **Step 8: Commit and push the fork**

```bash
cd ~/Projects/ego-planner-swarm
git add src/planner/plan_env
git commit -m "Replace the whole-mission grid map with a rolling window around the drone"
git push origin swarmdeck
git rev-parse HEAD
```

- [ ] **Step 9: SwarmDeck: window parameters, the cloud origin, the pin**

In `tests/deployment/test_drone_launch.py`, extend `test_ego_reads_the_drones_own_odometry_and_odom_frame_cloud` with

```python
    assert remaps["grid_map/cloud_origin"] == "/robot_4/scan/origin_odom"
```

and `test_planner_speed_and_frame_come_from_the_caller` with

```python
    assert (
        params["grid_map/window_size_x"],
        params["grid_map/window_size_y"],
        params["grid_map/window_size_z"],
    ) == (24.0, 24.0, 8.0)
    assert params["grid_map/resolution"] == 0.1
    assert not any(key.startswith("grid_map/map_size") for key in params)
```

Run `server/.venv/bin/python -m pytest tests/deployment/test_drone_launch.py -q` — expected FAIL (`KeyError: 'grid_map/cloud_origin'`).

In `deploy/drone/drone.launch.py`, `ego_remappings`, add `("grid_map/cloud_origin", f"/{robot}/scan/origin_odom"),` after the `grid_map/cloud` entry; in `ego_parameters`, replace every `"grid_map/…"` entry with:

```python
        # The rolling map (EGO fork, plan_env/rolling_window.h): a window
        # around the drone, 24 x 24 x 8 m at 0.1 m, whatever the mission size.
        "grid_map/resolution": 0.1,
        "grid_map/window_size_x": 24.0,
        "grid_map/window_size_y": 24.0,
        "grid_map/window_size_z": 8.0,
        # Half the drone's 0.5 m footprint; optimization/dist0 adds clearance.
        "grid_map/obstacles_inflation": 0.25,
        "grid_map/p_hit": 0.65,
        "grid_map/p_miss": 0.35,
        "grid_map/p_min": 0.12,
        "grid_map/p_max": 0.90,
        "grid_map/p_occ": 0.80,
        "grid_map/max_ray_length": 8.0,
        # SubT has ceilings of its own; no virtual one.
        "grid_map/virtual_ceil_height": -1.0,
        "grid_map/visualization_truncate_height": 100.0,
        "grid_map/frame_id": f"{robot}/odom",
        "grid_map/odom_depth_timeout": 3.0,
```

In `deploy/drone/ego_dds_probe.py`, `main`: import `PointStamped` (`from geometry_msgs.msg import PointStamped, PoseStamped`), add `pub_origin = node.create_publisher(PointStamped, f"/{robot}/scan/origin_odom", 10)`, and in `publish_cloud` stamp the cloud and an origin with one stamp:

```python
    def publish_cloud() -> None:
        points = corridor_points(state["pos"][0])
        stamp = node.get_clock().now().to_msg()
        cloud = PointCloud2()
        cloud.header.stamp = stamp
        cloud.header.frame_id = frame
        cloud.height, cloud.width = 1, len(points)
        cloud.fields = fields
        cloud.is_bigendian = False
        cloud.point_step, cloud.row_step = 12, 12 * len(points)
        cloud.is_dense = True
        cloud.data = pack_xyz(points)
        pub_cloud.publish(cloud)
        origin = PointStamped()
        origin.header.stamp = stamp
        origin.header.frame_id = frame
        origin.point.x, origin.point.y, origin.point.z = state["pos"]
        pub_origin.publish(origin)
```

Set `ARG EGO_REV=` in `deploy/docker/Dockerfile.drone` to the SHA from Step 8. Then:

```bash
server/.venv/bin/python -m pytest tests/deployment/test_drone_launch.py tests/deployment/test_ego_dds_probe.py tests/deployment/test_drone_image.py -q
black deploy/drone tests/deployment/test_drone_launch.py
git add deploy/drone deploy/docker/Dockerfile.drone tests/deployment/test_drone_launch.py
git commit -m "Run EGO-Planner on its rolling map, fed the lidar with its origin"
```

Expected: the tests pass before the commit.

---

### Task 11: EGO flies the drone in SubT; the final FastDDS measurement

**Repo:** SwarmDeck `planning-refactor`.

**Files:**
- Modify: `swarmdeck_ros/src/swarmdeck_sim/nodes/drone_flight_check.py` (`--ego` mode)
- Modify: `swarmdeck_ros/src/swarmdeck_sim/test/test_drone_flight_check.py`
- Modify: `docs/operations/drone-scout.md`

**Interfaces:**
- Consumes: Task 8's check; Task 9's `/<robot>/ego/goal` and `/<robot>/ego/planning/fsm_state`; Task 10's rolling map; `/<robot>/ego/planning/bspline` (`traj_utils/Bspline`).
- Produces: `command_stats(arrivals: list[float], stamps: list[float]) -> dict` (`rate_hz`, `gap_p99_s`, `age_p99_s`, `count`), `EGO_THRESHOLDS: dict`, `ego_failures(ego: dict) -> list[str]`; the `--ego` mode of the check: take off with adapter setpoints, then EGO flies `EGO_LEGS` through the gate and back at the configured speed, then land.

- [ ] **Step 1: Write the failing tests**

Append to `swarmdeck_ros/src/swarmdeck_sim/test/test_drone_flight_check.py`:

```python
def test_command_stats_for_a_steady_100_hz_stream():
    arrivals = [i * 0.01 + 0.003 for i in range(500)]
    stamps = [i * 0.01 for i in range(500)]
    stats = check.command_stats(arrivals, stamps)
    assert stats["rate_hz"] == pytest.approx(100.0, rel=0.01)
    assert stats["gap_p99_s"] == pytest.approx(0.01)
    assert stats["age_p99_s"] == pytest.approx(0.003)


def good_ego():
    return {
        "legs_reached": 2,
        "legs": 2,
        "collided": False,
        "commands": {"rate_hz": 100.0, "gap_p99_s": 0.011, "age_p99_s": 0.004},
        "replan_rate_hz": 1.0,
    }


def test_a_healthy_ego_flight_has_no_failures():
    assert check.ego_failures(good_ego()) == []


def test_ego_failures_are_named():
    ego = good_ego()
    ego["legs_reached"] = 1
    ego["collided"] = True
    ego["commands"]["rate_hz"] = 40.0
    ego["replan_rate_hz"] = 0.0
    failures = " ".join(check.ego_failures(ego))
    for words in ("reached 1 of 2", "collision", "command rate", "replan"):
        assert words in failures
```

Run: `server/.venv/bin/pytest swarmdeck_ros/src/swarmdeck_sim/test/test_drone_flight_check.py -q`
Expected: FAIL with `AttributeError: module 'drone_flight_check' has no attribute 'command_stats'`.

- [ ] **Step 2: Add the EGO mode**

In `drone_flight_check.py`, after `check_failures` add:

```python
# The healthy flight chain (as in deploy/drone/ego_dds_probe.py), measured in
# the full stack: traj_server at about 100 Hz with no long gaps and fresh
# commands, and EGO replanning at least every two seconds while flying.
EGO_THRESHOLDS = {
    "rate_hz_min": 90.0,
    "gap_p99_s_max": 0.03,
    "age_p99_s_max": 0.02,
    "replan_rate_hz_min": 0.5,
}
# Odometry-frame goals: through the gate into the tunnel and back.
EGO_LEGS = [(26.0, 0.0), (2.0, 0.0)]
EGO_ARRIVAL_M = 0.5


def command_stats(arrivals, stamps):
    arrivals = np.asarray(arrivals, dtype=float)
    ages = arrivals - np.asarray(stamps, dtype=float)
    gaps = np.diff(arrivals)
    span = arrivals[-1] - arrivals[0] if arrivals.size > 1 else 0.0
    nan = float("nan")
    return {
        "count": int(arrivals.size),
        "rate_hz": (arrivals.size - 1) / span if span > 0 else 0.0,
        "gap_p99_s": float(np.percentile(gaps, 99)) if gaps.size else nan,
        "age_p99_s": float(np.percentile(ages, 99)) if ages.size else nan,
    }


def ego_failures(ego):
    failures = []
    if ego["legs_reached"] < ego["legs"]:
        failures.append(f"EGO reached {ego['legs_reached']} of {ego['legs']} goals")
    if ego["collided"]:
        failures.append("collision during the EGO flight")
    commands = ego["commands"]
    if not commands["rate_hz"] >= EGO_THRESHOLDS["rate_hz_min"]:
        failures.append(f"command rate {commands['rate_hz']:.1f} Hz")
    if not commands["gap_p99_s"] <= EGO_THRESHOLDS["gap_p99_s_max"]:
        failures.append(f"command gap p99 {commands['gap_p99_s']:.3f} s")
    if not commands["age_p99_s"] <= EGO_THRESHOLDS["age_p99_s_max"]:
        failures.append(f"command age p99 {commands['age_p99_s']:.3f} s")
    if not ego["replan_rate_hz"] >= EGO_THRESHOLDS["replan_rate_hz_min"]:
        failures.append(f"replan rate {ego['replan_rate_hz']:.2f} Hz")
    return failures
```

In `main`: add `ap.add_argument("--ego", action="store_true", help="fly EGO_LEGS with EGO-Planner instead of the scripted lines and wall")`; import `from traj_utils.msg import Bspline`; add publishers and subscriptions after the existing ones:

```python
    pub_goal = node.create_publisher(PoseStamped, f"/{r}/ego/goal", 10)
    ego_log = {"arrivals": [], "stamps": [], "bsplines": [], "states": []}

    def on_ego_command(msg):
        ego_log["arrivals"].append(time.time())
        ego_log["stamps"].append(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)

    node.create_subscription(
        PositionCommand, f"/{r}/flight/position_cmd", on_ego_command, 100
    )
    node.create_subscription(
        Bspline,
        f"/{r}/ego/planning/bspline",
        lambda _m: ego_log["bsplines"].append(time.time()),
        10,
    )
    node.create_subscription(
        String,
        f"/{r}/ego/planning/fsm_state",
        lambda m: ego_log["states"].append(m.data),
        latched,
    )
```

Then, right after the hover phase (after `report["hover"] = {...}`), add:

```python
    if args.ego:
        pub_source.publish(String(data="ego"))
        state["collided"] = False
        start = time.time()
        ego_log["arrivals"].clear()
        ego_log["stamps"].clear()
        reached = 0
        for gx, gy in EGO_LEGS:
            goal = PoseStamped()
            goal.header.frame_id = f"{r}/odom"
            goal.pose.position.x, goal.pose.position.y = gx, gy
            goal.pose.position.z = cruise_z
            goal.pose.orientation.w = 1.0
            pub_goal.publish(goal)
            arrived = spin_for(
                60.0,
                until=lambda: math.hypot(
                    state["odom"][0] - gx, state["odom"][1] - gy
                )
                < EGO_ARRIVAL_M,
            )
            reached += int(arrived)
        span = time.time() - start
        ego = {
            "legs": len(EGO_LEGS),
            "legs_reached": reached,
            "collided": state["collided"],
            "commands": command_stats(ego_log["arrivals"], ego_log["stamps"]),
            "replan_rate_hz": sum(1 for t in ego_log["bsplines"] if t >= start) / span,
            "states_seen": sorted(set(ego_log["states"])),
        }
        report["ego"] = ego
        setpoint(*state["odom"][:2], cruise_z)
        pub_source.publish(String(data="adapter"))
        hold(x0, y0, cruise_z, 15.0)
```

wrap the speed lines and the wall phase in `if not args.ego:` (indent the `for speed in args.speeds:` block and the wall block through `hold(x0, y0, cruise_z, 10.0)` under it), and after `failures = check_failures(report)` add:

```python
    if args.ego:
        failures += ego_failures(report["ego"])
```

and in `check_failures`, make the wall and speed entries optional: replace the wall block with

```python
    wall = report.get("wall")
    if wall is not None:
        if not wall["collided"]:
            failures.append("no collision reported at the hangar wall")
        if not wall["max_world_y"] <= WALL_WORLD_Y + WALL_PENETRATION_MAX_M:
            failures.append(f"passed the wall to y = {wall['max_world_y']:.2f}")
```

Run: `server/.venv/bin/pytest swarmdeck_ros/src/swarmdeck_sim/test/test_drone_flight_check.py -q`
Expected: all pass.

- [ ] **Step 3: Fly EGO in SubT at 3 and 5 m/s on tuf**

```bash
black swarmdeck_ros/src/swarmdeck_sim/nodes/drone_flight_check.py swarmdeck_ros/src/swarmdeck_sim/test/test_drone_flight_check.py
git add swarmdeck_ros/src/swarmdeck_sim/nodes/drone_flight_check.py swarmdeck_ros/src/swarmdeck_sim/test/test_drone_flight_check.py
git commit -m "Fly EGO-Planner through the SubT gate in the drone flight check"
git push tuf planning-refactor
for speed in 3 5; do
  ssh tuf "cd ~/swarmdeck-ws/swarmdeck && ./scripts/sim-up --down; SWARMDECK_DRONE_SPEED_MPS=$speed ./scripts/sim-up --scenario drone_subt --render gpu --odometry drift && sleep 120 && docker exec swarmdeck-drone-1 bash -lc 'source /opt/ros/jazzy/setup.bash && source /opt/ego/install/setup.bash && python3 /app/swarmdeck_ros/src/swarmdeck_sim/nodes/drone_flight_check.py --robot robot_0 --ego' ; docker stats --no-stream --format '{{.Name}} {{.MemUsage}}' swarmdeck-drone-1" | tee /tmp/drone-ego-$speed.json
done
ssh tuf 'cd ~/swarmdeck-ws/swarmdeck && ./scripts/sim-up --down'
```

Expected at both speeds: exit 0 — both legs reached, no collision, `commands.rate_hz` ≥ 90, `gap_p99_s` ≤ 0.03, `age_p99_s` ≤ 0.02, `replan_rate_hz` ≥ 0.5, `states_seen` including `EXEC_TRAJ`; the `drone` container's memory well under 1 GiB (the rolling map is about 50 MB).

If the command thresholds fail here while the flight itself succeeds, this is the in-stack FastDDS lag: **stop and ask the operator** (`contact_supervisor`, `need_decision`) with both JSON reports, exactly as in Task 3 Step 9, and apply CycloneDDS to the `drone` service only if approved. If a leg is not reached or a collision is reported, debug the flight chain (superpowers:systematic-debugging) before Phase D.

- [ ] **Step 4: Record and commit**

Add to `docs/operations/drone-scout.md` a "EGO in the stack" section with the `--ego` command, and one row per speed: date, SwarmDeck commit, `EGO_REV`, `ARGOS_REF`, lead, "EGO through the SubT gate, speed N", legs reached, collisions, command rate/gap p99/age p99, replan rate, drone container memory, "FastDDS". Then:

```bash
git add docs/operations/drone-scout.md
git commit -m "Record EGO-Planner flying the drone in SubT on FastDDS"
```

---

## Phase D — Delivery step 3: the drone adapter

Tasks 12–14 are ROS-free modules in `adapters/`, tested with plain pytest; Task 15 wires them into the simulation adapter. Times are `time.monotonic()` seconds; positions are the drone's odometry frame `<robot>/odom` (the frame MGG and EGO plan in) with `base_link` heights.

### Task 12: Drone configuration, flight states, battery and the return budget

**Repo:** SwarmDeck `planning-refactor`.

**Files:**
- Create: `adapters/drone_config.py`, `adapters/flight_state.py`, `adapters/drone_battery.py`
- Create: `adapters/test/test_drone_config.py`, `adapters/test/test_flight_state.py`, `adapters/test/test_drone_battery.py`

**Interfaces:**
- Consumes: `spawn_fleet.FlightSpec` (Task 5) — passed in as an object with `cruise_mps`, `max_mps`, `height_band_m`, `takeoff_height_m`.
- Produces:
  - `drone_config`: `@dataclass(frozen=True) BatteryConfig(flight_time_s=1200.0, speed_coeff=0.15, climb_coeff=0.5, climb_ref_mps=1.0, recharge_s=300.0, takeoff_min=0.40, auto_relaunch=False, reserve_s=120.0, critical_s=60.0, route_factor=1.3, straight_factor=1.5, warn_margin_s=180.0)`; `@dataclass(frozen=True) DroneConfig(cruise_mps=3.0, max_mps=5.0, height_band_m=(0.8, 2.5), takeoff_height_m=1.2, climb_mps=0.8, descent_mps=0.4, takeoff_hold_s=2.0, touchdown_speed_mps=0.05, home_tolerance_m=1.0, footprint_radius_m=0.354, base_height_m=0.125, explore_half_extent_m=5.0, explore_below_m=10.0, explore_above_m=2.0, teleop_mps=1.0, teleop_yaw_rate_rps=1.0, battery=BatteryConfig())` with `landing_s(height_m: float) -> float` and `DroneConfig.from_session(fleet_cfg, flight_spec, footprint_radius_m, base_height_m) -> DroneConfig` (reads `fleet.drone`, keys `height_band_m`, `takeoff_height_m`, `climb_mps`, `descent_mps`, `explore_half_extent_m`, `explore_below_m`, `explore_above_m`, `teleop_mps`, `battery` with the `BatteryConfig` field names). The `explore_*` fields are the default "Explore here" region around the clicked point (§3.5); `teleop_*` bound the drone's teleoperation (§5).
  - `flight_state`: `LANDED`, `TAKING_OFF`, `FLYING`, `RETURNING`, `LANDING`, `EMERGENCY_LANDING` (the spec's names), `FLIGHT_STATES`, `AIRBORNE: frozenset`, `class FlightStateError(ValueError)`, `class FlightStateMachine(now=0.0)` with `state`, `since`, `can(new) -> bool`, `go(new, now)`; `@dataclass(frozen=True) TakeoffCheck(allowed: bool, reason: str | None = None)`; `takeoff_check(state, battery_fraction, takeoff_min, space_above_clear, recharge_remaining_s) -> TakeoffCheck`.
  - `drone_battery`: `drain_multiplier(config, speed_mps, climb_mps, cruise_mps) -> float`; `class DroneBattery(config, cruise_mps, charge=1.0)` with `charge`, `step(dt_s, armed, speed_mps, climb_mps)`, `remaining_flight_s() -> float`, `start_recharge(now)`, `recharge_remaining_s(now) -> float | None`, `update_recharge(now) -> bool`; `time_needed_home(config, route_length_m: float | None, straight_m: float, cruise_mps: float, landing_s: float) -> float`; `NO_ACTION = "none"`, `RETURN = "return"`, `LAND_NOW = "land_now"`; `@dataclass(frozen=True) BatteryVerdict(remaining_s, needed_s, margin_s, action, warning)`; `battery_verdict(config, remaining_s, needed_s) -> BatteryVerdict`.

- [ ] **Step 1: Write the failing tests**

Create `adapters/test/test_drone_config.py`:

```python
"""The drone's mission configuration."""

from types import SimpleNamespace as NS

import pytest

from adapters.drone_config import BatteryConfig, DroneConfig

FLIGHT = NS(cruise_mps=3.0, max_mps=5.0, height_band_m=(0.8, 2.5), takeoff_height_m=1.2)


def test_defaults_are_the_design_values():
    battery = BatteryConfig()
    assert battery.flight_time_s == 20 * 60
    assert battery.recharge_s == 300.0
    assert battery.takeoff_min == 0.40
    assert battery.auto_relaunch is False
    assert battery.reserve_s == 120.0
    assert battery.critical_s == 60.0
    assert (battery.route_factor, battery.straight_factor) == (1.3, 1.5)


def test_session_config_overrides_battery_and_flight():
    fleet = {
        "drone": {
            "takeoff_height_m": 1.5,
            "battery": {"auto_relaunch": True, "recharge_s": 0},
        }
    }
    config = DroneConfig.from_session(fleet, FLIGHT, 0.354, 0.125)
    assert config.takeoff_height_m == 1.5
    assert config.cruise_mps == 3.0
    assert config.battery.auto_relaunch is True
    assert config.battery.recharge_s == 0.0
    assert DroneConfig.from_session({}, FLIGHT, 0.354, 0.125).battery == BatteryConfig()


@pytest.mark.parametrize(
    "fleet",
    [
        {"drone": {"battery": {"recharge_minutes": 5}}},
        {"drone": {"cruise": 4.0}},
        {"drone": {"takeoff_height_m": 3.0}},
        {"drone": {"battery": {"takeoff_min": 1.5}}},
    ],
)
def test_mistakes_in_the_session_config_are_refused(fleet):
    with pytest.raises(ValueError):
        DroneConfig.from_session(fleet, FLIGHT, 0.354, 0.125)


def test_explore_here_region_and_teleop_limits_have_defaults_and_can_be_set():
    config = DroneConfig.from_session({}, FLIGHT, 0.354, 0.125)
    assert (
        config.explore_half_extent_m,
        config.explore_below_m,
        config.explore_above_m,
    ) == (5.0, 10.0, 2.0)
    assert (config.teleop_mps, config.teleop_yaw_rate_rps) == (1.0, 1.0)
    fleet = {"drone": {"explore_half_extent_m": 8, "explore_below_m": 0, "teleop_mps": 0.5}}
    config = DroneConfig.from_session(fleet, FLIGHT, 0.354, 0.125)
    assert (config.explore_half_extent_m, config.explore_below_m) == (8.0, 0.0)
    assert config.teleop_mps == 0.5


@pytest.mark.parametrize(
    "fleet",
    [
        {"drone": {"explore_half_extent_m": 0}},
        {"drone": {"explore_below_m": -1}},
        {"drone": {"explore_below_m": 0, "explore_above_m": 0}},
        {"drone": {"teleop_mps": 0}},
    ],
)
def test_an_empty_explore_region_or_no_teleop_speed_is_refused(fleet):
    with pytest.raises(ValueError):
        DroneConfig.from_session(fleet, FLIGHT, 0.354, 0.125)


def test_landing_time_is_the_descent_plus_settling():
    config = DroneConfig(descent_mps=0.4)
    assert config.landing_s(1.2) == pytest.approx(1.2 / 0.4 + 2.0)
```

Create `adapters/test/test_flight_state.py`:

```python
"""Flight states and the take-off conditions."""

import pytest

from adapters.flight_state import (
    AIRBORNE,
    EMERGENCY_LANDING,
    FLYING,
    LANDED,
    LANDING,
    RETURNING,
    TAKING_OFF,
    FlightStateError,
    FlightStateMachine,
    takeoff_check,
)


def test_the_normal_cycle():
    machine = FlightStateMachine(0.0)
    for step, state in enumerate(
        (TAKING_OFF, FLYING, RETURNING, LANDING, LANDED), start=1
    ):
        machine.go(state, float(step))
    assert machine.state == LANDED and machine.since == 5.0


@pytest.mark.parametrize("state", [TAKING_OFF, FLYING, RETURNING, LANDING])
def test_emergency_landing_from_any_flying_state(state):
    machine = FlightStateMachine()
    machine.state = state
    assert machine.can(EMERGENCY_LANDING)


@pytest.mark.parametrize(
    "start, target",
    [
        (LANDED, FLYING),
        (LANDED, LANDING),
        (LANDED, EMERGENCY_LANDING),
        (EMERGENCY_LANDING, FLYING),
        (FLYING, TAKING_OFF),
    ],
)
def test_impossible_transitions_are_refused(start, target):
    machine = FlightStateMachine()
    machine.state = start
    with pytest.raises(FlightStateError):
        machine.go(target, 1.0)
    assert machine.state == start


def test_airborne_is_everything_but_landed():
    assert LANDED not in AIRBORNE and FLYING in AIRBORNE and TAKING_OFF in AIRBORNE


def test_takeoff_is_allowed_when_landed_charged_and_clear():
    assert takeoff_check(LANDED, 0.8, 0.4, True, None).allowed


def test_takeoff_reasons():
    assert "40%" in takeoff_check(LANDED, 0.32, 0.4, True, None).reason
    assert "not clear" in takeoff_check(LANDED, 0.8, 0.4, False, None).reason
    assert "already taking off" in takeoff_check(TAKING_OFF, 0.8, 0.4, True, None).reason
    assert "already flying" in takeoff_check(FLYING, 0.8, 0.4, True, None).reason


def test_takeoff_while_recharging_is_refused():
    check = takeoff_check(LANDED, 0.9, 0.4, True, 120.0)
    assert not check.allowed and "recharging" in check.reason and "120" in check.reason
```

Create `adapters/test/test_drone_battery.py`:

```python
"""The simulated battery and the return budget."""

import pytest

from adapters.drone_battery import (
    LAND_NOW,
    NO_ACTION,
    RETURN,
    DroneBattery,
    battery_verdict,
    drain_multiplier,
    time_needed_home,
)
from adapters.drone_config import BatteryConfig

CONFIG = BatteryConfig()


def test_twenty_minutes_of_hover_empty_the_battery():
    battery = DroneBattery(CONFIG, cruise_mps=3.0)
    for _ in range(1200):
        battery.step(1.0, armed=True, speed_mps=0.0, climb_mps=0.0)
    assert battery.charge == pytest.approx(0.0, abs=1e-9)


def test_speed_and_climb_drain_faster_and_descent_does_not_refund():
    assert drain_multiplier(CONFIG, 3.0, 0.0, 3.0) == pytest.approx(1.15)
    assert drain_multiplier(CONFIG, 0.0, 1.0, 3.0) == pytest.approx(1.5)
    assert drain_multiplier(CONFIG, 0.0, -1.0, 3.0) == pytest.approx(1.0)


def test_no_drain_when_disarmed():
    battery = DroneBattery(CONFIG, cruise_mps=3.0, charge=0.5)
    battery.step(600.0, armed=False, speed_mps=0.0, climb_mps=0.0)
    assert battery.charge == 0.5


def test_remaining_time_is_at_cruise():
    battery = DroneBattery(CONFIG, cruise_mps=3.0, charge=0.5)
    assert battery.remaining_flight_s() == pytest.approx(600.0 / 1.15)


def test_recharge_refills_after_recharge_s():
    battery = DroneBattery(CONFIG, cruise_mps=3.0, charge=0.2)
    battery.start_recharge(100.0)
    assert battery.recharge_remaining_s(250.0) == pytest.approx(150.0)
    assert battery.update_recharge(399.0) is False and battery.charge == 0.2
    assert battery.update_recharge(400.0) is True and battery.charge == 1.0
    assert battery.recharge_remaining_s(400.0) is None


def test_zero_recharge_is_an_instant_swap():
    battery = DroneBattery(BatteryConfig(recharge_s=0.0), cruise_mps=3.0, charge=0.2)
    battery.start_recharge(100.0)
    assert battery.charge == 1.0 and battery.recharge_remaining_s(100.0) is None


def test_the_route_home_is_padded_by_the_route_factor():
    needed = time_needed_home(CONFIG, 300.0, 100.0, 3.0, landing_s=5.0)
    assert needed == pytest.approx(300.0 * 1.3 / 3.0 + 5.0 + 120.0)


def test_unknown_route_uses_the_straight_line_fallback():
    needed = time_needed_home(CONFIG, None, 100.0, 3.0, landing_s=5.0)
    assert needed == pytest.approx(100.0 * 1.5 / 3.0 + 5.0 + 120.0)
    assert needed > CONFIG.reserve_s + 5.0


def test_verdicts():
    assert battery_verdict(CONFIG, 900.0, 300.0).action == NO_ACTION
    assert not battery_verdict(CONFIG, 900.0, 300.0).warning
    assert battery_verdict(CONFIG, 400.0, 300.0).warning
    assert battery_verdict(CONFIG, 300.0, 300.0).action == RETURN
    assert battery_verdict(CONFIG, 55.0, 30.0).action == LAND_NOW
    verdict = battery_verdict(CONFIG, 500.0, 320.0)
    assert verdict.margin_s == pytest.approx(180.0)
```

- [ ] **Step 2: Run them to see them fail**

Run: `server/.venv/bin/pytest adapters/test/test_drone_config.py adapters/test/test_flight_state.py adapters/test/test_drone_battery.py -q`
Expected: FAIL with `ModuleNotFoundError: No module named 'adapters.drone_config'`.

- [ ] **Step 3: Write `adapters/drone_config.py`**

```python
"""The drone's mission parameters (drone scout design §2, §4).

Flight limits come from the platform (`spawn_fleet.FlightSpec`); the session
config may adjust the mission under `fleet.drone`:

    fleet:
      drone:
        takeoff_height_m: 1.2
        height_band_m: [0.8, 2.5]
        # "Explore here": the box around the clicked point.
        explore_half_extent_m: 5.0
        explore_below_m: 10.0
        explore_above_m: 2.0
        teleop_mps: 1.0          # teleoperation speed along the heading
        battery:
          recharge_s: 300        # 0 = instant swap
          auto_relaunch: true
          takeoff_min: 0.4

Unknown keys are refused: a misspelt battery setting must not silently leave
the default in force.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field, fields
import math
from typing import Any


def _number(value, where: str) -> float:
    if isinstance(value, bool):
        raise ValueError(f"{where} must be a number, got {value!r}")
    try:
        number = float(value)
    except (TypeError, ValueError):
        raise ValueError(f"{where} must be a number, got {value!r}") from None
    if not math.isfinite(number):
        raise ValueError(f"{where} must be finite")
    return number


@dataclass(frozen=True)
class BatteryConfig:
    """The simulated battery. Flight time is at hover; speed and climb cost more."""

    flight_time_s: float = 1200.0
    speed_coeff: float = 0.15
    climb_coeff: float = 0.5
    climb_ref_mps: float = 1.0
    recharge_s: float = 300.0
    takeoff_min: float = 0.40
    auto_relaunch: bool = False
    reserve_s: float = 120.0
    critical_s: float = 60.0
    route_factor: float = 1.3
    straight_factor: float = 1.5
    warn_margin_s: float = 180.0

    def __post_init__(self) -> None:
        if self.flight_time_s <= 0.0 or self.climb_ref_mps <= 0.0:
            raise ValueError("battery flight_time_s and climb_ref_mps must be > 0")
        for name in (
            "speed_coeff",
            "climb_coeff",
            "recharge_s",
            "reserve_s",
            "critical_s",
            "warn_margin_s",
        ):
            if getattr(self, name) < 0.0:
                raise ValueError(f"battery.{name} must be >= 0")
        if not 0.0 <= self.takeoff_min <= 1.0:
            raise ValueError("battery.takeoff_min is a fraction in [0, 1]")
        if self.route_factor < 1.0 or self.straight_factor < 1.0:
            raise ValueError("battery route and straight-line factors must be >= 1")


@dataclass(frozen=True)
class DroneConfig:
    cruise_mps: float = 3.0
    max_mps: float = 5.0
    height_band_m: tuple[float, float] = (0.8, 2.5)
    takeoff_height_m: float = 1.2
    climb_mps: float = 0.8
    descent_mps: float = 0.4
    takeoff_hold_s: float = 2.0
    # Below this vertical speed, with the setpoint under the drone, it has
    # touched down.
    touchdown_speed_mps: float = 0.05
    home_tolerance_m: float = 1.0
    footprint_radius_m: float = 0.354
    base_height_m: float = 0.125
    # "Explore here" (§3.5): the region explored around the clicked point,
    # +/- half extent horizontally, below and above it vertically.
    explore_half_extent_m: float = 5.0
    explore_below_m: float = 10.0
    explore_above_m: float = 2.0
    # Teleoperation (§5): speed along the heading and yaw rate. Climb and
    # descent use climb_mps and descent_mps.
    teleop_mps: float = 1.0
    teleop_yaw_rate_rps: float = 1.0
    battery: BatteryConfig = field(default_factory=BatteryConfig)

    def __post_init__(self) -> None:
        low, high = self.height_band_m
        if not 0.0 < low < high:
            raise ValueError("drone height_band_m must be 0 < low < high")
        if not low <= self.takeoff_height_m <= high:
            raise ValueError("drone takeoff_height_m must lie in the height band")
        if self.climb_mps <= 0.0 or self.descent_mps <= 0.0:
            raise ValueError("drone climb and descent speeds must be > 0")
        if self.explore_half_extent_m <= 0.0:
            raise ValueError("drone explore_half_extent_m must be > 0")
        if self.explore_below_m < 0.0 or self.explore_above_m < 0.0:
            raise ValueError("drone explore_below_m and explore_above_m must be >= 0")
        if self.explore_below_m + self.explore_above_m <= 0.0:
            raise ValueError("the drone's explore region needs a height range")
        if self.teleop_mps <= 0.0 or self.teleop_yaw_rate_rps <= 0.0:
            raise ValueError("drone teleop speeds must be > 0")

    def landing_s(self, height_m: float) -> float:
        """Time to descend `height_m` and settle."""
        return max(0.0, float(height_m)) / self.descent_mps + 2.0

    @classmethod
    def from_session(
        cls,
        fleet_cfg: Mapping[str, Any] | None,
        flight_spec,
        footprint_radius_m: float,
        base_height_m: float,
    ) -> "DroneConfig":
        block = dict((fleet_cfg or {}).get("drone") or {})
        battery_block = dict(block.pop("battery", None) or {})
        numbers = (
            "climb_mps",
            "descent_mps",
            "explore_half_extent_m",
            "explore_below_m",
            "explore_above_m",
            "teleop_mps",
        )
        allowed = {"height_band_m", "takeoff_height_m", *numbers}
        unknown = set(block) - allowed
        if unknown:
            raise ValueError(f"unknown fleet.drone keys {sorted(unknown)}")
        battery_fields = {f.name: f for f in fields(BatteryConfig)}
        unknown = set(battery_block) - set(battery_fields)
        if unknown:
            raise ValueError(f"unknown fleet.drone.battery keys {sorted(unknown)}")
        battery_values = {}
        for name, value in battery_block.items():
            if name == "auto_relaunch":
                if not isinstance(value, bool):
                    raise ValueError("fleet.drone.battery.auto_relaunch must be true/false")
                battery_values[name] = value
            else:
                battery_values[name] = _number(value, f"fleet.drone.battery.{name}")
        band = block.get("height_band_m", flight_spec.height_band_m)
        try:
            band = tuple(_number(v, "fleet.drone.height_band_m") for v in band)
        except TypeError:
            raise ValueError("fleet.drone.height_band_m must be [low, high]") from None
        if len(band) != 2:
            raise ValueError("fleet.drone.height_band_m must be [low, high]")
        extra = {
            name: _number(block[name], f"fleet.drone.{name}")
            for name in numbers
            if name in block
        }
        return cls(
            cruise_mps=float(flight_spec.cruise_mps),
            max_mps=float(flight_spec.max_mps),
            height_band_m=band,
            takeoff_height_m=_number(
                block.get("takeoff_height_m", flight_spec.takeoff_height_m),
                "fleet.drone.takeoff_height_m",
            ),
            footprint_radius_m=float(footprint_radius_m),
            base_height_m=float(base_height_m),
            battery=BatteryConfig(**battery_values),
            **extra,
        )
```

- [ ] **Step 4: Write `adapters/flight_state.py`**

```python
"""The drone's flight states (drone scout design §4.1).

landed (disarmed) -> taking_off -> flying (hovering, exploring or flying to
a goal) -> returning -> landing -> landed; emergency_landing from any flying
state. A landing that is called off (the ground turned out unsafe) goes back
to flying. The state is published in the fleet status.
"""

from __future__ import annotations

from dataclasses import dataclass

LANDED = "landed"
TAKING_OFF = "taking_off"
FLYING = "flying"
RETURNING = "returning"
LANDING = "landing"
EMERGENCY_LANDING = "emergency_landing"
FLIGHT_STATES = (LANDED, TAKING_OFF, FLYING, RETURNING, LANDING, EMERGENCY_LANDING)
AIRBORNE = frozenset(FLIGHT_STATES) - {LANDED}

_TRANSITIONS = {
    LANDED: {TAKING_OFF},
    TAKING_OFF: {FLYING, LANDING, EMERGENCY_LANDING},
    FLYING: {RETURNING, LANDING, EMERGENCY_LANDING},
    RETURNING: {FLYING, LANDING, EMERGENCY_LANDING},
    LANDING: {LANDED, FLYING, EMERGENCY_LANDING},
    EMERGENCY_LANDING: {LANDED},
}


class FlightStateError(ValueError):
    pass


class FlightStateMachine:
    def __init__(self, now: float = 0.0) -> None:
        self.state = LANDED
        self.since = float(now)

    def can(self, new: str) -> bool:
        return new in _TRANSITIONS[self.state]

    def go(self, new: str, now: float) -> None:
        if not self.can(new):
            raise FlightStateError(f"cannot go from {self.state} to {new}")
        self.state = new
        self.since = float(now)


@dataclass(frozen=True)
class TakeoffCheck:
    allowed: bool
    reason: str | None = None


def takeoff_check(
    state: str,
    battery_fraction: float,
    takeoff_min: float,
    space_above_clear: bool,
    recharge_remaining_s: float | None,
) -> TakeoffCheck:
    """Whether the drone may take off now, and why not (§4.2)."""
    if state == TAKING_OFF:
        return TakeoffCheck(False, "already taking off")
    if state != LANDED:
        return TakeoffCheck(False, "already flying")
    if recharge_remaining_s is not None and recharge_remaining_s > 0.0:
        return TakeoffCheck(False, f"recharging ({recharge_remaining_s:.0f} s left)")
    if battery_fraction < takeoff_min:
        return TakeoffCheck(
            False,
            f"battery {battery_fraction * 100:.0f}% is below the "
            f"{takeoff_min * 100:.0f}% take-off minimum",
        )
    if not space_above_clear:
        return TakeoffCheck(False, "the space above is not clear")
    return TakeoffCheck(True)
```

- [ ] **Step 5: Write `adapters/drone_battery.py`**

```python
"""The drone's simulated battery and the time it needs to get home (§2, §4.3).

A full battery flies `flight_time_s` at hover. Flying drains faster with the
square of speed (relative to cruise) and with climb; descending does not give
charge back, and a landed, disarmed drone draws nothing. Remaining flight time
is quoted at cruise, the rate the drone flies home at.
"""

from __future__ import annotations

from dataclasses import dataclass

from adapters.drone_config import BatteryConfig

NO_ACTION = "none"
RETURN = "return"
LAND_NOW = "land_now"


def drain_multiplier(
    config: BatteryConfig, speed_mps: float, climb_mps: float, cruise_mps: float
) -> float:
    return (
        1.0
        + config.speed_coeff * (max(0.0, speed_mps) / cruise_mps) ** 2
        + config.climb_coeff * max(0.0, climb_mps) / config.climb_ref_mps
    )


class DroneBattery:
    def __init__(
        self, config: BatteryConfig, cruise_mps: float, charge: float = 1.0
    ) -> None:
        self.config = config
        self.cruise_mps = float(cruise_mps)
        self.charge = min(1.0, max(0.0, float(charge)))
        self._recharged_at: float | None = None

    def step(
        self, dt_s: float, armed: bool, speed_mps: float, climb_mps: float
    ) -> None:
        if not armed or dt_s <= 0.0:
            return
        rate = drain_multiplier(self.config, speed_mps, climb_mps, self.cruise_mps)
        self.charge = max(0.0, self.charge - dt_s * rate / self.config.flight_time_s)

    def remaining_flight_s(self) -> float:
        at_cruise = drain_multiplier(self.config, self.cruise_mps, 0.0, self.cruise_mps)
        return self.charge * self.config.flight_time_s / at_cruise

    def start_recharge(self, now: float) -> None:
        if self.config.recharge_s <= 0.0:
            self.charge = 1.0
            self._recharged_at = None
        else:
            self._recharged_at = now + self.config.recharge_s

    def recharge_remaining_s(self, now: float) -> float | None:
        if self._recharged_at is None:
            return None
        return max(0.0, self._recharged_at - now)

    def update_recharge(self, now: float) -> bool:
        """Finish a due recharge; True exactly when it finished now."""
        if self._recharged_at is None or now < self._recharged_at:
            return False
        self.charge = 1.0
        self._recharged_at = None
        return True


def time_needed_home(
    config: BatteryConfig,
    route_length_m: float | None,
    straight_m: float,
    cruise_mps: float,
    landing_s: float,
) -> float:
    """Route home at cruise x route_factor, else straight line x
    straight_factor; plus landing and the reserve."""
    if route_length_m is not None:
        distance = route_length_m * config.route_factor
    else:
        distance = straight_m * config.straight_factor
    return distance / cruise_mps + landing_s + config.reserve_s


@dataclass(frozen=True)
class BatteryVerdict:
    remaining_s: float
    needed_s: float
    margin_s: float
    action: str
    warning: bool


def battery_verdict(
    config: BatteryConfig, remaining_s: float, needed_s: float
) -> BatteryVerdict:
    margin = remaining_s - needed_s
    if remaining_s <= config.critical_s:
        action = LAND_NOW
    elif remaining_s <= needed_s:
        action = RETURN
    else:
        action = NO_ACTION
    return BatteryVerdict(
        remaining_s, needed_s, margin, action, margin <= config.warn_margin_s
    )
```

- [ ] **Step 6: Run the tests and commit**

```bash
server/.venv/bin/pytest adapters/test/test_drone_config.py adapters/test/test_flight_state.py adapters/test/test_drone_battery.py -q
black adapters/drone_config.py adapters/flight_state.py adapters/drone_battery.py adapters/test/test_drone_config.py adapters/test/test_flight_state.py adapters/test/test_drone_battery.py
git add adapters/drone_config.py adapters/flight_state.py adapters/drone_battery.py \
  adapters/test/test_drone_config.py adapters/test/test_flight_state.py adapters/test/test_drone_battery.py
git commit -m "Model the drone's flight states, battery and return budget"
```

Expected: all pass before the commit.

---

### Task 13: MGG paths to EGO waypoints, EGO progress, the landing ground and the route home

**Implementer note (Task 10 review):** Keep the rolling map's vertical window at 8 m.
Consecutive EGO goals must lie within **3.5 m of the drone's current height**,
leaving 0.4–0.5 m margin above and 0.5–0.6 m below to the vertical window edge. Subdivide climbs and descents
(including the initial leg from current odometry) before handing them to EGO;
add route-spacing tests. The 7.5 m local planning horizon fits horizontally,
not vertically. Do not rely on EGO to stop at an out-of-window goal: planning
can fail instead.

**Repo:** SwarmDeck `planning-refactor`.

**Files:**
- Create: `adapters/ego_route.py`, `adapters/landing_ground.py`
- Create: `adapters/test/test_ego_route.py`, `adapters/test/test_landing_ground.py`
- Modify: `adapters/exploration.py` (`is_physical_no_progress_failure`), `adapters/test/test_exploration.py`
- Modify: `adapters/objective_planning.py` (`probe_home_route`), `adapters/test/test_objective_planning.py`

**Interfaces:**
- Consumes: `adapters.exploration.PlannerPath`/`PlannerPose`; Task 9's EGO state names; `MggObjectivePlanning._authority`, `_authority_home`, `_goal_in_frame`, `_call_once`, `home`.
- Produces:
  - `ego_route`: `EGO_PLANNING_STATES = frozenset({"GEN_NEW_TRAJ", "REPLAN_TRAJ", "SEQUENTIAL_START", "EMERGENCY_STOP"})`, `EGO_EXECUTING = "EXEC_TRAJ"`, `TRAJECTORY_FAILED_REASON` (format field `seconds`), `NOT_TAKEN_REASON`, outcomes `CONTINUE`, `NEXT`, `ARRIVED`, `FAILED`, `ego_waypoints(plan, spacing_m=4.0, max_vertical_m=3.0) -> tuple[tuple[float, float, float], ...]`, `within_height_band(waypoints, ground_at, band) -> tuple[tuple[float, float, float], ...]` (scouting keeps to the preferred height band above observed ground), `plan_length_m(plan) -> float`, `class EgoRoute(waypoints, frame_id, started_at, handoff_m=1.5, arrival_m=0.5, plan_timeout_s=3.0)` with `index`, `target() -> tuple`, `is_final() -> bool`, `observe(now, position, fsm_state) -> str`, `failure_reason() -> str | None`.
  - `landing_ground`: `@dataclass(frozen=True) LandingCheck(safe, x, y, ground_z, reason=None)`, `class GroundPatchMap(cell_m=0.2, radius_m=15.0, below_m=0.3)` with `add_points(points: np.ndarray, sensor: tuple[float, float, float])`, `top(x, y) -> float | None`; `landing_check(ground, x, y, footprint_radius, flat_tol_m=0.10, min_observed=0.9) -> LandingCheck`; `nearest_safe_site(ground, x, y, footprint_radius, search_m=3.0, step_m=0.4) -> LandingCheck`; `space_above_clear(points: np.ndarray, x, y, z_ground, height_m, radius_m=2.0) -> bool`.
  - `is_physical_no_progress_failure` also matches `trajectory failed …; replanning` (so exploration replans after an EGO failure, spec §3.2).
  - `MggObjectivePlanning.probe_home_route() -> tuple[str, str, PlannerPath | None]` (drives nothing).

- [ ] **Step 1: Write the failing tests**

Create `adapters/test/test_ego_route.py`:

```python
"""MGG's paths as EGO-Planner goals, and following EGO's progress."""

import math

import pytest

from adapters.ego_route import (
    ARRIVED,
    CONTINUE,
    FAILED,
    NEXT,
    EgoRoute,
    ego_waypoints,
    plan_length_m,
)
from adapters.exploration import PlannerPath, PlannerPose


def path(*points):
    return PlannerPath(
        "robot_4/odom",
        1,
        tuple(PlannerPose(x, y, z, 0.0, 0.0, 0.0, 1.0) for x, y, z in points),
    )


def test_waypoints_are_spaced_and_end_at_the_path_end():
    points = ego_waypoints(path((0, 0, 1), (10, 0, 1), (10, 10, 1)), spacing_m=4.0)
    assert points[-1] == (10.0, 10.0, 1.0)
    steps = [math.dist(a, b) for a, b in zip(((0.0, 0.0, 1.0),) + points, points)]
    assert all(step <= 4.0 + 1e-9 for step in steps)
    assert points[0] == pytest.approx((4.0, 0.0, 1.0))


def test_deep_descent_is_split_within_the_rolling_window():
    """EGO's window is 8 m high: a 10 m drop must arrive in reachable steps."""
    points = ego_waypoints(path((0, 0, 1.2), (0.5, 0, -8.8)), max_vertical_m=3.0)
    heights = [1.2] + [p[2] for p in points]
    assert all(abs(b - a) <= 3.0 + 1e-9 for a, b in zip(heights, heights[1:]))
    assert points[-1] == (0.5, 0.0, -8.8)


def test_a_single_pose_path_is_its_own_waypoint():
    assert ego_waypoints(path((2, 3, 1))) == ((2.0, 3.0, 1.0),)


def test_a_waypoint_right_before_the_end_is_dropped():
    points = ego_waypoints(path((0, 0, 1), (4.5, 0, 1)), spacing_m=4.0)
    assert points == ((4.5, 0.0, 1.0),)


def test_scouting_waypoints_keep_to_the_height_band_over_observed_ground():
    from adapters.ego_route import within_height_band

    def ground_at(x, y):
        return 0.0 if x < 8.0 else None

    points = ((0.0, 0.0, 0.2), (5.0, 0.0, 4.0), (9.0, 0.0, 6.0))
    assert within_height_band(points, ground_at, (0.8, 2.5)) == (
        (0.0, 0.0, 0.8),
        (5.0, 0.0, 2.5),
        (9.0, 0.0, 6.0),
    )


def test_plan_length_is_three_dimensional():
    assert plan_length_m(path((0, 0, 0), (3, 4, 0), (3, 4, 12))) == pytest.approx(17.0)


def route():
    return EgoRoute(((4.0, 0.0, 1.0), (8.0, 0.0, 1.0)), "robot_4/odom", 0.0)


def test_the_next_goal_is_handed_over_before_arrival():
    r = route()
    assert r.observe(1.0, (1.0, 0.0, 1.0), "EXEC_TRAJ") == CONTINUE
    assert r.observe(2.0, (2.8, 0.0, 1.0), "EXEC_TRAJ") == NEXT
    assert r.target() == (8.0, 0.0, 1.0) and r.is_final()


def test_the_end_is_reached_within_the_arrival_tolerance():
    r = route()
    r.observe(1.0, (3.0, 0.0, 1.0), "EXEC_TRAJ")
    assert r.observe(2.0, (7.3, 0.0, 1.0), "EXEC_TRAJ") == CONTINUE
    assert r.observe(3.0, (7.7, 0.1, 1.0), "WAIT_TARGET") == ARRIVED


def test_ego_stuck_planning_is_a_trajectory_failure():
    r = route()
    assert r.observe(1.0, (0.0, 0.0, 1.0), "GEN_NEW_TRAJ") == CONTINUE
    assert r.observe(3.9, (0.0, 0.0, 1.0), "GEN_NEW_TRAJ") == CONTINUE
    assert r.observe(4.1, (0.0, 0.0, 1.0), "REPLAN_TRAJ") == FAILED
    assert r.failure_reason().startswith("trajectory failed")


def test_a_goal_ego_never_takes_is_a_failure():
    r = route()
    assert r.observe(5.0, (0.0, 0.0, 1.0), "WAIT_TARGET") == CONTINUE
    assert r.observe(6.1, (0.0, 0.0, 1.0), "WAIT_TARGET") == FAILED
    assert "did not take" in r.failure_reason()


def test_planning_between_executions_is_fine():
    r = route()
    r.observe(1.0, (0.0, 0.0, 1.0), "EXEC_TRAJ")
    assert r.observe(2.0, (0.5, 0.0, 1.0), "REPLAN_TRAJ") == CONTINUE
    assert r.observe(2.5, (0.9, 0.0, 1.0), "EXEC_TRAJ") == CONTINUE
    assert r.observe(4.4, (1.2, 0.0, 1.0), "REPLAN_TRAJ") == CONTINUE
```

Create `adapters/test/test_landing_ground.py`:

```python
"""Is the ground under the drone observed and flat enough to land on?"""

import math

import numpy as np
import pytest

from adapters.landing_ground import (
    GroundPatchMap,
    landing_check,
    nearest_safe_site,
    space_above_clear,
)


def floor(x0, x1, y0, y1, z, step=0.05):
    xs, ys = np.meshgrid(np.arange(x0, x1, step), np.arange(y0, y1, step))
    return np.column_stack([xs.ravel(), ys.ravel(), np.full(xs.size, z)])


def test_observed_flat_ground_is_safe():
    ground = GroundPatchMap()
    ground.add_points(floor(-2, 2, -2, 2, 0.0), sensor=(0.0, 0.0, 1.5))
    check = landing_check(ground, 0.0, 0.0, 0.354)
    assert check.safe and abs(check.ground_z - 0.0) < 0.01


def test_unobserved_ground_is_refused():
    ground = GroundPatchMap()
    ground.add_points(floor(1.0, 3.0, -2, 2, 0.0), sensor=(0.0, 0.0, 1.5))
    check = landing_check(ground, 0.0, 0.0, 0.354)
    assert not check.safe and "not observed" in check.reason


def test_a_step_under_the_footprint_is_not_flat():
    ground = GroundPatchMap()
    points = np.vstack(
        [floor(-2, 0.0, -2, 2, 0.0), floor(0.0, 2, -2, 2, 0.3)]
    )
    ground.add_points(points, sensor=(0.0, 0.0, 1.5))
    check = landing_check(ground, 0.0, 0.0, 0.354)
    assert not check.safe and "not flat" in check.reason


def test_the_nearest_safe_spot_is_found_within_a_few_metres():
    ground = GroundPatchMap()
    points = np.vstack(
        [floor(-3, 0.5, -3, 3, 0.0), floor(0.5, 3, -3, 3, 0.4)]
    )
    ground.add_points(points, sensor=(0.6, 0.0, 1.5))
    site = nearest_safe_site(ground, 0.6, 0.0, 0.354)
    # The first ring (0.4 m) already clears the step on one side or the other.
    assert site.safe
    assert math.hypot(site.x - 0.6, site.y) == pytest.approx(0.4)
    none = nearest_safe_site(GroundPatchMap(), 0.0, 0.0, 0.354)
    assert not none.safe and "within 3" in none.reason


def test_points_above_the_sensor_band_are_not_ground():
    ground = GroundPatchMap()
    ground.add_points(floor(-2, 2, -2, 2, 1.4), sensor=(0.0, 0.0, 1.5))
    assert ground.top(0.0, 0.0) is None


def test_far_cells_are_forgotten():
    ground = GroundPatchMap(radius_m=5.0)
    ground.add_points(floor(-1, 1, -1, 1, 0.0), sensor=(0.0, 0.0, 1.5))
    ground.add_points(floor(19, 21, -1, 1, 0.0), sensor=(20.0, 0.0, 1.5))
    assert ground.top(0.0, 0.0) is None and ground.top(20.0, 0.0) is not None


def test_space_above_is_clear_without_a_low_ceiling():
    walls = floor(-3, 3, 2.9, 3.0, 0.5)
    assert space_above_clear(walls, 0.0, 0.0, 0.0, 1.2)
    ceiling = floor(-2, 2, -2, 2, 1.0)
    assert not space_above_clear(ceiling, 0.0, 0.0, 0.0, 1.2)
```

Append to `adapters/test/test_exploration.py`:

```python
def test_an_ego_trajectory_failure_is_replanned_like_no_progress():
    from adapters.ego_route import TRAJECTORY_FAILED_REASON
    from adapters.exploration import is_physical_no_progress_failure

    assert is_physical_no_progress_failure(TRAJECTORY_FAILED_REASON.format(seconds=3))
```

Append to `adapters/test/test_objective_planning.py`:

```python
def test_the_route_home_is_probed_without_driving(monkeypatch):
    seen = []

    def respond(request):
        seen.append(request)
        return response_for(request, [pose(0, 0), pose(1.5, 0), pose(3.0, 0)])

    bridge, planner, _client = rig(monkeypatch, respond)
    planner.home = {"x": 3.0, "y": 0.0}
    outcome, reason, plan = planner.probe_home_route()
    assert outcome == "ready" and reason == ""
    assert seen[0].objective == Request.RETURN_HOME
    assert [(p.x, p.y) for p in plan.poses][-1] == (3.0, 0.0)
    bridge.follow_path.assert_not_called()


def test_no_home_means_no_probe(monkeypatch):
    bridge, planner, client = rig(monkeypatch, response_for)
    planner.home = None
    outcome, _reason, plan = planner.probe_home_route()
    assert outcome == "failed" and plan is None
    client.call_async.assert_not_called()
```

- [ ] **Step 2: Run them to see them fail**

Run: `server/.venv/bin/pytest adapters/test/test_ego_route.py adapters/test/test_landing_ground.py adapters/test/test_exploration.py adapters/test/test_objective_planning.py -q`
Expected: FAIL (`ModuleNotFoundError: No module named 'adapters.ego_route'`, `AttributeError: ... 'probe_home_route'`).

- [ ] **Step 3: Write `adapters/ego_route.py`**

```python
"""MGG's paths handed to EGO-Planner, and EGO's progress (drone scout §3.2).

MGG plans a whole path; EGO flies to one goal at a time and smooths between
them. The path's waypoints become a sequence of EGO goals, spaced so EGO can
smooth between them and so each lies within reach of EGO's rolling map (8 m
tall: a 10 m descent is split), ending exactly at the path's final pose. The
next goal is handed over shortly before the current one is reached, so the
drone does not stop at each.

EGO reports its state (`planning/fsm_state`). Planning that does not produce
a trajectory within `plan_timeout_s` is a trajectory failure, worded so that
exploration and objective planning replan as after a no-progress failure.
"""

from __future__ import annotations

import math

EGO_EXECUTING = "EXEC_TRAJ"
EGO_PLANNING_STATES = frozenset(
    {"GEN_NEW_TRAJ", "REPLAN_TRAJ", "SEQUENTIAL_START", "EMERGENCY_STOP"}
)
TRAJECTORY_FAILED_REASON = (
    "trajectory failed: EGO-Planner found no collision-free trajectory for "
    "{seconds:.0f} s; replanning"
)
NOT_TAKEN_REASON = (
    "trajectory failed: EGO-Planner did not take the goal within {seconds:.0f} s; "
    "replanning"
)
CONTINUE = "continue"
NEXT = "next"
ARRIVED = "arrived"
FAILED = "failed"


def _lerp(a, b, t):
    return tuple(a[i] + (b[i] - a[i]) * t for i in range(3))


def ego_waypoints(plan, spacing_m: float = 4.0, max_vertical_m: float = 3.0):
    """Goals along the plan: one whenever `spacing_m` of horizontal travel or
    `max_vertical_m` of height change has accumulated, and the final pose."""
    points = [(float(p.x), float(p.y), float(p.z)) for p in plan.poses]
    if len(points) == 1:
        return (points[0],)
    out = []
    progress = 0.0
    for a, b in zip(points, points[1:]):
        horizontal = math.hypot(b[0] - a[0], b[1] - a[1])
        vertical = abs(b[2] - a[2])
        cost = max(horizontal / spacing_m, vertical / max_vertical_m)
        if cost <= 0.0:
            continue
        t = 0.0
        while progress + cost * (1.0 - t) >= 1.0 - 1e-12:
            t += (1.0 - progress) / cost
            out.append(_lerp(a, b, min(1.0, t)))
            progress = 0.0
        progress += cost * (1.0 - t)
    final = points[-1]
    if out and math.dist(out[-1], final) < 1e-6:
        out[-1] = final
    else:
        out.append(final)
    if len(out) >= 2 and math.dist(out[-2], out[-1]) < 1.0:
        del out[-2]
    return tuple(out)


def within_height_band(waypoints, ground_at, band):
    """Scouting waypoints kept within the preferred height band above the
    ground under them (drone scout §2). `ground_at(x, y)` is the observed
    ground there, or None: over unobserved ground MGG's height stands."""
    low, high = band
    out = []
    for x, y, z in waypoints:
        ground = ground_at(x, y)
        if ground is not None:
            z = min(max(z, ground + low), ground + high)
        out.append((x, y, z))
    return tuple(out)


def plan_length_m(plan) -> float:
    points = [(p.x, p.y, p.z) for p in plan.poses]
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))


class EgoRoute:
    """One MGG path being flown by EGO, goal by goal."""

    def __init__(
        self,
        waypoints,
        frame_id: str,
        started_at: float,
        handoff_m: float = 1.5,
        arrival_m: float = 0.5,
        plan_timeout_s: float = 3.0,
    ) -> None:
        if not waypoints:
            raise ValueError("an EGO route needs at least one waypoint")
        self.waypoints = tuple(tuple(float(v) for v in p) for p in waypoints)
        self.frame_id = frame_id
        self.handoff_m = handoff_m
        self.arrival_m = arrival_m
        self.plan_timeout_s = plan_timeout_s
        self.index = 0
        self._goal_sent_at = float(started_at)
        self._planning_since: float | None = None
        self._taken = False
        self._reason: str | None = None

    def target(self):
        return self.waypoints[self.index]

    def is_final(self) -> bool:
        return self.index == len(self.waypoints) - 1

    def failure_reason(self) -> str | None:
        return self._reason

    def observe(self, now: float, position, fsm_state: str | None) -> str:
        if fsm_state == EGO_EXECUTING:
            self._taken = True
            self._planning_since = None
        elif fsm_state in EGO_PLANNING_STATES:
            self._taken = True
            if self._planning_since is None:
                self._planning_since = now
            elif now - self._planning_since >= self.plan_timeout_s:
                self._reason = TRAJECTORY_FAILED_REASON.format(
                    seconds=now - self._planning_since
                )
                return FAILED
        elif not self._taken and now - self._goal_sent_at > 2 * self.plan_timeout_s:
            self._reason = NOT_TAKEN_REASON.format(seconds=now - self._goal_sent_at)
            return FAILED
        distance = math.dist(position, self.target())
        if self.is_final():
            return ARRIVED if distance <= self.arrival_m else CONTINUE
        if distance <= self.handoff_m:
            self.index += 1
            self._goal_sent_at = now
            self._planning_since = None
            self._taken = False
            return NEXT
        return CONTINUE
```

- [ ] **Step 4: Write `adapters/landing_ground.py`**

```python
"""Where the drone may land, from its own lidar (drone scout §4.2).

The ground-robot rule applies: never onto unobserved ground. The drone's
lidar sweeps +/-45 degrees and cannot see straight down, so the ground under
it is remembered from earlier scans: for each 0.2 m cell, the highest return
below the drone (what it would land on), kept within `radius_m` of it. A spot
is safe when every cell under the footprint was observed and their tops agree
to within `flat_tol_m`.
"""

from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class LandingCheck:
    safe: bool
    x: float
    y: float
    ground_z: float | None
    reason: str | None = None


class GroundPatchMap:
    def __init__(
        self, cell_m: float = 0.2, radius_m: float = 15.0, below_m: float = 0.3
    ) -> None:
        self.cell_m = cell_m
        self.radius_m = radius_m
        self.below_m = below_m
        self._tops: dict[tuple[int, int], float] = {}

    def _cell(self, x: float, y: float) -> tuple[int, int]:
        return int(math.floor(x / self.cell_m)), int(math.floor(y / self.cell_m))

    def add_points(self, points: np.ndarray, sensor) -> None:
        sx, sy, sz = (float(v) for v in sensor)
        points = np.asarray(points, dtype=float).reshape(-1, 3)
        below = points[points[:, 2] < sz - self.below_m]
        if below.size:
            cells = np.floor(below[:, :2] / self.cell_m).astype(np.int64)
            unique, inverse = np.unique(cells, axis=0, return_inverse=True)
            tops = np.full(len(unique), -np.inf)
            np.maximum.at(tops, inverse.ravel(), below[:, 2])
            for (cx, cy), top in zip(unique.tolist(), tops.tolist()):
                self._tops[(cx, cy)] = top
        reach = (self.radius_m / self.cell_m) ** 2
        ox, oy = self._cell(sx, sy)
        self._tops = {
            key: top
            for key, top in self._tops.items()
            if (key[0] - ox) ** 2 + (key[1] - oy) ** 2 <= reach
        }

    def top(self, x: float, y: float) -> float | None:
        return self._tops.get(self._cell(x, y))

    def disk(self, x: float, y: float, radius: float) -> list[float | None]:
        span = int(math.ceil(radius / self.cell_m)) + 1
        cx, cy = self._cell(x, y)
        out = []
        for i in range(cx - span, cx + span + 1):
            for j in range(cy - span, cy + span + 1):
                centre_x = (i + 0.5) * self.cell_m
                centre_y = (j + 0.5) * self.cell_m
                if math.hypot(centre_x - x, centre_y - y) <= radius:
                    out.append(self._tops.get((i, j)))
        return out


def landing_check(
    ground: GroundPatchMap,
    x: float,
    y: float,
    footprint_radius: float,
    flat_tol_m: float = 0.10,
    min_observed: float = 0.9,
) -> LandingCheck:
    tops = ground.disk(x, y, footprint_radius + ground.cell_m / 2.0)
    seen = [top for top in tops if top is not None]
    if not tops or len(seen) < min_observed * len(tops):
        return LandingCheck(False, x, y, None, "the ground below is not observed")
    if max(seen) - min(seen) > flat_tol_m:
        return LandingCheck(False, x, y, None, "the ground below is not flat")
    return LandingCheck(True, x, y, max(seen))


def nearest_safe_site(
    ground: GroundPatchMap,
    x: float,
    y: float,
    footprint_radius: float,
    search_m: float = 3.0,
    step_m: float = 0.4,
) -> LandingCheck:
    """The closest safe spot within `search_m`, or why there is none."""
    here = landing_check(ground, x, y, footprint_radius)
    if here.safe:
        return here
    radius = step_m
    while radius <= search_m + 1e-9:
        count = max(8, int(2 * math.pi * radius / step_m))
        for k in range(count):
            angle = 2 * math.pi * k / count
            site = landing_check(
                ground,
                x + radius * math.cos(angle),
                y + radius * math.sin(angle),
                footprint_radius,
            )
            if site.safe:
                return site
        radius += step_m
    return LandingCheck(
        False, x, y, None, f"no safe observed ground within {search_m:g} m"
    )


def space_above_clear(
    points: np.ndarray,
    x: float,
    y: float,
    z_ground: float,
    height_m: float,
    radius_m: float = 2.0,
) -> bool:
    """No return within `radius_m` between 0.3 m above the ground and 0.5 m
    above the take-off height. A +/-45 degree lidar sees a ceiling at its own
    height's distance, hence the wide radius."""
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    near = np.hypot(points[:, 0] - x, points[:, 1] - y) <= radius_m
    band = (points[:, 2] > z_ground + 0.3) & (points[:, 2] <= z_ground + height_m + 0.5)
    return not bool(np.any(near & band))
```

- [ ] **Step 5: Replan after an EGO trajectory failure**

In `adapters/exploration.py`, `is_physical_no_progress_failure`, add a line to the regular expression after `r"|\btilted recovery; replanning\b",`:

```python
            r"|\btrajectory failed\b[^;]*; replanning\b",
```

and add to the docstring: "or the drone's EGO-Planner finding no trajectory (``adapters.ego_route``), which replans as MGG's route choice may be at fault."

- [ ] **Step 6: Probe the route home**

In `adapters/objective_planning.py`, after `probe_route` add:

```python
    def probe_home_route(self):
        """The route home as MGG would plan it now, without driving.

        The drone's battery budget needs the length of the global-graph route
        home every few seconds (drone scout §4.3). Returns (outcome, reason,
        plan) like probe_route.
        """
        authority = deepcopy(self._authority() or {})
        try:
            goal = self._goal_in_frame(
                self._authority_home(authority) or self.home, authority
            )
        except (KeyError, TypeError, ValueError) as exc:
            return "failed", str(exc), None
        return self._call_once("return_home", goal, None, authority=authority)
```

- [ ] **Step 7: Run the tests and commit**

```bash
server/.venv/bin/pytest adapters/test/test_ego_route.py adapters/test/test_landing_ground.py adapters/test/test_exploration.py adapters/test/test_objective_planning.py -q
black adapters/ego_route.py adapters/landing_ground.py adapters/exploration.py adapters/objective_planning.py adapters/test/test_ego_route.py adapters/test/test_landing_ground.py adapters/test/test_exploration.py adapters/test/test_objective_planning.py
git add adapters/ego_route.py adapters/landing_ground.py adapters/exploration.py adapters/objective_planning.py \
  adapters/test/test_ego_route.py adapters/test/test_landing_ground.py adapters/test/test_exploration.py adapters/test/test_objective_planning.py
git commit -m "Split MGG paths into EGO goals and check the ground before landing"
```

Expected: all pass before the commit.

---

### Task 14: The flight supervisor and the teleop setpoint

**Repo:** SwarmDeck `planning-refactor`.

**Files:**
- Create: `adapters/flight_supervisor.py`
- Create: `adapters/test/test_flight_supervisor.py`
- Create: `adapters/drone_teleop.py`, `adapters/test/test_drone_teleop.py`

**Interfaces:**
- Consumes: Task 12 (`DroneConfig`, `BatteryConfig`, `DroneBattery`, `battery_verdict`, `time_needed_home`, `LAND_NOW`, `RETURN`, flight states, `FlightStateMachine`, `takeoff_check`); Task 13 (`LandingCheck`).
- Produces (all ROS-free; the bridge executes the actions):
  - Actions: `@dataclass(frozen=True)` `Hold(x, y, z, yaw)` (fly the adapter setpoint), `Arm(armed: bool)`, `StopExploration()`, `StartExploration()`, `FlyHome()` (start MGG's `return_home` objective), `CancelRoute()`, `LeaveFleet()`, `RejoinFleet()`.
  - `@dataclass(frozen=True) FlightAlert(code, level, message)`; alert codes `takeoff_refused`, `no_safe_ground`, `low_battery_return`, `battery_margin`, `emergency_landing`, `collision`, `setpoints_lost`, `return_retry`, `return_failed`, `recharging`.
  - `@dataclass(frozen=True) FlightInputs(now, pose: tuple[float, float, float, float], speed_mps=0.0, climb_mps=0.0, armed=False, colliding=False, exploring=False, home: tuple[float, float, float] | None = None, home_route_m: float | None = None, setpoints_lost=False)`.
  - `LANDED_REASON = "the drone is landed; take off first"`.
  - The supervisor has no operator-link input: its battery return, landings and relaunch never wait for the link. What a lost link may stop is the bridge's policy (Task 15: teleop only).
  - `drone_teleop` (Step 4): `@dataclass(frozen=True) TeleopCommand(forward_mps, yaw_rate_rps, climb_mps)` with `moving`; `teleop_command(linear, angular, vertical, config: DroneConfig) -> TeleopCommand`; `MAX_STEP_S = 0.2`; `class TeleopSetpoint(leash_m=1.0, clearance_m=0.5)` with `active`, `start(pose, now)`, `stop()`, `step(now, pose, command, ground_z: float | None) -> Hold`.
  - `class FlightSupervisor(config: DroneConfig, battery: DroneBattery, now: float = 0.0)`: `state`, `operator_task`, `alerts() -> list[FlightAlert]`, `route_refusal(objective: str) -> str | None`, `takeoff(inputs, space_above_clear) -> tuple[str | None, list]`, `land(inputs, site: LandingCheck) -> tuple[str | None, list]`, `operator_return(inputs) -> tuple[str | None, list]`, `stop(inputs) -> list`, `route_finished(inputs, objective, succeeded, home_site: LandingCheck | None) -> list`, `tick(inputs, space_above_clear: bool = False) -> list`, `telemetry(now, z: float | None = None) -> dict` (keys `state`, `battery_pct`, `remaining_s`, `needed_home_s`, `margin_s`, `margin_warning`, `recharge_remaining_s`, `auto_relaunch`, `operator_task`, `height_m`, `alerts`).

- [ ] **Step 1: Write the failing tests**

Create `adapters/test/test_flight_supervisor.py`:

```python
"""The drone's flight orchestration (drone scout §4)."""

import pytest

from adapters.drone_battery import DroneBattery
from adapters.drone_config import BatteryConfig, DroneConfig
from adapters.flight_state import (
    EMERGENCY_LANDING,
    FLYING,
    LANDED,
    LANDING,
    RETURNING,
    TAKING_OFF,
)
from adapters.flight_supervisor import (
    LANDED_REASON,
    Arm,
    CancelRoute,
    FlightInputs,
    FlightSupervisor,
    FlyHome,
    Hold,
    LeaveFleet,
    RejoinFleet,
    StartExploration,
    StopExploration,
)
from adapters.landing_ground import LandingCheck

GROUND = 0.125  # base_link when landed on z = 0
HOME = (0.0, 0.0, GROUND)
SAFE = LandingCheck(True, 0.0, 0.0, 0.0)


def supervisor(**battery):
    config = DroneConfig(battery=BatteryConfig(**battery))
    return FlightSupervisor(config, DroneBattery(config.battery, 3.0), 0.0)


def inputs(now, pose=(0.0, 0.0, GROUND, 0.0), **fields):
    fields.setdefault("home", HOME)
    return FlightInputs(now=now, pose=pose, **fields)


def fly(sup, now=0.0):
    """Take off and climb until flying; returns the time it got there."""
    sup.takeoff(inputs(now), True)
    t = now
    while sup.state == TAKING_OFF:
        t += 0.2
        sup.tick(inputs(t, pose=(0.0, 0.0, GROUND + 1.2, 0.0), armed=True))
    return t


def holds(actions):
    return [a for a in actions if isinstance(a, Hold)]


def test_takeoff_arms_and_climbs_to_the_takeoff_height_then_flies():
    sup = supervisor()
    reason, actions = sup.takeoff(inputs(0.0), True)
    assert reason is None and actions[0] == Arm(True)
    assert sup.state == TAKING_OFF
    climb = holds(sup.tick(inputs(1.0, armed=True)))[0]
    assert climb.z == pytest.approx(GROUND + 0.8)
    t = 1.0
    actions = []
    while sup.state == TAKING_OFF:
        t += 0.2
        actions = sup.tick(inputs(t, pose=(0, 0, GROUND + 1.2, 0), armed=True))
    assert sup.state == FLYING
    assert RejoinFleet() in actions
    assert holds(actions)[0].z == pytest.approx(GROUND + 1.2)


def test_takeoff_twice_is_refused_without_rearming():
    sup = supervisor()
    sup.takeoff(inputs(0.0), True)
    reason, actions = sup.takeoff(inputs(0.1), True)
    assert "already taking off" in reason and actions == []


def test_takeoff_refusal_is_an_alert():
    sup = supervisor()
    sup.battery.charge = 0.3
    reason, actions = sup.takeoff(inputs(0.0), True)
    assert "take-off minimum" in reason and actions == []
    assert [a.code for a in sup.alerts()] == ["takeoff_refused"]


def test_land_during_takeoff_lands():
    sup = supervisor()
    sup.takeoff(inputs(0.0), True)
    reason, actions = sup.land(inputs(0.5, pose=(0, 0, 0.6, 0)), SAFE)
    assert reason is None and sup.state == LANDING
    assert LeaveFleet() in actions and CancelRoute() in actions


def test_unsafe_ground_refuses_landing_and_hovers():
    sup = supervisor()
    fly(sup)
    unsafe = LandingCheck(False, 0.0, 0.0, None, "the ground below is not observed")
    reason, actions = sup.land(inputs(10.0, pose=(1, 2, 1.3, 0.5)), unsafe)
    assert "not observed" in reason and sup.state == FLYING
    assert holds(actions) == [Hold(1, 2, 1.3, 0.5)]
    assert "no_safe_ground" in [a.code for a in sup.alerts()]


def test_landing_descends_touches_down_disarms_and_recharges_at_home():
    sup = supervisor()
    t = fly(sup)
    sup.land(inputs(t, pose=(0, 0, GROUND + 1.2, 0)), SAFE)
    z = GROUND + 1.2
    disarmed = False
    for _ in range(200):
        t += 0.2
        actions = sup.tick(inputs(t, pose=(0, 0, z, 0), armed=True))
        target = holds(actions)[0].z
        z = max(GROUND, target)  # the drone follows down to the ground
        if Arm(False) in actions:
            disarmed = True
            break
    assert disarmed and sup.state == LANDED
    assert sup.battery.recharge_remaining_s(t) == pytest.approx(300.0)
    assert "recharging" in [a.code for a in sup.alerts()]


def test_takeoff_while_recharging_is_refused():
    sup = supervisor()
    sup.battery.start_recharge(0.0)
    reason, _actions = sup.takeoff(inputs(10.0), True)
    assert "recharging" in reason


def test_recharge_then_automatic_relaunch_resumes_exploring():
    sup = supervisor(auto_relaunch=True, recharge_s=300.0)
    sup._resume_exploration = True
    sup.battery.charge = 0.1
    sup.battery.start_recharge(0.0)
    assert sup.tick(inputs(299.0), space_above_clear=True) == []
    actions = sup.tick(inputs(300.0), space_above_clear=True)
    assert Arm(True) in actions and sup.state == TAKING_OFF
    t = 300.0
    while sup.state == TAKING_OFF:
        t += 0.2
        actions = sup.tick(inputs(t, pose=(0, 0, GROUND + 1.2, 0), armed=True))
    assert StartExploration() in actions


def test_low_battery_returns_home_and_leaves_the_fleet():
    sup = supervisor()
    t = fly(sup)
    sup.battery.charge = 0.2  # about 209 s at cruise
    far = (300.0, 0.0, GROUND + 1.2, 0.0)
    actions = sup.tick(inputs(t + 0.2, pose=far, armed=True, exploring=True))
    assert sup.state == RETURNING
    assert StopExploration() in actions and LeaveFleet() in actions
    assert FlyHome() in actions
    assert "low_battery_return" in [a.code for a in sup.alerts()]
    telemetry = sup.telemetry(t + 0.2, far[2])
    assert telemetry["needed_home_s"] > telemetry["remaining_s"]
    assert telemetry["margin_warning"] is True


def test_critical_battery_lands_in_place():
    sup = supervisor()
    t = fly(sup)
    sup.battery.charge = 0.05  # about 52 s
    actions = sup.tick(inputs(t + 0.2, pose=(5, 5, 1.3, 0), armed=True))
    assert sup.state == EMERGENCY_LANDING
    assert CancelRoute() in actions and LeaveFleet() in actions
    alert = next(a for a in sup.alerts() if a.code == "emergency_landing")
    assert alert.level == "critical"


def test_critical_battery_while_landing_keeps_landing():
    sup = supervisor()
    t = fly(sup)
    sup.land(inputs(t, pose=(0, 0, 1.3, 0)), SAFE)
    sup.battery.charge = 0.02
    sup.tick(inputs(t + 0.2, pose=(0, 0, 1.3, 0), armed=True))
    assert sup.state == LANDING


def test_a_failed_route_home_is_retried_then_hovers():
    sup = supervisor()
    t = fly(sup)
    sup.operator_return(inputs(t, pose=(10, 0, 1.3, 0)))
    here = inputs(t + 1, pose=(10, 0, 1.3, 0))
    assert FlyHome() in sup.route_finished(here, "return_home", False, None)
    assert FlyHome() in sup.route_finished(here, "return_home", False, None)
    last = sup.route_finished(here, "return_home", False, None)
    assert FlyHome() not in last and holds(last) == [Hold(10, 0, 1.3, 0)]
    assert "return_failed" in [a.code for a in sup.alerts()]


def test_arriving_home_lands_there():
    sup = supervisor()
    t = fly(sup)
    sup.operator_return(inputs(t, pose=(10, 0, 1.3, 0)))
    actions = sup.route_finished(
        inputs(t + 5, pose=(0.1, 0, 1.3, 0)), "return_home", True, SAFE
    )
    assert sup.state == LANDING and holds(actions)


def test_stop_hovers_in_place_and_never_disarms():
    sup = supervisor()
    t = fly(sup)
    sup.operator_return(inputs(t, pose=(10, 0, 1.3, 0)))
    actions = sup.stop(inputs(t + 1, pose=(9, 0, 1.3, 0.2)))
    assert sup.state == FLYING
    assert holds(actions) == [Hold(9, 0, 1.3, 0.2)]
    assert Arm(False) not in actions and CancelRoute() in actions


def test_goal_while_landed_is_refused_with_take_off_first():
    sup = supervisor()
    assert sup.route_refusal("navigate") == LANDED_REASON
    fly(sup)
    assert sup.route_refusal("navigate") is None
    sup.operator_return(inputs(100.0, pose=(10, 0, 1.3, 0)))
    assert sup.route_refusal("return_home") is None
    assert "returning" in sup.route_refusal("navigate")


def test_collisions_are_alerts_only_in_flight():
    sup = supervisor()
    sup.tick(inputs(1.0, colliding=True))
    assert sup.alerts() == []
    t = fly(sup)
    sup.tick(inputs(t + 0.2, pose=(0, 0, 1.3, 0), armed=True, colliding=True))
    assert "collision" in [a.code for a in sup.alerts()]


def test_lost_setpoints_raise_and_clear_an_alert():
    sup = supervisor()
    t = fly(sup)
    sup.tick(inputs(t + 0.2, pose=(0, 0, 1.3, 0), armed=True, setpoints_lost=True))
    assert "setpoints_lost" in [a.code for a in sup.alerts()]
    sup.tick(inputs(t + 0.4, pose=(0, 0, 1.3, 0), armed=True))
    assert "setpoints_lost" not in [a.code for a in sup.alerts()]


def test_telemetry():
    sup = supervisor(auto_relaunch=True)
    t = fly(sup)
    sup.tick(inputs(t + 0.2, pose=(0, 0, GROUND + 1.2, 0), armed=True))
    telemetry = sup.telemetry(t + 0.2, GROUND + 1.2)
    assert telemetry["state"] == FLYING
    assert 0.0 < telemetry["battery_pct"] <= 100.0
    assert telemetry["height_m"] == pytest.approx(1.2)
    assert telemetry["auto_relaunch"] is True
    assert telemetry["recharge_remaining_s"] is None
    assert telemetry["alerts"] == []
```

- [ ] **Step 2: Run them to see them fail**

Run: `server/.venv/bin/pytest adapters/test/test_flight_supervisor.py -q`
Expected: FAIL with `ModuleNotFoundError: No module named 'adapters.flight_supervisor'`.

- [ ] **Step 3: Write `adapters/flight_supervisor.py`**

```python
"""The drone's flight orchestration (drone scout design §4).

Take-off: arm, climb to `takeoff_height_m` above the ground it stood on, hold
`takeoff_hold_s`, then fly; exploration resumes only if the drone was
exploring when it last left. Landing: move over a safe observed spot, descend
slowly, disarm on touchdown; at home the battery recharges, and with
`battery.auto_relaunch` the drone takes off again. Every tick the battery
drains and the return budget is checked: at or below the time needed to get
home the drone stops exploring, leaves the fleet and flies home; at the
critical level it lands where it is. An operator stop hovers in place; the
motors are cut only on touchdown.

The supervisor decides; the bridge carries out the actions it returns. No ROS.
"""

from __future__ import annotations

from dataclasses import dataclass
import math

from adapters.drone_battery import (
    LAND_NOW,
    RETURN,
    DroneBattery,
    battery_verdict,
    time_needed_home,
)
from adapters.drone_config import DroneConfig
from adapters.flight_state import (
    AIRBORNE,
    EMERGENCY_LANDING,
    FLYING,
    LANDED,
    LANDING,
    RETURNING,
    TAKING_OFF,
    FlightStateMachine,
    takeoff_check,
)
from adapters.landing_ground import LandingCheck

LANDED_REASON = "the drone is landed; take off first"
TOUCHDOWN_SETTLE_S = 1.0
RETURN_ATTEMPTS = 3


@dataclass(frozen=True)
class Hold:
    x: float
    y: float
    z: float
    yaw: float


@dataclass(frozen=True)
class Arm:
    armed: bool


@dataclass(frozen=True)
class StopExploration:
    pass


@dataclass(frozen=True)
class StartExploration:
    pass


@dataclass(frozen=True)
class FlyHome:
    pass


@dataclass(frozen=True)
class CancelRoute:
    pass


@dataclass(frozen=True)
class LeaveFleet:
    pass


@dataclass(frozen=True)
class RejoinFleet:
    pass


@dataclass(frozen=True)
class FlightAlert:
    code: str
    level: str
    message: str


@dataclass(frozen=True)
class FlightInputs:
    now: float
    pose: tuple[float, float, float, float]
    speed_mps: float = 0.0
    climb_mps: float = 0.0
    armed: bool = False
    colliding: bool = False
    exploring: bool = False
    home: tuple[float, float, float] | None = None
    home_route_m: float | None = None
    setpoints_lost: bool = False


class FlightSupervisor:
    def __init__(
        self, config: DroneConfig, battery: DroneBattery, now: float = 0.0
    ) -> None:
        self.config = config
        self.battery = battery
        self.operator_task: str | None = None
        self._machine = FlightStateMachine(now)
        self._last_now = float(now)
        self._alerts: dict[str, FlightAlert] = {}
        self._setpoint: tuple[float, float, float, float] | None = None
        self._target_z = 0.0
        self._ground_z: float | None = None
        self._landing_site: tuple[float, float, float | None] | None = None
        self._hold_since: float | None = None
        self._touch_since: float | None = None
        self._resume_exploration = False
        self._relaunch_due = False
        self._return_attempts = 0
        self._verdict = None

    # ------------------------------------------------------------- queries

    @property
    def state(self) -> str:
        return self._machine.state

    def alerts(self) -> list[FlightAlert]:
        return list(self._alerts.values())

    def route_refusal(self, objective: str) -> str | None:
        """Why a route cannot be flown now, or None."""
        state = self.state
        if state == LANDED:
            return LANDED_REASON
        if state == TAKING_OFF:
            return "the drone is taking off"
        if state in (LANDING, EMERGENCY_LANDING):
            return "the drone is landing"
        if state == RETURNING and objective != "return_home":
            return "the drone is returning home"
        return None

    def telemetry(self, now: float, z: float | None = None) -> dict:
        verdict = self._verdict
        remaining = (
            verdict.remaining_s if verdict else self.battery.remaining_flight_s()
        )
        recharge = self.battery.recharge_remaining_s(now)
        return {
            "state": self.state,
            "battery_pct": round(self.battery.charge * 100.0, 1),
            "remaining_s": round(remaining, 1),
            "needed_home_s": round(verdict.needed_s, 1) if verdict else None,
            "margin_s": round(verdict.margin_s, 1) if verdict else None,
            "margin_warning": bool(
                verdict and verdict.warning and self.state in AIRBORNE
            ),
            "recharge_remaining_s": None if recharge is None else round(recharge, 1),
            "auto_relaunch": self.config.battery.auto_relaunch,
            "operator_task": self.operator_task,
            "height_m": (
                round(z - self.config.base_height_m - self._ground_z, 2)
                if z is not None and self._ground_z is not None
                else None
            ),
            "alerts": [
                {"code": a.code, "level": a.level, "message": a.message}
                for a in self._alerts.values()
            ],
        }

    # ------------------------------------------------------------ commands

    def takeoff(self, inputs: FlightInputs, space_above_clear: bool):
        check = takeoff_check(
            self.state,
            self.battery.charge,
            self.config.battery.takeoff_min,
            space_above_clear,
            self.battery.recharge_remaining_s(inputs.now),
        )
        if not check.allowed:
            self._alert("takeoff_refused", "warn", f"Take-off refused: {check.reason}")
            return check.reason, []
        self._clear("takeoff_refused")
        self._clear("recharging")
        x, y, z, yaw = inputs.pose
        self._ground_z = z - self.config.base_height_m
        self._target_z = z + self.config.takeoff_height_m
        self._hold_since = None
        self._relaunch_due = False
        self._machine.go(TAKING_OFF, inputs.now)
        return None, [Arm(True), self._hold(x, y, z, yaw)]

    def land(self, inputs: FlightInputs, site: LandingCheck):
        state = self.state
        if state not in (TAKING_OFF, FLYING, RETURNING):
            return ("not flying" if state == LANDED else "already landing"), []
        x, y, z, yaw = inputs.pose
        if not site.safe:
            reason = site.reason or "no safe ground below"
            self._alert("no_safe_ground", "warn", f"Cannot land: {reason}; hovering")
            if state != FLYING:
                self._machine.go(FLYING, inputs.now)
            return reason, [CancelRoute(), StopExploration(), self._hold(x, y, z, yaw)]
        self._clear("no_safe_ground")
        self._resume_exploration = self._resume_exploration or inputs.exploring
        self._landing_site = (site.x, site.y, site.ground_z)
        self._touch_since = None
        self._machine.go(LANDING, inputs.now)
        return None, [
            CancelRoute(),
            StopExploration(),
            LeaveFleet(),
            self._hold(site.x, site.y, z, yaw),
        ]

    def operator_return(self, inputs: FlightInputs):
        """Return Home from the operator; the bridge runs the MGG objective."""
        if self.state == FLYING:
            self._resume_exploration = False
            self._return_attempts = 0
            self._machine.go(RETURNING, inputs.now)
            return None, [StopExploration(), LeaveFleet()]
        if self.state == RETURNING:
            return None, []
        return self.route_refusal("return_home") or "not flying", []

    def stop(self, inputs: FlightInputs):
        """Hover in place. Never cuts the motors."""
        state = self.state
        if state not in (TAKING_OFF, FLYING, RETURNING, LANDING):
            return []
        if state != FLYING:
            self._machine.go(FLYING, inputs.now)
        self._resume_exploration = False
        x, y, z, yaw = inputs.pose
        return [CancelRoute(), StopExploration(), self._hold(x, y, z, yaw)]

    def route_finished(
        self,
        inputs: FlightInputs,
        objective: str,
        succeeded: bool,
        home_site: LandingCheck | None,
    ):
        if self.state != RETURNING or objective != "return_home":
            return []
        x, y, z, yaw = inputs.pose
        if succeeded:
            self._return_attempts = 0
            site = home_site or LandingCheck(False, x, y, None, "no check at home")
            _reason, actions = self.land(inputs, site)
            return actions
        self._return_attempts += 1
        if self._return_attempts < RETURN_ATTEMPTS:
            self._alert("return_retry", "warn", "Route home failed; retrying")
            return [FlyHome()]
        self._alert(
            "return_failed",
            "critical",
            "No route home; hovering until the battery forces a landing in place",
        )
        return [self._hold(x, y, z, yaw)]

    # ---------------------------------------------------------------- tick

    def tick(self, inputs: FlightInputs, space_above_clear: bool = False):
        now = inputs.now
        dt = max(0.0, now - self._last_now)
        self._last_now = now
        self.battery.step(dt, inputs.armed, inputs.speed_mps, inputs.climb_mps)
        self._verdict = battery_verdict(
            self.config.battery,
            self.battery.remaining_flight_s(),
            self._time_needed(inputs),
        )
        state = self.state
        if state == LANDED:
            if self.battery.update_recharge(now):
                self._clear("recharging")
                self._relaunch_due = self.config.battery.auto_relaunch
            if not self._relaunch_due:
                return []
            _reason, actions = self.takeoff(inputs, space_above_clear)
            return actions
        if inputs.colliding and state in (FLYING, RETURNING):
            self._alert("collision", "critical", "Collision while flying")
        if inputs.setpoints_lost:
            self._alert("setpoints_lost", "warn", "Trajectory setpoints lost; hovering")
        else:
            self._clear("setpoints_lost")
        if state == TAKING_OFF:
            return self._climb(inputs, dt)
        if state in (LANDING, EMERGENCY_LANDING):
            return self._descend(inputs, dt)
        verdict = self._verdict
        if verdict.warning:
            self._alert(
                "battery_margin",
                "warn",
                f"Battery margin {verdict.margin_s:.0f} s over the trip home",
            )
        else:
            self._clear("battery_margin")
        if verdict.action == LAND_NOW:
            return self._emergency(inputs, "battery critical")
        if verdict.action == RETURN and state == FLYING:
            self._resume_exploration = self._resume_exploration or inputs.exploring
            self._return_attempts = 0
            self._machine.go(RETURNING, now)
            self._alert(
                "low_battery_return",
                "warn",
                f"Low battery: returning home ({verdict.remaining_s:.0f} s left, "
                f"{verdict.needed_s:.0f} s needed)",
            )
            return [StopExploration(), LeaveFleet(), FlyHome()]
        return []

    # ------------------------------------------------------------ internals

    def _alert(self, code: str, level: str, message: str) -> None:
        self._alerts[code] = FlightAlert(code, level, message)

    def _clear(self, code: str) -> None:
        self._alerts.pop(code, None)

    def _hold(self, x, y, z, yaw) -> Hold:
        self._setpoint = (x, y, z, yaw)
        return Hold(x, y, z, yaw)

    def _time_needed(self, inputs: FlightInputs) -> float:
        if inputs.home is None:
            return self.config.battery.reserve_s
        x, y, z, _yaw = inputs.pose
        straight = math.dist((x, y, z), inputs.home)
        ground = self._ground_z if self._ground_z is not None else inputs.home[2]
        height = max(0.0, z - self.config.base_height_m - ground)
        return time_needed_home(
            self.config.battery,
            inputs.home_route_m,
            straight,
            self.config.cruise_mps,
            self.config.landing_s(height),
        )

    def _climb(self, inputs: FlightInputs, dt: float):
        x0, y0, z_set, yaw0 = self._setpoint
        z_next = min(self._target_z, z_set + self.config.climb_mps * dt)
        actions = [self._hold(x0, y0, z_next, yaw0)]
        if inputs.pose[2] >= self._target_z - 0.1:
            if self._hold_since is None:
                self._hold_since = inputs.now
            elif inputs.now - self._hold_since >= self.config.takeoff_hold_s:
                self._machine.go(FLYING, inputs.now)
                actions.append(RejoinFleet())
                if self._resume_exploration:
                    self._resume_exploration = False
                    actions.append(StartExploration())
        return actions

    def _emergency(self, inputs: FlightInputs, why: str):
        x, y, z, yaw = inputs.pose
        self._landing_site = (x, y, None)
        self._touch_since = None
        self._machine.go(EMERGENCY_LANDING, inputs.now)
        self._alert("emergency_landing", "critical", f"Emergency landing: {why}")
        return [CancelRoute(), StopExploration(), LeaveFleet(), self._hold(x, y, z, yaw)]

    def _descend(self, inputs: FlightInputs, dt: float):
        site_x, site_y, ground = self._landing_site
        x, y, z, _yaw = inputs.pose
        _sx, _sy, z_set, yaw_set = self._setpoint
        if self.state == LANDING and math.hypot(x - site_x, y - site_y) > 0.2:
            return [self._hold(site_x, site_y, z_set, yaw_set)]
        floor = (
            ground + self.config.base_height_m - 0.3
            if ground is not None
            else -math.inf
        )
        z_next = max(floor, z_set - self.config.descent_mps * dt)
        actions = [self._hold(site_x, site_y, z_next, yaw_set)]
        touching = (
            z_next < z - 0.2 and abs(inputs.climb_mps) < self.config.touchdown_speed_mps
        )
        if not touching:
            self._touch_since = None
        elif self._touch_since is None:
            self._touch_since = inputs.now
        elif inputs.now - self._touch_since >= TOUCHDOWN_SETTLE_S:
            actions += self._touchdown(inputs)
        return actions

    def _touchdown(self, inputs: FlightInputs):
        x, y, z, _yaw = inputs.pose
        self._ground_z = z - self.config.base_height_m
        self._machine.go(LANDED, inputs.now)
        self.operator_task = None
        for code in (
            "emergency_landing",
            "low_battery_return",
            "battery_margin",
            "setpoints_lost",
            "return_retry",
            "return_failed",
        ):
            self._clear(code)
        home = inputs.home
        if home is not None and math.hypot(x - home[0], y - home[1]) <= (
            self.config.home_tolerance_m
        ):
            self.battery.start_recharge(inputs.now)
            if self.battery.recharge_remaining_s(inputs.now) is not None:
                self._alert("recharging", "info", "Landed at home: recharging")
            else:
                self._relaunch_due = self.config.battery.auto_relaunch
        return [Arm(False)]
```

- [ ] **Step 4: The teleop setpoint (Move up / Move down, §5)**

The flight system takes positions, so the drone's teleoperation moves a position setpoint at the commanded velocity. Create `adapters/test/test_drone_teleop.py`:

```python
"""Drone teleoperation as a moving position setpoint."""

import math

import pytest

from adapters.drone_config import DroneConfig
from adapters.drone_teleop import TeleopCommand, TeleopSetpoint, teleop_command

CONFIG = DroneConfig()


def test_commands_are_held_within_the_teleop_limits():
    assert teleop_command(9.0, -9.0, 9.0, CONFIG) == TeleopCommand(
        CONFIG.teleop_mps, -CONFIG.teleop_yaw_rate_rps, CONFIG.climb_mps
    )
    assert teleop_command(0, 0, -9.0, CONFIG).climb_mps == -CONFIG.descent_mps
    assert teleop_command(float("nan"), "x", None, CONFIG) == TeleopCommand(
        0.0, 0.0, 0.0
    )
    assert not teleop_command(0, 0, 0, CONFIG).moving
    assert teleop_command(0, 0, 0.2, CONFIG).moving


def test_move_up_raises_the_setpoint_at_the_climb_rate():
    teleop = TeleopSetpoint()
    teleop.start((1.0, 2.0, 1.3, 0.0), now=0.0)
    hold = teleop.step(0.1, (1.0, 2.0, 1.3, 0.0), TeleopCommand(0.0, 0.0, 0.8), 0.0)
    assert (hold.x, hold.y, hold.yaw) == (1.0, 2.0, 0.0)
    assert hold.z == pytest.approx(1.38)


def test_forward_follows_the_heading_and_turns_at_the_yaw_rate():
    teleop = TeleopSetpoint()
    here = (0.0, 0.0, 1.3, math.pi / 2)
    teleop.start(here, now=0.0)
    hold = teleop.step(0.2, here, TeleopCommand(1.0, 0.5, 0.0), None)
    heading = math.pi / 2 + 0.1
    assert hold.yaw == pytest.approx(heading)
    assert hold.x == pytest.approx(0.2 * math.cos(heading))
    assert hold.y == pytest.approx(0.2 * math.sin(heading))
    assert hold.z == pytest.approx(1.3)


def test_the_setpoint_stays_on_a_leash_to_a_drone_held_back():
    teleop = TeleopSetpoint(leash_m=1.0)
    here = (0.0, 0.0, 1.3, 0.0)  # against a wall: the drone does not move
    teleop.start(here, now=0.0)
    for i in range(1, 51):
        hold = teleop.step(i * 0.1, here, TeleopCommand(1.0, 0.0, 0.8), None)
    assert hold.x == pytest.approx(1.0) and hold.z == pytest.approx(2.3)


def test_move_down_stops_short_of_observed_ground_but_not_over_a_shaft():
    here = (0.0, 0.0, 0.7, 0.0)
    down = TeleopCommand(0.0, 0.0, -0.4)
    teleop = TeleopSetpoint(clearance_m=0.5)
    teleop.start(here, now=0.0)
    assert teleop.step(0.2, here, down, 0.15).z == pytest.approx(0.65)
    shaft = TeleopSetpoint(clearance_m=0.5)
    shaft.start(here, now=0.0)
    assert shaft.step(0.2, here, down, None).z == pytest.approx(0.62)


def test_a_late_step_moves_at_most_max_step():
    teleop = TeleopSetpoint()
    teleop.start((0.0, 0.0, 1.3, 0.0), now=0.0)
    hold = teleop.step(5.0, (0.0, 0.0, 1.3, 0.0), TeleopCommand(0.0, 0.0, 0.8), None)
    assert hold.z == pytest.approx(1.3 + 0.8 * 0.2)
    teleop.stop()
    assert not teleop.active
```

Run: `server/.venv/bin/pytest adapters/test/test_drone_teleop.py -q`
Expected: FAIL (`ModuleNotFoundError: No module named 'adapters.drone_teleop'`).

Create `adapters/drone_teleop.py`:

```python
"""Drone teleoperation (drone scout design §5): velocity commands become a
moving position setpoint.

The flight system takes positions (the PX4 offboard shape), so a held drive
key moves the adapter setpoint at the commanded velocity: forward along the
heading, a yaw rate, and a climb or descent (Move up / Move down). The
setpoint is kept on a leash to the drone, so a drone held back by a wall or
its controller's lag never has a setpoint running away from it, and above
observed ground by a clearance, so Move down stops short of the floor; over
unobserved ground (a shaft) it keeps descending. Landing is the Land
button's job. Releasing the keys, the drive deadman and the link watchdog
all end in a hover (the bridge's `drive(0, 0)`).
"""

from __future__ import annotations

from dataclasses import dataclass
import math

from adapters.drone_config import DroneConfig
from adapters.flight_supervisor import Hold

# A late timer tick never moves the setpoint more than this much time's worth.
MAX_STEP_S = 0.2


@dataclass(frozen=True)
class TeleopCommand:
    forward_mps: float
    yaw_rate_rps: float
    climb_mps: float

    @property
    def moving(self) -> bool:
        return any(
            abs(v) > 1e-3 for v in (self.forward_mps, self.yaw_rate_rps, self.climb_mps)
        )


def _bounded(value, low: float, high: float) -> float:
    try:
        number = float(value)
    except (TypeError, ValueError):
        return 0.0
    if not math.isfinite(number):
        return 0.0
    return min(high, max(low, number))


def teleop_command(linear, angular, vertical, config: DroneConfig) -> TeleopCommand:
    """The operator's drive command within the drone's teleop limits:
    teleop_mps along the heading, teleop_yaw_rate_rps, a climb of at most
    climb_mps and a descent of at most descent_mps. Non-numbers are zero."""
    return TeleopCommand(
        _bounded(linear, -config.teleop_mps, config.teleop_mps),
        _bounded(angular, -config.teleop_yaw_rate_rps, config.teleop_yaw_rate_rps),
        _bounded(vertical, -config.descent_mps, config.climb_mps),
    )


class TeleopSetpoint:
    def __init__(self, leash_m: float = 1.0, clearance_m: float = 0.5) -> None:
        self.leash_m = leash_m
        self.clearance_m = clearance_m
        self._target: tuple[float, float, float, float] | None = None
        self._last: float = 0.0

    @property
    def active(self) -> bool:
        return self._target is not None

    def start(self, pose, now: float) -> None:
        x, y, z, yaw = (float(v) for v in pose)
        self._target = (x, y, z, yaw)
        self._last = now

    def stop(self) -> None:
        self._target = None

    def step(self, now: float, pose, command: TeleopCommand, ground_z) -> Hold:
        """Advance the setpoint by `command` since the last step."""
        if self._target is None:
            self.start(pose, now)
        dt = min(MAX_STEP_S, max(0.0, now - self._last))
        self._last = now
        x, y, z, yaw = self._target
        yaw = math.remainder(yaw + command.yaw_rate_rps * dt, math.tau)
        x += command.forward_mps * math.cos(yaw) * dt
        y += command.forward_mps * math.sin(yaw) * dt
        z += command.climb_mps * dt
        px, py, pz, _yaw = pose
        dx, dy = x - px, y - py
        reach = math.hypot(dx, dy)
        if reach > self.leash_m:
            x, y = px + dx * self.leash_m / reach, py + dy * self.leash_m / reach
        z = min(pz + self.leash_m, max(pz - self.leash_m, z))
        if ground_z is not None:
            z = max(z, ground_z + self.clearance_m)
        self._target = (x, y, z, yaw)
        return Hold(x, y, z, yaw)
```

Run: `server/.venv/bin/pytest adapters/test/test_drone_teleop.py -q`
Expected: 6 passed.

- [ ] **Step 5: Run the tests and commit**

```bash
server/.venv/bin/pytest adapters/test/test_flight_supervisor.py adapters/test/test_drone_teleop.py -q
black adapters/flight_supervisor.py adapters/test/test_flight_supervisor.py \
  adapters/drone_teleop.py adapters/test/test_drone_teleop.py
git add adapters/flight_supervisor.py adapters/test/test_flight_supervisor.py \
  adapters/drone_teleop.py adapters/test/test_drone_teleop.py
git commit -m "Orchestrate the drone's take-off, landing, return, recharge and relaunch; add its teleop setpoint"
```

Expected: 24 passed before the commit (18 supervisor, 6 teleop).

---

### Task 15: `DroneBridge`, the `flight_command` protocol, drone teleop, and the server relay

**Repo:** SwarmDeck `planning-refactor`.

**Files:**
- Create: `adapters/adapter_sim/drone_bridge.py`
- Create: `adapters/test/test_drone_bridge.py`
- Modify: `adapters/adapter_sim/adapter_sim.py` (`build_bridges`)
- Modify: `adapters/session.py`, `adapters/test/test_session.py`
- Modify: `adapters/protocol/README.md`
- Modify: `server/swarmdeck_server/fleet/registry.py`, `server/swarmdeck_server/api/gui_socket.py`, `server/swarmdeck_server/api/state.py`, `server/swarmdeck_server/api/adapter_socket.py`
- Create: `server/tests/test_flight_relay.py`

**Interfaces:**
- Consumes: Tasks 12–14 (all of `drone_config`, `drone_battery`, `flight_state`, `ego_route`, `landing_ground`, `flight_supervisor`, `drone_teleop`); Task 13's `MggObjectivePlanning.probe_home_route`; `RobotBridge` and its mixins (`_goal_lock`, `_goal_generation`, `_goal_handle`, `_follow_path_display`, `_reset_route_watchdog`, `set_nav_status_if_current`, and `AdapterLinkMixin`'s `link_watchdog`, `stop_teleop`, `_stop_teleop`, `_teleop_in_progress`); `adapters.session._stop_teleop_on_disconnect` and `_tick_session_state`; topics from Tasks 6, 7 and 9: `/<robot>/ego/goal`, `/<robot>/ego/cancel`, `/<robot>/ego/planning/fsm_state`, `/<robot>/flight/{setpoint_source,adapter_setpoint,arm,armed,collision,setpoint_status}`, `/<robot>/scan/points_odom`.
- Produces:
  - `class DroneBridge(RobotBridge)` in `adapters/adapter_sim/drone_bridge.py`, constructed as `DroneBridge(node, robot_id, http_url, platform, *, fleet_cfg=None, **RobotBridge kwargs)`; overrides `follow_path`, `_cancel_nav`, `stop`, `drive(linear, angular, vertical=0.0)`, `note_drive_command(linear, angular, vertical=0.0)`, `drive_watchdog`, `_watchdogs`, `navigation_ready`, `recover_nav_if_down`, `_fail_route_progress`, `_on_odom`, `capabilities`, `state`; inherits `link_watchdog` and `stop_teleop` unchanged from `AdapterLinkMixin`; adds `flight_command(action, goal=None) -> str | None`, `objective_claimed(objective, generation)`, `leave_fleet()`, `rejoin_fleet()`, `_teleop_tick()`, attributes `supervisor`, `battery_model`, `flight_config`, `ground`, `teleop` (a `TeleopSetpoint`), class attribute `drives_vertically = True`. Capabilities add `flight` and `battery`.
  - Adapter protocol: capability `flight`; command `{"type": "flight_command", "action": "takeoff" | "land"}` (Task 19 adds `explore_region` and `resume_scouting`); `robot_state.flight` (the supervisor's telemetry dict) and `robot_state.battery` (fraction); `robot_state.pose.z`; the `drive` command's optional `vertical` (m/s, up positive), sent only to robots with `flight`.
  - `adapters.session`: `flight_command` dispatch (`fn(action, goal=msg.get("goal"))`); optional bridge hook `objective_claimed(objective, generation)` called right after a planner claim; `drive` passes `vertical` as a third argument only to bridges with `drives_vertically`; a drive with only `vertical` set counts as moving for the map-epoch fence. Disconnect handling is the ground robots' and unchanged: `_stop_teleop_on_disconnect` calls `bridge.stop_teleop()`, and `_tick_session_state` runs `session_state_tick` whether or not the server is reachable.
  - Link policy (operator ruling 2026-09-25, as for the ground robots): a lost link (the link watchdog, the drive deadman, a dropped server connection) stops teleop only, through `AdapterLinkMixin._stop_teleop`, whose `drive(0.0, 0.0)` hovers a teleoperated drone. In every flight state, `flying` included, scouting, a route to a goal, "Explore here", a take-off, a return, a landing and every battery-triggered action carry on without the operator. The drone's `_flight_tick` and `_ego_tick` are ROS timers and never depend on the connection.
  - Server: `Robot.flight: dict | None`; GUI message `{"type": "flight_command", "robot_id", "action"}` relayed to robots with the `flight` capability; `gui_socket.FLIGHT_ACTIONS`, `gui_socket.flight_command_message(msg) -> dict | None`; `gui_socket.VERTICAL_LIMIT_MPS = 1.0`, `gui_socket.drive_message(msg, flight: bool) -> dict | None` (the GUI drive payload's optional `vertical` kept only for a drone); `Registry.send` counts a `vertical`-only drive as moving; `state.sync_flight_alerts(robot)` raising `flight_<robot>_<code>` alerts from `robot_state.flight.alerts`.

- [ ] **Step 1: Write the failing bridge tests**

Create `adapters/test/test_drone_bridge.py`:

```python
"""The simulated drone's adapter, without a ROS graph."""

import importlib
import threading
import time
from unittest.mock import MagicMock

import numpy as np
import pytest

from adapters.drone_battery import DroneBattery
from adapters.drone_config import DroneConfig
from adapters.drone_teleop import TeleopSetpoint
from adapters.ego_route import EgoRoute
from adapters.exploration import PlannerPath, PlannerPose
from adapters.flight_state import FLYING, LANDED, LANDING, RETURNING
from adapters.flight_supervisor import LANDED_REASON, FlightSupervisor, Hold
from adapters.landing_ground import GroundPatchMap


@pytest.fixture(scope="module")
def drone_module(sim_module):
    module = importlib.import_module("drone_bridge")
    yield module
    import sys

    sys.modules.pop("drone_bridge", None)


def make_bridge(drone_module, sim_module, state=FLYING):
    bridge = drone_module.DroneBridge.__new__(drone_module.DroneBridge)
    bridge.id = "robot_4"
    bridge.navigation_frame = "robot_4/odom"
    bridge.node = MagicMock()
    bridge.goal = None
    bridge.planned_path = []
    bridge.nav_status = "idle"
    bridge.mode = "idle"
    bridge.battery = None
    bridge._goal_generation = 0
    bridge._goal_handle = None
    bridge._goal_lock = threading.RLock()
    bridge._nav_execution_enabled = False
    bridge._nav_failure_reason = None
    bridge._nav_quiet_unknown = False
    bridge._last_link_at = time.monotonic()
    bridge._pending_drive = None
    bridge.cfg = dict(sim_module.TRANSPORT_DEFAULTS)
    bridge.exploration = None
    bridge.pub_cmd = MagicMock()
    config = DroneConfig()
    battery = DroneBattery(config.battery, config.cruise_mps)
    bridge.flight_config = config
    bridge.battery_model = battery
    bridge.supervisor = FlightSupervisor(config, battery, time.monotonic())
    bridge.supervisor._machine.state = state
    bridge.ground = GroundPatchMap()
    bridge.lidar_z = -0.08
    bridge._latest_points = None
    bridge._ego_state = "WAIT_TARGET"
    bridge._armed = state != LANDED
    bridge._colliding = False
    bridge._setpoints_lost = False
    bridge._velocity = (0.0, 0.0, 0.0)
    bridge._pad = (0.0, 0.0, 0.125)
    bridge._home_route_m = None
    bridge._home_probe = None
    bridge._next_home_probe = 0.0
    bridge._objectives = {}
    bridge._route_objective = None
    bridge._return_generation = None
    bridge.teleop = TeleopSetpoint()
    bridge._teleop_command = None
    bridge._last_drive_at = 0.0
    bridge.map_pose = lambda: {"x": 1.0, "y": 2.0, "z": 1.3, "yaw": 0.5}
    for name in (
        "_publish_source",
        "_publish_setpoint",
        "_publish_arm",
        "_send_ego_goal",
        "_publish_ego_cancel",
        "_reset_route_watchdog",
    ):
        setattr(bridge, name, MagicMock())
    return bridge


def plan():
    return PlannerPath(
        "robot_4/odom",
        1,
        (
            PlannerPose(1.0, 2.0, 1.3, 0.0, 0.0, 0.0, 1.0),
            PlannerPose(9.0, 2.0, 1.3, 0.0, 0.0, 0.0, 1.0),
        ),
    )


def test_a_path_becomes_ego_goals_flown_by_ego(drone_module, sim_module):
    bridge = make_bridge(drone_module, sim_module)
    generation = bridge.follow_path(plan())
    assert generation == bridge._goal_generation == 1
    assert bridge.nav_status == "active"
    assert isinstance(bridge._goal_handle, EgoRoute)
    bridge._send_ego_goal.assert_called_once_with((5.0, 2.0, 1.3))
    bridge._publish_source.assert_called_with("ego")
    assert bridge.goal["x"] == 9.0 and bridge.goal["frame_id"] == "robot_4/odom"


def test_scouting_flies_within_the_height_band(drone_module, sim_module):
    bridge = make_bridge(drone_module, sim_module)
    xs, ys = np.meshgrid(np.arange(-2.0, 12.0, 0.1), np.arange(-2.0, 6.0, 0.1))
    floor = np.column_stack([xs.ravel(), ys.ravel(), np.zeros(xs.size)])
    bridge.ground.add_points(floor, (5.0, 2.0, 5.0))
    high = PlannerPath(
        "robot_4/odom",
        1,
        (
            PlannerPose(1.0, 2.0, 4.0, 0.0, 0.0, 0.0, 1.0),
            PlannerPose(9.0, 2.0, 4.0, 0.0, 0.0, 0.0, 1.0),
        ),
    )
    bridge.follow_path(high)
    bridge._send_ego_goal.assert_called_once_with((5.0, 2.0, 2.5))


def test_goal_while_landed_is_refused_with_take_off_first(drone_module, sim_module):
    bridge = make_bridge(drone_module, sim_module, state=LANDED)
    bridge._objectives[0] = "navigate"
    assert bridge.follow_path(plan(), expected_generation=0) is False
    assert bridge.nav_status == "failed"
    assert bridge._nav_failure_reason == LANDED_REASON
    bridge._send_ego_goal.assert_not_called()


def test_arrival_hovers_and_reports_success(drone_module, sim_module):
    bridge = make_bridge(drone_module, sim_module)
    bridge.follow_path(plan())
    bridge._ego_state = "EXEC_TRAJ"
    bridge.map_pose = lambda: {"x": 4.0, "y": 2.0, "z": 1.3, "yaw": 0.0}
    bridge._ego_tick()
    bridge._send_ego_goal.assert_called_with((9.0, 2.0, 1.3))
    bridge.map_pose = lambda: {"x": 8.8, "y": 2.0, "z": 1.3, "yaw": 0.0}
    bridge._ego_tick()
    assert bridge.nav_status == "succeeded" and bridge._goal_handle is None
    bridge._publish_setpoint.assert_called_with(Hold(8.8, 2.0, 1.3, 0.0))
    bridge._publish_source.assert_called_with("adapter")


def test_an_ego_failure_fails_the_route_for_replanning(drone_module, sim_module):
    bridge = make_bridge(drone_module, sim_module)
    bridge.follow_path(plan())
    route = bridge._goal_handle
    route._planning_since = time.monotonic() - 10.0
    bridge._ego_state = "GEN_NEW_TRAJ"
    bridge._ego_tick()
    assert bridge.nav_status == "failed"
    assert bridge._nav_failure_reason.startswith("trajectory failed")


def test_link_loss_keeps_scouting_and_flying_its_route(drone_module, sim_module):
    from adapters.session import _stop_teleop_on_disconnect

    bridge = make_bridge(drone_module, sim_module)
    bridge.exploration = MagicMock()
    bridge.follow_path(plan())
    assert bridge.nav_status == "active"
    # The link goes stale, then the server connection drops: as for a ground
    # robot, only teleop stops, and there is none.
    bridge._last_link_at = time.monotonic() - 3600.0
    bridge.link_watchdog()
    _stop_teleop_on_disconnect(bridge)
    assert bridge.nav_status == "active" and bridge.supervisor.state == FLYING
    assert isinstance(bridge._goal_handle, EgoRoute)
    bridge.exploration.stop.assert_not_called()
    bridge._publish_ego_cancel.assert_not_called()
    bridge._publish_setpoint.assert_not_called()
    # EGO keeps flying the route to its next goal out of contact.
    bridge._ego_state = "EXEC_TRAJ"
    bridge.map_pose = lambda: {"x": 4.0, "y": 2.0, "z": 1.3, "yaw": 0.0}
    bridge._ego_tick()
    bridge._send_ego_goal.assert_called_with((9.0, 2.0, 1.3))
    assert all(call.args != (False,) for call in bridge._publish_arm.call_args_list)


def test_link_loss_while_returning_keeps_flying_home_and_lands(
    drone_module, sim_module, monkeypatch
):
    from types import SimpleNamespace

    clock = [time.monotonic()]
    monkeypatch.setattr(
        drone_module, "time", SimpleNamespace(monotonic=lambda: clock[0])
    )
    bridge = make_bridge(drone_module, sim_module, state=RETURNING)
    xs, ys = np.meshgrid(np.arange(-3.0, 3.0, 0.1), np.arange(-3.0, 3.0, 0.1))
    floor = np.column_stack([xs.ravel(), ys.ravel(), np.zeros(xs.size)])
    bridge.ground.add_points(floor, (0.0, 0.0, 1.3))
    bridge._objectives[0] = "return_home"
    home = PlannerPath(
        "robot_4/odom",
        1,
        (
            PlannerPose(1.0, 2.0, 1.3, 0.0, 0.0, 0.0, 1.0),
            PlannerPose(0.0, 0.0, 1.3, 0.0, 0.0, 0.0, 1.0),
        ),
    )
    bridge.follow_path(home, expected_generation=0)
    assert bridge.nav_status == "active"
    # The link goes: neither the watchdog, the deadman nor the dropped
    # connection touches the flight home.
    bridge._last_link_at = time.monotonic() - 3600.0
    bridge.link_watchdog()
    bridge.drive_watchdog()
    bridge.stop_teleop()  # The server connection drops.
    assert bridge.nav_status == "active" and bridge.supervisor.state == RETURNING
    bridge._publish_ego_cancel.assert_not_called()
    # It reaches the pad and lands on its own.
    bridge._ego_state = "EXEC_TRAJ"
    bridge.map_pose = lambda: {"x": 0.1, "y": 0.0, "z": 1.3, "yaw": 0.0}
    bridge._ego_tick()
    assert bridge.supervisor.state == LANDING
    bridge.link_watchdog()
    bridge.stop_teleop()
    bridge.map_pose = lambda: {"x": 0.1, "y": 0.0, "z": 0.125, "yaw": 0.0}
    for _ in range(40):
        clock[0] += 0.5
        bridge._flight_tick()
    assert bridge.supervisor.state == LANDED
    bridge._publish_arm.assert_called_with(False)


def test_link_loss_during_teleop_hovers(drone_module, sim_module):
    bridge = make_bridge(drone_module, sim_module)
    # The server connection drops during teleop, with a drive still latched.
    bridge.drive(0.5, 0.0, 0.3)
    bridge.note_drive_command(0.5, 0.0, 0.3)
    assert bridge.mode == "teleop"
    bridge.stop_teleop()
    assert bridge.mode == "idle" and not bridge.teleop.active
    assert bridge._pending_drive is None
    bridge._publish_setpoint.assert_called_with(Hold(1.0, 2.0, 1.3, 0.5))
    bridge._teleop_tick()
    bridge._publish_setpoint.assert_called_with(Hold(1.0, 2.0, 1.3, 0.5))
    # The link watchdog does the same when the link goes stale.
    bridge.drive(0.5, 0.0, 0.3)
    assert bridge.mode == "teleop"
    bridge._last_link_at = time.monotonic() - 3600.0
    bridge.link_watchdog()
    assert bridge.mode == "idle" and not bridge.teleop.active
    bridge._publish_setpoint.assert_called_with(Hold(1.0, 2.0, 1.3, 0.5))
    assert bridge.supervisor.state == FLYING
    assert all(call.args != (False,) for call in bridge._publish_arm.call_args_list)


def test_a_low_battery_goes_home_even_with_the_link_lost(drone_module, sim_module):
    bridge = make_bridge(drone_module, sim_module)
    bridge._fly_home = MagicMock()
    bridge._last_link_at = time.monotonic() - 3600.0
    bridge.stop_teleop()  # The server connection drops.
    bridge.link_watchdog()
    bridge.supervisor.battery.charge = 0.2
    bridge.map_pose = lambda: {"x": 300.0, "y": 0.0, "z": 1.3, "yaw": 0.0}
    bridge._flight_tick()
    assert bridge.supervisor.state == RETURNING
    for _ in range(100):
        if bridge._fly_home.called:
            break
        time.sleep(0.01)
    bridge._fly_home.assert_called_once_with()


def test_move_up_climbs_within_limits_and_release_hovers(drone_module, sim_module):
    bridge = make_bridge(drone_module, sim_module)
    bridge.drive(0.0, 0.0, 5.0)
    assert bridge.mode == "teleop" and bridge.teleop.active
    assert bridge._teleop_command.climb_mps == bridge.flight_config.climb_mps
    bridge._teleop_tick()
    hold = bridge._publish_setpoint.call_args.args[0]
    assert (hold.x, hold.y) == (1.0, 2.0) and hold.z >= 1.3
    bridge._publish_source.assert_called_with("adapter")
    bridge.drive(0.0, 0.0)
    assert bridge.mode == "idle" and not bridge.teleop.active
    bridge._publish_setpoint.assert_called_with(Hold(1.0, 2.0, 1.3, 0.5))


def test_the_deadman_hovers_a_drone_whose_teleop_input_stopped(
    drone_module, sim_module
):
    bridge = make_bridge(drone_module, sim_module)
    bridge.drive(0.5, 0.0, -0.3)
    bridge._last_drive_at = time.monotonic() - 10.0
    bridge.drive_watchdog()
    assert bridge.mode == "idle" and not bridge.teleop.active
    bridge._publish_setpoint.assert_called_with(Hold(1.0, 2.0, 1.3, 0.5))


def test_a_latched_drive_keeps_its_vertical_speed(drone_module, sim_module):
    bridge = make_bridge(drone_module, sim_module)
    bridge.note_drive_command(0.0, 0.0, 0.4)
    bridge.apply_pending_drive()
    assert bridge._teleop_command.climb_mps == pytest.approx(0.4)


def test_teleop_is_ignored_unless_flying(drone_module, sim_module):
    for state in (LANDED, RETURNING):
        bridge = make_bridge(drone_module, sim_module, state=state)
        bridge.drive(0.5, 0.0, 0.5)
        assert bridge.mode != "teleop" and not bridge.teleop.active
        bridge._publish_setpoint.assert_not_called()


def test_stop_hovers_in_place(drone_module, sim_module):
    bridge = make_bridge(drone_module, sim_module, state=RETURNING)
    bridge.stop()
    assert bridge.mode == "estop" and bridge.supervisor.state == FLYING
    bridge._publish_setpoint.assert_called_with(Hold(1.0, 2.0, 1.3, 0.5))
    assert all(call.args != (False,) for call in bridge._publish_arm.call_args_list)


def test_takeoff_command_arms_when_the_space_above_is_clear(drone_module, sim_module):
    bridge = make_bridge(drone_module, sim_module, state=LANDED)
    bridge.map_pose = lambda: {"x": 0.0, "y": 0.0, "z": 0.125, "yaw": 0.0}
    bridge._latest_points = np.zeros((0, 3))
    assert bridge.flight_command("takeoff") is None
    bridge._publish_arm.assert_called_with(True)
    ceiling = np.array([[0.5, 0.0, 1.0]])
    bridge2 = make_bridge(drone_module, sim_module, state=LANDED)
    bridge2.map_pose = bridge.map_pose
    bridge2._latest_points = ceiling
    assert "not clear" in bridge2.flight_command("takeoff")


def test_land_on_unobserved_ground_is_refused(drone_module, sim_module):
    bridge = make_bridge(drone_module, sim_module)
    reason = bridge.flight_command("land")
    assert "no safe observed ground" in reason
    assert bridge.supervisor.state == FLYING


def test_operator_return_home_sets_returning(drone_module, sim_module):
    bridge = make_bridge(drone_module, sim_module)
    bridge.objective_claimed("return_home", 3)
    assert bridge.supervisor.state == RETURNING
    assert bridge._return_generation == 3 and bridge._objectives[3] == "return_home"


def test_state_carries_flight_telemetry_and_height(drone_module, sim_module):
    bridge = make_bridge(drone_module, sim_module)
    bridge.objective_planner = None
    state = bridge.state()
    assert state["pose"]["z"] == 1.3
    assert state["flight"]["state"] == FLYING
    assert state["battery"] == pytest.approx(1.0)
    assert "flight" in bridge.capabilities()
```

- [ ] **Step 2: Write the failing protocol and server tests**

Append to `adapters/test/test_session.py`:

```python
def test_flight_commands_reach_the_bridge():
    from unittest.mock import Mock
    from types import SimpleNamespace

    bridge = SimpleNamespace(flight_command=Mock(return_value=None))

    async def run():
        await dispatch_command(
            bridge,
            {"type": "flight_command", "action": "takeoff"},
            asyncio.get_running_loop(),
        )

    asyncio.run(run())
    bridge.flight_command.assert_called_once_with("takeoff", goal=None)


def test_only_a_drone_hears_the_vertical_speed_of_a_drive():
    from unittest.mock import Mock
    from types import SimpleNamespace

    drone = SimpleNamespace(
        drives_vertically=True, drive=Mock(), note_drive_command=Mock()
    )
    ground = SimpleNamespace(drive=Mock(), note_drive_command=Mock())
    msg = {"type": "drive", "linear": 0.0, "angular": 0.0, "vertical": 0.3}

    async def run():
        await dispatch_command(drone, dict(msg), asyncio.get_running_loop())
        await dispatch_command(ground, dict(msg), asyncio.get_running_loop())

    asyncio.run(run())
    drone.drive.assert_called_once_with(0.0, 0.0, 0.3)
    drone.note_drive_command.assert_called_once_with(0.0, 0.0, 0.3)
    ground.drive.assert_called_once_with(0.0, 0.0)


def test_a_vertical_only_drive_is_fenced_by_the_map_epoch():
    from types import SimpleNamespace

    from adapters.session import command_matches_map_epoch

    reader = SimpleNamespace(current=lambda: None)
    bridge = SimpleNamespace(_mapping_authority=reader)
    assert not command_matches_map_epoch(
        bridge, {"type": "drive", "linear": 0, "angular": 0, "vertical": 0.3}
    )
    assert command_matches_map_epoch(
        bridge, {"type": "drive", "linear": 0, "angular": 0, "vertical": 0}
    )


def test_the_bridge_hears_which_objective_owns_a_claim():
    from unittest.mock import Mock
    from types import SimpleNamespace

    claim = SimpleNamespace(generation=7)
    planner = SimpleNamespace(
        claim_objective=Mock(return_value=claim), execute_claimed=Mock()
    )
    bridge = SimpleNamespace(objective_planner=planner, objective_claimed=Mock())

    async def run():
        await dispatch_command(
            bridge,
            {"type": "plan_objective", "objective": "return_home"},
            asyncio.get_running_loop(),
        )

    asyncio.run(run())
    bridge.objective_claimed.assert_called_once_with("return_home", 7)
```

Create `server/tests/test_flight_relay.py`:

```python
"""Drone flight telemetry, commands and alerts through the server."""

import asyncio

from swarmdeck_server.api import gui_socket
from swarmdeck_server.api import state as app
from swarmdeck_server.fleet.registry import Registry


class Sink:
    async def send_json(self, msg):
        pass


def test_flight_telemetry_is_kept_and_forwarded():
    registry = Registry()
    registry.hello({"robot_id": "robot_4", "capabilities": ["flight"]}, Sink())
    robot = registry.update_state(
        {"robot_id": "robot_4", "flight": {"state": "flying", "battery_pct": 80.0}}
    )
    assert robot.flight["state"] == "flying"
    assert robot.to_state()["flight"]["battery_pct"] == 80.0
    registry.update_state({"robot_id": "robot_4", "flight": "junk"})
    assert registry.robots["robot_4"].flight is None


def test_only_known_flight_actions_are_relayed():
    assert gui_socket.flight_command_message({"action": "takeoff"})["action"] == (
        "takeoff"
    )
    assert gui_socket.flight_command_message({"action": "land"})["type"] == (
        "flight_command"
    )
    assert gui_socket.flight_command_message({"action": "disarm"}) is None


def test_a_drive_keeps_its_vertical_speed_only_for_a_drone():
    msg = {"payload": {"linear": 0.3, "angular": 0.0, "vertical": 5.0}}
    assert gui_socket.drive_message(msg, flight=True) == {
        "type": "drive",
        "linear": 0.3,
        "angular": 0.0,
        "vertical": gui_socket.VERTICAL_LIMIT_MPS,
    }
    assert "vertical" not in gui_socket.drive_message(msg, flight=False)
    down = {"payload": {"linear": 0, "angular": 0, "vertical": -0.4}}
    assert gui_socket.drive_message(down, flight=True)["vertical"] == -0.4
    junk = {"payload": {"linear": 0, "angular": 0, "vertical": float("nan")}}
    assert gui_socket.drive_message(junk, flight=True)["vertical"] == 0.0
    assert gui_socket.drive_message({"payload": {"linear": "x"}}, flight=True) is None


def test_a_vertical_only_drive_is_a_moving_command():
    registry = Registry(command_guard=lambda robot_id: True)
    registry.hello({"robot_id": "robot_4", "capabilities": ["flight"]}, Sink())
    climb = {"type": "drive", "linear": 0.0, "angular": 0.0, "vertical": 0.5}
    hover = {"type": "drive", "linear": 0.0, "angular": 0.0, "vertical": 0.0}
    assert asyncio.run(registry.send("robot_4", climb)) is False
    assert asyncio.run(registry.send("robot_4", hover)) is True


def test_flight_alerts_follow_the_robot(monkeypatch):
    raised, cleared = [], []

    async def raise_alert(alert_id, level, kind, message, robot_id=None, detail=None):
        raised.append((alert_id, level, kind, message, robot_id))

    async def clear_alert(alert_id):
        cleared.append(alert_id)

    monkeypatch.setattr(app, "raise_alert", raise_alert)
    monkeypatch.setattr(app, "clear_alert", clear_alert)
    monkeypatch.setattr(app, "_flight_alerts", {})

    class Robot:
        robot_id = "robot_4"
        flight = {
            "alerts": [
                {"code": "low_battery_return", "level": "warn", "message": "Low"},
                {"code": "bad", "level": "loud", "message": "ignored"},
            ]
        }

    asyncio.run(app.sync_flight_alerts(Robot))
    assert raised == [
        ("flight_robot_4_low_battery_return", "warn", "flight", "Low", "robot_4")
    ]
    Robot.flight = {"alerts": []}
    asyncio.run(app.sync_flight_alerts(Robot))
    assert cleared == ["flight_robot_4_low_battery_return"]
```

- [ ] **Step 3: Run them to see them fail**

Run: `server/.venv/bin/pytest adapters/test/test_drone_bridge.py adapters/test/test_session.py server/tests/test_flight_relay.py -q`
Expected: FAIL (`ModuleNotFoundError: No module named 'drone_bridge'`; `flight_command` not dispatched; `Robot` has no `flight`).

- [ ] **Step 4: Write `adapters/adapter_sim/drone_bridge.py`**

```python
"""The simulated drone's adapter (drone scout design §3.2, §4).

A DroneBridge is a RobotBridge whose full-path controller is EGO-Planner
instead of Nav2. MGG's paths arrive through the same PCI external-execution
loop as for the ground robots; each is handed to EGO as a sequence of goals
(adapters.ego_route), with the same goal ownership, progress and failure
conventions. The flight itself (take-off, landing, battery, return, recharge)
is decided by adapters.flight_supervisor and carried out here: adapter
setpoints and arming go to the setpoint bridge and the ARGoS bridge; EGO's
goals and cancels go to EGO.

Teleoperation flies the drone (§5): a drive command moves the adapter
setpoint forward along the heading, turns it, and climbs or descends it
(Move up / Move down), through adapters.drone_teleop, only while `flying`.
A zero drive -- the operator letting go, the drive deadman, the link
watchdog -- hovers it in place, and an operator stop hovers too. Only a
touchdown disarms it.

A lost operator link stops teleop only, as for the ground robots: the
inherited link watchdog and `stop_teleop` (a dropped server connection) end
teleop through `drive(0, 0)`, which hovers. Scouting, a route to a goal, a
take-off, a return and a landing (every battery-triggered action included)
carry on out of contact.
"""

from __future__ import annotations

import math
import threading
import time

from geometry_msgs.msg import PoseStamped
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, Empty, String

from adapter_sim import RobotBridge
from adapters.drone_battery import DroneBattery
from adapters.drone_config import DroneConfig
from adapters.drone_teleop import TeleopSetpoint, teleop_command
from adapters.ego_route import ARRIVED, FAILED, NEXT, EgoRoute, ego_waypoints
from adapters.ego_route import plan_length_m, within_height_band
from adapters.flight_state import AIRBORNE, FLYING, LANDED, RETURNING
from adapters.flight_supervisor import (
    Arm,
    CancelRoute,
    FlightInputs,
    FlightSupervisor,
    FlyHome,
    Hold,
    LeaveFleet,
    RejoinFleet,
    StartExploration,
    StopExploration,
)
from adapters.landing_ground import GroundPatchMap, nearest_safe_site
from adapters.landing_ground import space_above_clear
from adapters.runtime import cloud_xyz, goal_lock_if_free
from spawn_fleet import robot_spec

SOURCE_ADAPTER = "adapter"
SOURCE_EGO = "ego"
HOME_PROBE_PERIOD_S = 5.0
OBJECTIVES_REMEMBERED = 8


class DroneBridge(RobotBridge):
    # adapters.session passes a drive's `vertical` speed to this bridge only.
    drives_vertically = True

    def __init__(self, node, robot_id, http_url, platform=None, *, fleet_cfg=None, **kwargs):
        super().__init__(node, robot_id, http_url, platform, **kwargs)
        spec = robot_spec(self.platform)
        self.flight_config = DroneConfig.from_session(
            fleet_cfg, spec.flight, spec.footprint_radius, spec.base_height
        )
        self.lidar_z = spec.lidar_z
        self.battery_model = DroneBattery(
            self.flight_config.battery, self.flight_config.cruise_mps
        )
        self.supervisor = FlightSupervisor(
            self.flight_config, self.battery_model, time.monotonic()
        )
        self.ground = GroundPatchMap()
        self._latest_points = None
        self._ego_state: str | None = None
        self._armed = False
        self._colliding = False
        self._setpoints_lost = False
        self._velocity = (0.0, 0.0, 0.0)
        self._pad: tuple[float, float, float] | None = None
        self._home_route_m: float | None = None
        self._home_probe: threading.Thread | None = None
        self._next_home_probe = 0.0
        self._objectives: dict[int, str] = {}
        self._route_objective: str | None = None
        self._return_generation: int | None = None
        self.teleop = TeleopSetpoint()
        self._teleop_command = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        ns = f"/{robot_id}"
        self.pub_ego_goal = node.create_publisher(PoseStamped, f"{ns}/ego/goal", 10)
        self.pub_ego_cancel = node.create_publisher(Empty, f"{ns}/ego/cancel", 10)
        self.pub_source = node.create_publisher(
            String, f"{ns}/flight/setpoint_source", latched
        )
        self.pub_setpoint = node.create_publisher(
            PoseStamped, f"{ns}/flight/adapter_setpoint", 10
        )
        self.pub_arm = node.create_publisher(Bool, f"{ns}/flight/arm", 10)
        node.create_subscription(
            String, f"{ns}/ego/planning/fsm_state", self._on_ego_state, latched
        )
        node.create_subscription(
            String, f"{ns}/flight/setpoint_status", self._on_setpoint_status, latched
        )
        node.create_subscription(Bool, f"{ns}/flight/collision", self._on_collision, 10)
        node.create_subscription(Bool, f"{ns}/flight/armed", self._on_armed, 10)
        node.create_subscription(
            PointCloud2,
            f"{ns}/scan/points_odom",
            self._on_points,
            qos_profile_sensor_data,
        )
        self._flight_timer = node.create_timer(0.2, self._flight_tick)
        self._ego_timer = node.create_timer(0.1, self._ego_tick)

    # ------------------------------------------------------------ ROS input

    def _on_odom(self, msg) -> None:
        super()._on_odom(msg)
        linear = msg.twist.twist.linear
        self._velocity = (linear.x, linear.y, linear.z)
        if self._pad is None:
            p = msg.pose.pose.position
            # The pad is where the drone started: its odometry origin.
            self._pad = (p.x, p.y, p.z)

    def _on_ego_state(self, msg) -> None:
        self._ego_state = str(msg.data)

    def _on_setpoint_status(self, msg) -> None:
        self._setpoints_lost = msg.data == "lost"

    def _on_collision(self, msg) -> None:
        self._colliding = bool(msg.data)

    def _on_armed(self, msg) -> None:
        self._armed = bool(msg.data)

    def _on_points(self, msg) -> None:
        points = cloud_xyz(msg)
        if points.size == 0:
            return
        self._latest_points = points
        pose = self.map_pose()
        self.ground.add_points(
            points[::4], (pose["x"], pose["y"], pose.get("z", 0.0) + self.lidar_z)
        )

    # ---------------------------------------------------------- ROS output

    def _publish_source(self, source: str) -> None:
        self.pub_source.publish(String(data=source))

    def _pose_msg(self, x, y, z, yaw):
        msg = PoseStamped()
        msg.header.frame_id = f"{self.id}/odom"
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = x, y, z
        msg.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.orientation.w = math.cos(yaw / 2.0)
        return msg

    def _publish_setpoint(self, hold: Hold) -> None:
        self.pub_setpoint.publish(self._pose_msg(hold.x, hold.y, hold.z, hold.yaw))

    def _publish_arm(self, armed: bool) -> None:
        self.pub_arm.publish(Bool(data=armed))

    def _send_ego_goal(self, target) -> None:
        self.pub_ego_goal.publish(self._pose_msg(*target, 0.0))

    def _publish_ego_cancel(self) -> None:
        self.pub_ego_cancel.publish(Empty())

    def _hold_here(self) -> None:
        pose = self.map_pose()
        self._publish_setpoint(
            Hold(pose["x"], pose["y"], pose.get("z", 0.0), pose["yaw"])
        )
        self._publish_source(SOURCE_ADAPTER)

    # ------------------------------------------------------------- flight

    def _flight_inputs(self, now: float) -> FlightInputs:
        pose = self.map_pose()
        vx, vy, vz = self._velocity
        exploration = getattr(self, "exploration", None)
        return FlightInputs(
            now=now,
            pose=(pose["x"], pose["y"], pose.get("z", 0.0), pose["yaw"]),
            speed_mps=math.hypot(vx, vy),
            climb_mps=vz,
            armed=self._armed,
            colliding=self._colliding,
            exploring=bool(exploration is not None and exploration.active),
            home=self._pad,
            home_route_m=self._home_route_m,
            setpoints_lost=self._setpoints_lost,
        )

    def _space_above_clear(self, inputs: FlightInputs) -> bool:
        if self._latest_points is None:
            return False
        x, y, z, _yaw = inputs.pose
        return space_above_clear(
            self._latest_points,
            x,
            y,
            z - self.flight_config.base_height_m,
            self.flight_config.takeoff_height_m,
        )

    def _landing_site(self, x: float, y: float):
        return nearest_safe_site(
            self.ground, x, y, self.flight_config.footprint_radius_m
        )

    def _apply(self, actions) -> None:
        exploration = getattr(self, "exploration", None)
        for action in actions:
            if isinstance(action, Hold):
                self._publish_setpoint(action)
                self._publish_source(SOURCE_ADAPTER)
            elif isinstance(action, Arm):
                self._publish_arm(action.armed)
            elif isinstance(action, StopExploration):
                if exploration is not None and exploration.active:
                    exploration.stop(cancel_navigation=False)
            elif isinstance(action, StartExploration):
                if exploration is not None and not exploration.active:
                    exploration.start()
            elif isinstance(action, CancelRoute):
                self._cancel_nav()
                self.goal = None
                self.planned_path = []
                self.nav_status, self.mode = "idle", "idle"
            elif isinstance(action, FlyHome):
                threading.Thread(target=self._fly_home, daemon=True).start()
            elif isinstance(action, LeaveFleet):
                self.leave_fleet()
            elif isinstance(action, RejoinFleet):
                self.rejoin_fleet()

    def leave_fleet(self) -> None:
        """Give up this drone's frontier reservations at once (§4.4)."""
        exploration = getattr(self, "exploration", None)
        coordinator = getattr(exploration, "coordinator", None)
        if coordinator is not None:
            coordinator.release(exploration.generation)

    def rejoin_fleet(self) -> None:
        self.node.get_logger().info(f"[{self.id}] flying again; rejoining the fleet")

    def _remember_objective(self, generation: int, objective: str) -> None:
        self._objectives[generation] = objective
        while len(self._objectives) > OBJECTIVES_REMEMBERED:
            del self._objectives[next(iter(self._objectives))]

    def objective_claimed(self, objective: str, generation: int) -> None:
        """Session hook: `generation` now belongs to an operator objective."""
        self._remember_objective(generation, objective)
        if objective != "return_home":
            return
        reason, actions = self.supervisor.operator_return(
            self._flight_inputs(time.monotonic())
        )
        if reason is not None:
            if self.set_nav_status_if_current(generation, "failed"):
                self._nav_failure_reason = reason
            return
        self._return_generation = generation
        self._apply(actions)

    def _fly_home(self) -> None:
        planner = getattr(self, "objective_planner", None)
        if planner is None:
            return
        claim = planner.claim_objective("return_home", None)
        with self._goal_lock:
            self._remember_objective(claim.generation, "return_home")
            self._return_generation = claim.generation
        planner.execute_claimed(claim)

    def flight_command(self, action, goal=None):
        """Operator flight actions; returns the refusal reason, or None.

        `goal` is the clicked point of an `explore_region` task (Task 19)."""
        with self._goal_lock:
            inputs = self._flight_inputs(time.monotonic())
            if action == "takeoff":
                reason, actions = self.supervisor.takeoff(
                    inputs, self._space_above_clear(inputs)
                )
            elif action == "land":
                x, y, _z, _yaw = inputs.pose
                reason, actions = self.supervisor.land(inputs, self._landing_site(x, y))
            else:
                reason, actions = f"unknown flight action {action!r}", []
            self._apply(actions)
        if reason is not None:
            self.node.get_logger().warn(f"[{self.id}] {action} refused: {reason}")
        return reason

    def _flight_tick(self) -> None:
        now = time.monotonic()
        with goal_lock_if_free(self) as held:
            if not held:
                return
            inputs = self._flight_inputs(now)
            clear = (
                self._space_above_clear(inputs)
                if self.supervisor.state == LANDED
                else False
            )
            actions = self.supervisor.tick(inputs, clear)
            if (
                self.supervisor.state == RETURNING
                and self._return_generation is not None
                and self._return_generation == self._goal_generation
                and self.nav_status == "failed"
                and self._goal_handle is None
            ):
                # MGG could not plan the way home at all.
                self._return_generation = None
                actions += self.supervisor.route_finished(
                    inputs, "return_home", False, None
                )
            self._apply(actions)
        self._probe_home_route(now)

    def _probe_home_route(self, now: float) -> None:
        planner = getattr(self, "objective_planner", None)
        probe = getattr(planner, "probe_home_route", None)
        if (
            not callable(probe)
            or self.supervisor.state not in AIRBORNE
            or now < self._next_home_probe
            or (self._home_probe is not None and self._home_probe.is_alive())
        ):
            return
        self._next_home_probe = now + HOME_PROBE_PERIOD_S

        def run():
            outcome, _reason, route = probe()
            self._home_route_m = plan_length_m(route) if outcome == "ready" else None

        self._home_probe = threading.Thread(target=run, daemon=True)
        self._home_probe.start()

    # ---------------------------------------------------- route execution

    def follow_path(
        self,
        plan,
        expected_generation: int | None = None,
        not_after: float | None = None,
        pre_submit=None,
    ):
        """Fly every MGG waypoint through EGO-Planner."""
        if not plan.poses:
            return False
        objective = self._objectives.get(expected_generation, "explore")
        refusal = self.supervisor.route_refusal(objective)
        waypoints = ego_waypoints(plan)
        if objective == "explore":
            # Scouting keeps to the preferred height band; operator goals
            # and the way home fly where they were asked to.
            waypoints = within_height_band(
                waypoints, self.ground.top, self.flight_config.height_band_m
            )
        with self._goal_lock:
            if (
                expected_generation is not None
                and expected_generation != self._goal_generation
            ):
                return None
            if not_after is not None and time.monotonic() >= not_after:
                return None
            if refusal is not None:
                self.goal = None
                self.planned_path = []
                self.nav_status, self.mode = "failed", "idle"
                self._nav_failure_reason = refusal
                return False
            if pre_submit is not None and not pre_submit():
                return None
            if expected_generation is None:
                self._cancel_nav()
            generation = self._goal_generation
            route = EgoRoute(waypoints, plan.frame_id, time.monotonic())
            self._goal_handle = route
            self._route_objective = objective
            final = plan.poses[-1]
            self.goal = {
                "x": final.x,
                "y": final.y,
                "z": final.z,
                "yaw": math.atan2(
                    2.0 * (final.qw * final.qz + final.qx * final.qy),
                    1.0 - 2.0 * (final.qy * final.qy + final.qz * final.qz),
                ),
                "frame_id": plan.frame_id,
            }
            self.planned_path = [
                {"x": pose.x, "y": pose.y, "z": pose.z} for pose in plan.poses
            ]
            self._follow_path_display = (generation, plan)
            self._reset_route_watchdog()
            self.nav_status, self.mode = "active", "nav"
            self._nav_failure_reason = None
            self._send_ego_goal(route.target())
            self._publish_source(SOURCE_EGO)
        exploration = getattr(self, "exploration", None)
        if exploration is not None:
            exploration.controller_accepted(generation)
        return generation

    def _ego_tick(self) -> None:
        with goal_lock_if_free(self) as held:
            if not held:
                return
            route = self._goal_handle
            if not isinstance(route, EgoRoute) or self.nav_status != "active":
                return
            pose = self.map_pose()
            outcome = route.observe(
                time.monotonic(),
                (pose["x"], pose["y"], pose.get("z", 0.0)),
                self._ego_state,
            )
            generation = self._goal_generation
            if outcome == NEXT:
                self._send_ego_goal(route.target())
            elif outcome == ARRIVED:
                self._finish_route("succeeded", generation)
            elif outcome == FAILED:
                self._finish_route("failed", generation, route.failure_reason())

    def _finish_route(
        self, status: str, generation: int, reason: str | None = None
    ) -> None:
        if generation != self._goal_generation:
            return
        objective = self._route_objective
        self._goal_handle = None
        self._route_objective = None
        self.goal = None
        self.planned_path = []
        self.nav_status, self.mode = status, "idle"
        self._nav_failure_reason = reason if status == "failed" else None
        self._reset_route_watchdog()
        self._publish_ego_cancel()
        self._hold_here()
        exploration = getattr(self, "exploration", None)
        if exploration is not None:
            exploration.controller_finished()
        if objective == "return_home":
            self._return_generation = None
            inputs = self._flight_inputs(time.monotonic())
            home_site = (
                self._landing_site(self._pad[0], self._pad[1])
                if self._pad is not None
                else None
            )
            self._apply(
                self.supervisor.route_finished(
                    inputs, "return_home", status == "succeeded", home_site
                )
            )

    def _fail_route_progress(self, generation: int, reason: str) -> bool:
        with self._goal_lock:
            if (
                generation != self._goal_generation
                or self.nav_status != "active"
                or not isinstance(self._goal_handle, EgoRoute)
            ):
                return False
            self._finish_route("failed", generation, reason)
            return True

    def _cancel_nav(self) -> int:
        with self._goal_lock:
            self._hold_goal_motion()
            self._goal_generation += 1
            if isinstance(self._goal_handle, EgoRoute):
                self._publish_ego_cancel()
                self._hold_here()
            self._goal_handle = None
            self._route_objective = None
            self._nav_failure_reason = None
            self._reset_route_watchdog()
            return self._goal_generation

    def stop(self) -> None:
        """Hover in place (never cut the motors)."""
        exploration = getattr(self, "exploration", None)
        if exploration is not None:
            exploration.stop(cancel_navigation=False)
        with self._goal_lock:
            self._pending_drive = None
            self._end_teleop()
            self._apply(self.supervisor.stop(self._flight_inputs(time.monotonic())))
            self._cancel_nav()
            self.goal = None
            self.planned_path = []
            self.nav_status, self.mode = "idle", "estop"

    # ------------------------------------------------------------ teleop

    def note_drive_command(
        self, linear: float, angular: float, vertical: float = 0.0
    ) -> None:
        self._pending_drive = (float(linear), float(angular), float(vertical))
        self._last_link_at = time.monotonic()

    def drive(self, linear: float, angular: float, vertical: float = 0.0) -> None:
        """Teleop while flying: along the heading, turning, climbing or
        descending, within the drone's teleop limits. A zero command hovers.
        Take-off, landing and the way home belong to the supervisor, so a
        drive then does nothing; Stop (hover) interrupts them."""
        with self._goal_lock:
            if self.supervisor.state != FLYING:
                self._end_teleop()
                return
            self._cancel_nav()
            self.goal = None
            self.planned_path = []
            self.nav_status = "idle"
            command = teleop_command(linear, angular, vertical, self.flight_config)
            if not command.moving:
                self._end_teleop()
                self.mode = "idle"
                self._hold_here()
                return
            now = time.monotonic()
            if not self.teleop.active:
                self.teleop.start(self._pose_tuple(), now)
            self._teleop_command = command
            self._last_drive_at = now
            self.mode = "teleop"

    def _end_teleop(self) -> None:
        self._teleop_command = None
        self._last_drive_at = 0.0
        self.teleop.stop()
        if self.mode == "teleop":
            self.mode = "idle"

    def _pose_tuple(self) -> tuple[float, float, float, float]:
        pose = self.map_pose()
        return (pose["x"], pose["y"], pose.get("z", 0.0), pose["yaw"])

    def _teleop_tick(self) -> None:
        """Move the teleop setpoint; on the 20 Hz watchdog timer."""
        with goal_lock_if_free(self) as held:
            if not held or self._teleop_command is None:
                return
            if self.supervisor.state != FLYING:
                self._end_teleop()
                return
            pose = self._pose_tuple()
            hold = self.teleop.step(
                time.monotonic(),
                pose,
                self._teleop_command,
                self.ground.top(pose[0], pose[1]),
            )
            self._publish_setpoint(hold)
            self._publish_source(SOURCE_ADAPTER)

    def _watchdogs(self) -> None:
        super()._watchdogs()
        self._teleop_tick()

    def drive_watchdog(self) -> None:
        """The deadman, as for the ground robots: teleop input older than
        drive_timeout_s hovers the drone."""
        if self.mode != "teleop" or self._last_drive_at == 0.0:
            return
        if time.monotonic() - self._last_drive_at <= self._cfg_timeout(
            "drive_timeout_s"
        ):
            return
        with goal_lock_if_free(self) as held:
            if held and self.mode == "teleop":
                self.drive(0.0, 0.0)

    # `link_watchdog` and `stop_teleop` are AdapterLinkMixin's, unchanged: a
    # lost link stops teleop only, through `_stop_teleop` -> `drive(0, 0)`,
    # which hovers. Scouting, routes and the supervisor's flight carry on.

    # ------------------------------------------------------------ status

    def navigation_ready(self) -> bool:
        planner = getattr(self, "objective_planner", None)
        client = getattr(planner, "client", None)
        return self._ego_state is not None and (
            client is None or client.service_is_ready()
        )

    def recover_nav_if_down(self) -> bool:
        return False  # No Nav2 to recover on a drone.

    def capabilities(self) -> list[str]:
        return [*super().capabilities(), "battery", "flight"]

    def state(self):
        state = super().state()
        pose = self.map_pose()
        state["battery"] = round(self.battery_model.charge, 3)
        state["flight"] = self.supervisor.telemetry(time.monotonic(), pose.get("z"))
        return state
```

- [ ] **Step 5: Build drones in the adapter**

In `adapters/adapter_sim/adapter_sim.py`, replace the body of `build_bridges` after `thresholds = sim_tilt_thresholds(fleet_cfg)` with:

```python
    from drone_bridge import DroneBridge

    bridges = []
    for i, platform in enumerate(platforms):
        drone = is_aerial(platform)
        bridges.append(
            (DroneBridge if drone else RobotBridge)(
                node,
                f"{prefix}{i}",
                http_url,
                platform,
                **({"fleet_cfg": fleet_cfg} if drone else {}),
                exploration_config={
                    "enabled": os.environ.get("SWARMDECK_MGG_ENABLED", "0").lower()
                    in ("1", "true", "yes"),
                    "peer_coordination": os.environ.get(
                        "SWARMDECK_PEER_COORDINATION", "0"
                    ).lower()
                    in ("1", "true", "yes"),
                    **planning_limits(platform),
                    "reservation_settle_s": SIM_RESERVATION_SETTLE_S,
                    # The simulation knows where it spawned every robot, so
                    # frontier reservations can be arbitrated in that frame
                    # while the robots' maps stay separate components.
                    "deployment_start_pose": (
                        start_poses.get(f"{prefix}{i}")
                        if os.environ.get("SWARMDECK_COORDINATION_FRAME", "").lower()
                        == "deployment"
                        else None
                    ),
                },
                planning_config={
                    "backend": os.environ.get("SWARMDECK_PLANNING_BACKEND", ""),
                    **planning_limits(platform),
                },
                **thresholds[platform],
            )
        )
    return bridges
```

- [ ] **Step 6: The protocol in the session**

In `adapters/session.py`:
- `command_matches_map_epoch`: change `kind in {"plan_objective", "body_command"}` to `kind in {"plan_objective", "body_command", "flight_command"}`, and in its `drive` clause change `(msg.get("linear", 0) != 0 or msg.get("angular", 0) != 0)` to `(msg.get("linear", 0) != 0 or msg.get("angular", 0) != 0 or msg.get("vertical", 0) != 0)`;
- leave the disconnect handling as it is: `_stop_teleop_on_disconnect` calls `bridge.stop_teleop()` for a drone as for a ground robot, and `_tick_session_state` keeps running `session_state_tick` while the server is unreachable (`test_link_loss_keeps_scouting_and_flying_its_route` covers the drone);
- replace the `elif kind == "drive":` branch with

```python
    elif kind == "drive":
        lin, ang = msg.get("linear", 0.0), msg.get("angular", 0.0)
        # Only a drone climbs or descends; ground robots never see `vertical`.
        extra = (
            (msg.get("vertical", 0.0),)
            if getattr(bridge, "drives_vertically", False)
            else ()
        )
        with getattr(bridge, "_goal_lock", nullcontext()):
            if not command_matches_map_epoch(bridge, msg):
                return
            latch = getattr(bridge, "note_drive_command", None)
            if callable(latch):
                latch(lin, ang, *extra)
            bridge.drive(lin, ang, *extra)
```

- in the `goal_exploration.cancel()` kind tuple add `"flight_command",`;
- in the `plan_objective` claim block, right after `owned = claim(...)` (still inside the `with ... _goal_lock` block) add:

```python
                    noted = getattr(bridge, "objective_claimed", None)
                    if callable(noted):
                        # A drone's adapter flies home differently (§4.2).
                        noted(objective, owned.generation)
```

- after the `elif kind == "body_command":` branch add:

```python
    elif kind == "flight_command":
        fn = getattr(bridge, "flight_command", None)
        if callable(fn):
            action = str(msg.get("action", ""))
            goal = msg.get("goal")

            def flight_if_current():
                with getattr(bridge, "_goal_lock", nullcontext()):
                    if not command_matches_map_epoch(bridge, msg):
                        return None
                return fn(action, goal=goal)

            await loop.run_in_executor(None, flight_if_current)
```

In `adapters/protocol/README.md`: add to the Commands block `{ "type": "flight_command", "action": "takeoff" }` and `{ "type": "flight_command", "action": "land" }`; add a "### Drones" section after "Simulation velocity ownership":

```markdown
### Drones

A drone advertises `flight`. Its `robot_state.pose` carries `z`, and
`robot_state.flight` reports the flight: `state` (`landed`, `taking_off`,
`flying`, `returning`, `landing`, `emergency_landing`), `battery_pct`,
`remaining_s` (flight time left at cruise), `needed_home_s`, `margin_s`,
`margin_warning`, `recharge_remaining_s`, `auto_relaunch`, `operator_task`,
`height_m` and `alerts` (`code`, `level`, `message`). `flight_command` takes
`takeoff` and `land`; a refusal is reported through `alerts`. A navigation
goal while landed fails with "the drone is landed; take off first". `drive`
takes an optional `vertical` (m/s, up positive; the server sends it to
drones only, ground robots ignore it): while flying, the drone flies along
its heading at `linear`, turns at `angular` and climbs or descends at
`vertical`, within its teleop limits, with the same drive deadman as the
ground robots. A zero `drive` and `stop` hover the drone in place; only a
touchdown disarms it. As for the ground robots (see "Operator link loss"),
a lost operator link stops teleop only, and teleop hovers the drone.
Scouting, a route to a goal, a take-off, a return and a landing carry on
out of contact, and a low-battery return starts whatever the link.
```

and add a row to the Capabilities table: `| flight | Accept flight_command; report robot_state.flight |`.

- [ ] **Step 7: The server relay**

`server/swarmdeck_server/fleet/registry.py`:
- in `Robot`, after `battery: float | None = None` add `flight: dict[str, Any] | None = None`;
- in `to_state`, after `"battery": self.battery,` add `"flight": self.flight if self.online else None,`;
- in `update_state`, after `if "battery" in msg: r.battery = msg["battery"]` add

```python
        if "flight" in msg:
            r.flight = msg["flight"] if isinstance(msg["flight"], dict) else None
```

- in `send`, change `msg.get("type") in {"plan_objective", "body_command"}` to `msg.get("type") in {"plan_objective", "body_command", "flight_command"}`, and `(msg.get("linear") or msg.get("angular"))` to `(msg.get("linear") or msg.get("angular") or msg.get("vertical"))`.

`server/swarmdeck_server/api/gui_socket.py`:
- in both sets `{"return_home", "body_command", "start_explore"}` and `{"return_home", "drive", "body_command"}` add `"flight_command"`;
- after `router = APIRouter()` add

```python
FLIGHT_ACTIONS = ("takeoff", "land")


def flight_command_message(msg: dict[str, Any]) -> dict[str, Any] | None:
    """The adapter command for a GUI flight action, or None when unknown."""
    action = str(msg.get("action") or "")
    if action not in FLIGHT_ACTIONS:
        return None
    return {"type": "flight_command", "action": action, **state.stamps()}


# A drone's teleop climb or descent, m/s; its adapter narrows it further.
VERTICAL_LIMIT_MPS = 1.0


def drive_message(msg: dict[str, Any], flight: bool) -> dict[str, Any] | None:
    """The adapter drive command for a GUI drive, or None when malformed.

    `vertical` (Move up / Move down) is kept for a drone only; a non-finite
    one is zero."""
    payload = msg.get("payload") if isinstance(msg.get("payload"), dict) else msg
    try:
        linear = max(-0.8, min(0.8, float(payload.get("linear", 0.0))))
        angular = max(-1.5, min(1.5, float(payload.get("angular", 0.0))))
        vertical = float(payload.get("vertical", 0.0) or 0.0)
    except (TypeError, ValueError):
        return None
    command = {"type": "drive", "linear": linear, "angular": angular}
    if flight:
        if not math.isfinite(vertical):
            vertical = 0.0
        limit = VERTICAL_LIMIT_MPS
        command["vertical"] = max(-limit, min(limit, vertical))
    return command
```

(add `import math` to the module imports if it is not there), and replace the body of the `elif kind == "drive":` branch after its capability check with

```python
        command = drive_message(msg, state.registry.can(rid, "flight"))
        if command is None:
            return
        sent = await state.registry.send(rid, {**command, **state.stamps()})
        if sent:
            state.registry.robots[rid].goal = None
```

- in `handle_gui_message`, after the `body_command` branch add

```python
    elif kind == "flight_command":
        command = flight_command_message(msg)
        if command is None or not state.registry.can(rid, "flight"):
            return
        await state.registry.send(rid, command)
```

`server/swarmdeck_server/api/state.py`, after `sync_navigation_alert` add:

```python
_flight_alerts: dict[str, set[str]] = {}


async def sync_flight_alerts(robot) -> None:
    """Mirror a drone's own flight alerts (robot_state.flight.alerts):
    raised while it reports them, cleared when it stops."""
    rid = robot.robot_id
    flight = robot.flight if isinstance(getattr(robot, "flight", None), dict) else {}
    current: dict[str, dict] = {}
    for alert in flight.get("alerts") or []:
        if (
            isinstance(alert, dict)
            and isinstance(alert.get("code"), str)
            and alert.get("level") in ("info", "warn", "critical")
        ):
            current[f"flight_{rid}_{alert['code']}"] = alert
    for alert_id in _flight_alerts.get(rid, set()) - set(current):
        await clear_alert(alert_id)
    for alert_id, alert in current.items():
        await raise_alert(
            alert_id,
            alert["level"],
            "flight",
            str(alert.get("message", ""))[:512],
            rid,
        )
    _flight_alerts[rid] = set(current)
```

`server/swarmdeck_server/api/adapter_socket.py`, in the `robot_state` branch, after `await state.sync_navigation_alert(robot)` add `await state.sync_flight_alerts(robot)`.

- [ ] **Step 8: Run all the gates and commit**

```bash
server/.venv/bin/pytest -q
server/.venv/bin/python -m pytest tests/deployment autonomy/tests -q
black adapters server/swarmdeck_server server/tests/test_flight_relay.py
black --check --diff .
git add adapters/adapter_sim/drone_bridge.py adapters/adapter_sim/adapter_sim.py adapters/session.py \
  adapters/protocol/README.md adapters/test/test_drone_bridge.py adapters/test/test_session.py \
  server/swarmdeck_server/fleet/registry.py server/swarmdeck_server/api/gui_socket.py \
  server/swarmdeck_server/api/state.py server/swarmdeck_server/api/adapter_socket.py \
  server/tests/test_flight_relay.py
git commit -m "Fly MGG's paths with EGO-Planner from a drone adapter, with take-off and landing commands"
```

Expected: every suite passes before the commit.

- [ ] **Step 9: Smoke-test in SubT on tuf**

```bash
git push tuf planning-refactor
ssh tuf 'cd ~/swarmdeck-ws/swarmdeck && ./scripts/sim-up --down; ./scripts/sim-up --scenario drone_subt --render gpu --odometry drift'
```

In the dashboard (tuf's UI, `http://tuf:5173` through `./scripts/tunnel.sh` if needed) or with `curl`, check through the server that: the drone registers with `flight` and `flight.state` `landed`; a navigate goal fails with "take off first"; the GUI socket command `{"type": "flight_command", "robot_id": "robot_0", "action": "takeoff"}` (browser devtools on the dashboard socket) arms it and it reaches `flying` at about 1.2 m; Explore flies EGO routes (`nav_status` active, EGO goals on `/robot_0/ego/goal`); Return Home flies back and lands at the pad (`flight.state` `landed`, `recharge_remaining_s` counting down). Record the result as a row in `docs/operations/drone-scout.md` and commit it ("Record the drone adapter smoke test in SubT").

---

## Phase E — Delivery step 4: MGG aerial hooks

**Run Phase E only after the tour/auction plan (`~/Projects/swarmdeck-lanes/mgg-spec`, `ros2/docs/plans/2026-09-25-tour-exploration.md`) has landed on MGGPlanner `ros2`.** Tasks 16–18 edit code that plan creates (`mgg::FrontierCluster`, `mgg::TourCostMatrix`, `mgg::computeTourCosts`, `mgg::GraphDistanceCache`, `mgg::reachedDistance`, `mgg::kUnreachableCost`, `mgg::TourBidData`, `mgg::bidderCosts`, `mgg::FleetCoordinator`, `mgg_ros::fromTourBidMsg`/`toTourBidMsg`, `PlannerNode::refreshTour`, `PlannerNode::tourCandidates`, `PlannerNode::ownTourBid`, `PlannerNode::fleetTick`, `PlannerNode::tour_distances_`, `PlannerNode::fleet_`, `mgg_msgs/msg/TourBid.msg`). Where a snippet quotes surrounding code, re-read the landed code first: the anchors are function names, not line numbers.

**Lane setup (once, before Task 16):**

```bash
cd ~/Projects/MGGPlanner
git fetch origin
git log --oneline -1 origin/ros2 -- ros2/src/mgg_core/src/fleet_coordinator.cpp   # must exist: the auction has landed
git worktree add ~/Projects/swarmdeck-lanes/mgg-drone -b drone-hooks origin/ros2
```

Save this as `/tmp/mgg-drone/tuf-run.sh` and `chmod +x` it (the tour plan's lane script, pointed at this lane). Run it from `~/Projects/swarmdeck-lanes/mgg-drone`.

```bash
#!/bin/bash
# usage: tuf-run.sh on|off test|quick [PKG BIN FILTER]
# Syncs this lane's MGG sources to tuf:/tmp/mgg-drone/ws-<variant>/src and
# builds/tests there with docker run --rm --cpus 8, MAKEFLAGS=-j3, one colcon worker.
set -e
variant=$1; mode=$2; pkg=$3; bin=$4; filt=$5
src=$(git rev-parse --show-toplevel)/ros2/src
ws=/tmp/mgg-drone/ws-$variant
ssh -o BatchMode=yes tuf "mkdir -p $ws/src"
rsync -rlpD --checksum --delete -e "ssh -o BatchMode=yes" $src/ tuf:$ws/src/
if [ "$variant" = on ]; then opt=-DMGG_WITH_OCTOMAP=ON; img=swarmdeck-mgg:voxel-bb45403; else opt=-DMGG_WITH_OCTOMAP=OFF; img=swarmdeck-mgg:latest; fi
build="MAKEFLAGS=-j3 colcon build --parallel-workers 1 --event-handlers console_direct- --cmake-args -DCMAKE_BUILD_TYPE=Release $opt"
case $mode in
  test) cmd="$build > build.log 2>&1 || { grep -B2 -A8 'error' build.log | head -80; exit 1; }; tail -n 2 build.log; rm -rf build/*/test_results; colcon test --parallel-workers 1 --event-handlers console_direct- > test.log 2>&1; colcon test-result --verbose > results.log 2>&1; tail -n 40 results.log" ;;
  quick) cmd="MAKEFLAGS=-j3 colcon build --packages-up-to $pkg --parallel-workers 1 --event-handlers console_direct- --cmake-args -DCMAKE_BUILD_TYPE=Release $opt > quick.log 2>&1 || { grep -B2 -A8 'error' quick.log | head -80; exit 1; }; source install/setup.bash; cd build/$pkg && ./$bin --gtest_filter='$filt' 2>&1 | grep -E '^\[ *(OK|FAILED|PASSED) *\]|Failure|Expected|Which is|Value of|Actual|error|rror:' | head -80" ;;
esac
ssh -o BatchMode=yes tuf "docker run --rm --cpus 8 -u \$(id -u):\$(id -g) -e HOME=/tmp -v $ws:/work -w /work $img bash -c \"source /opt/ros/jazzy/setup.bash; $cmd\""
```

The gates of every MGG task: `/tmp/mgg-drone/tuf-run.sh off test` and `/tmp/mgg-drone/tuf-run.sh on test`, each ending with `0 errors, 0 failures`.

### Task 16: An exploration region for "Explore here"

**Repo:** MGGPlanner, lane `drone-hooks`.

**Files:**
- Modify: `ros2/src/mgg_core/include/mgg_core/gain.h`, `ros2/src/mgg_core/src/gain.cpp`, `ros2/src/mgg_core/test/test_gain.cpp`
- Create: `ros2/src/mgg_msgs/srv/PlannerSetExplorationRegion.srv`; Modify: `ros2/src/mgg_msgs/CMakeLists.txt`
- Modify: `ros2/src/mgg_ros/include/mgg_ros/planner_node.h`, `ros2/src/mgg_ros/src/planner_node.cpp`, `ros2/src/mgg_ros/test/test_planner_node.cpp`

**Interfaces:**
- Consumes: `mgg::GainContext`, `mgg::BoundedSpaceParams::{setBound, setCenter, isInsideSpace}`, `PlannerNode::makeGainContext`, `PlannerNode::tourCandidates` (tour plan Task 6/11), `mgg::FrontierCluster::position`.
- Produces: `GainContext::gain_region` (`const BoundedSpaceParams*`, voxels outside contribute no gain); service `set_exploration_region` (`mgg_msgs/srv/PlannerSetExplorationRegion`: `bool active`, `geometry_msgs/Point min`, `geometry_msgs/Point max` → `bool success`, `string message`), in the planner's world frame; `PlannerNode::exploration_region_` (`std::optional<mgg::BoundedSpaceParams>`), `PlannerNode::onExplorationRegionRequest(...)`, `std::vector<mgg::FrontierCluster> PlannerNode::insideExplorationRegion(std::vector<mgg::FrontierCluster>) const`; test helpers `PlannerNodeTestPeer::setExplorationRegion(PlannerNode&, bool, Eigen::Vector3d, Eigen::Vector3d)`, `PlannerNodeTestPeer::insideExplorationRegion(PlannerNode&, std::vector<mgg::FrontierCluster>)`. SwarmDeck (Task 19) calls the service together with the existing `set_exploration_target`.

- [ ] **Step 1: Write the failing gain test**

In `ros2/src/mgg_core/test/test_gain.cpp`, after `TEST(Gain, NoGainZonesSuppressTheirContents)` add:

```cpp
TEST(Gain, AGainRegionIgnoresEverythingOutsideIt) {
  Fixture f;
  VolumetricGain without;
  computeVolumetricGain(StateVec(4.0, 0, 0, 0), without, f.ctx);

  BoundedSpaceParams far_away;
  far_away.type = BoundedSpaceType::kCuboid;
  far_away.setBound(Eigen::Vector3d(100, 100, 100), Eigen::Vector3d(110, 110, 110));
  far_away.setCenter(Eigen::Vector3d::Zero(), false);
  f.ctx.gain_region = &far_away;
  VolumetricGain outside;
  computeVolumetricGain(StateVec(4.0, 0, 0, 0), outside, f.ctx);
  EXPECT_EQ(outside.num_unknown_voxels, 0);

  BoundedSpaceParams everywhere;
  everywhere.type = BoundedSpaceType::kCuboid;
  everywhere.setBound(Eigen::Vector3d(-50, -50, -50), Eigen::Vector3d(50, 50, 50));
  everywhere.setCenter(Eigen::Vector3d::Zero(), false);
  f.ctx.gain_region = &everywhere;
  VolumetricGain inside;
  computeVolumetricGain(StateVec(4.0, 0, 0, 0), inside, f.ctx);
  EXPECT_EQ(inside.num_unknown_voxels, without.num_unknown_voxels);
}
```

Run: `/tmp/mgg-drone/tuf-run.sh off quick mgg_core test_gain 'Gain.*'`
Expected: compile error, `'struct mgg::GainContext' has no member named 'gain_region'`.

- [ ] **Step 2: Implement the gain region**

In `gain.h`, `struct GainContext`, after `no_gain_zones` add:

```cpp
  /// When set, only voxels inside this volume count: the operator's
  /// "Explore here" region (drone scout design §3.5). Optional.
  const BoundedSpaceParams* gain_region = nullptr;
```

In `gain.cpp`, after `inNoGainZone` add:

```cpp
bool outsideGainRegion(const GainContext& ctx, const Eigen::Vector3d& voxel) {
  return ctx.gain_region != nullptr && !ctx.gain_region->isInsideSpace(voxel);
}
```

and in `computeVolumetricGain`, after `if (inNoGainZone(ctx, voxel)) continue;` add `if (outsideGainRegion(ctx, voxel)) continue;`.

Run the quick test again. Expected: `Gain.*` pass.

- [ ] **Step 3: Add the service**

Create `ros2/src/mgg_msgs/srv/PlannerSetExplorationRegion.srv`:

```
# Explore only inside a box (drone scout design §3.5, "Explore here"): voxels
# outside it give no gain and frontier clusters outside it are not toured.
# In the planner's world frame. active = false clears it.
bool active
geometry_msgs/Point min
geometry_msgs/Point max
---
bool success
string message
```

In `ros2/src/mgg_msgs/CMakeLists.txt`, after `  "srv/PlannerSetExplorationTarget.srv"` add `  "srv/PlannerSetExplorationRegion.srv"`.

- [ ] **Step 4: Write the failing node tests**

In `ros2/src/mgg_ros/test/test_planner_node.cpp`, add to `PlannerNodeTestPeer`:

```cpp
  static std::shared_ptr<mgg_msgs::srv::PlannerSetExplorationRegion::Response>
  setExplorationRegion(PlannerNode& node, bool active,
                       const Eigen::Vector3d& min, const Eigen::Vector3d& max) {
    auto request =
        std::make_shared<mgg_msgs::srv::PlannerSetExplorationRegion::Request>();
    request->active = active;
    request->min.x = min.x();
    request->min.y = min.y();
    request->min.z = min.z();
    request->max.x = max.x();
    request->max.y = max.y();
    request->max.z = max.z();
    auto response =
        std::make_shared<mgg_msgs::srv::PlannerSetExplorationRegion::Response>();
    node.onExplorationRegionRequest(request, response);
    return response;
  }
  static std::vector<mgg::FrontierCluster> insideExplorationRegion(
      PlannerNode& node, std::vector<mgg::FrontierCluster> clusters) {
    const std::lock_guard<std::recursive_mutex> lock(node.planner_mutex_);
    return node.insideExplorationRegion(std::move(clusters));
  }
```

and before the closing `}  // namespace mgg_ros`:

```cpp
TEST_F(PlannerNodeTest, AnExplorationRegionKeepsTheTourInsideIt) {
  auto node = makeNode("exploration_region");
  mgg::FrontierCluster pit;
  pit.id = 11;
  pit.position = Eigen::Vector3d(2.0, 0.0, -6.0);
  mgg::FrontierCluster corridor;
  corridor.id = 12;
  corridor.position = Eigen::Vector3d(20.0, 0.0, 1.0);
  const std::vector<mgg::FrontierCluster> both{pit, corridor};

  EXPECT_EQ(PlannerNodeTestPeer::insideExplorationRegion(*node, both).size(), 2u);
  auto response = PlannerNodeTestPeer::setExplorationRegion(
      *node, true, Eigen::Vector3d(-1, -3, -10), Eigen::Vector3d(5, 3, 0));
  ASSERT_TRUE(response->success) << response->message;
  const auto inside = PlannerNodeTestPeer::insideExplorationRegion(*node, both);
  ASSERT_EQ(inside.size(), 1u);
  EXPECT_EQ(inside[0].id, 11u);

  response = PlannerNodeTestPeer::setExplorationRegion(
      *node, false, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
  ASSERT_TRUE(response->success);
  EXPECT_EQ(PlannerNodeTestPeer::insideExplorationRegion(*node, both).size(), 2u);
}

TEST_F(PlannerNodeTest, AnEmptyOrNonFiniteRegionIsRefused) {
  auto node = makeNode("exploration_region_bad");
  EXPECT_FALSE(PlannerNodeTestPeer::setExplorationRegion(
                   *node, true, Eigen::Vector3d(1, 1, 1), Eigen::Vector3d(0, 2, 2))
                   ->success);
  EXPECT_FALSE(PlannerNodeTestPeer::setExplorationRegion(
                   *node, true, Eigen::Vector3d(0, 0, 0),
                   Eigen::Vector3d(std::nan(""), 1, 1))
                   ->success);
}
```

Run: `/tmp/mgg-drone/tuf-run.sh on quick mgg_ros test_planner_node 'PlannerNodeTest.*Region*'`
Expected: compile error, `no member named 'onExplorationRegionRequest'`.

- [ ] **Step 5: Implement the region in the node**

In `planner_node.h`: add `#include "mgg_msgs/srv/planner_set_exploration_region.hpp"` with the other service includes; next to `onExplorationTargetRequest` declare

```cpp
  /// "Explore here" (drone scout §3.5): gain and tour only inside a box.
  void onExplorationRegionRequest(
      const std::shared_ptr<mgg_msgs::srv::PlannerSetExplorationRegion::Request>
          request,
      std::shared_ptr<mgg_msgs::srv::PlannerSetExplorationRegion::Response>
          response);
  /// `clusters` without those outside the exploration region, if one is set.
  std::vector<mgg::FrontierCluster> insideExplorationRegion(
      std::vector<mgg::FrontierCluster> clusters) const;
```

and next to `exploration_target_srv_` add the members

```cpp
  rclcpp::Service<mgg_msgs::srv::PlannerSetExplorationRegion>::SharedPtr
      exploration_region_srv_;
  std::optional<mgg::BoundedSpaceParams> exploration_region_;
```

In `planner_node.cpp`, after the `exploration_target_srv_ = create_service<...>(...)` statement in the constructor add:

```cpp
  exploration_region_srv_ =
      create_service<mgg_msgs::srv::PlannerSetExplorationRegion>(
          "set_exploration_region",
          [this](const std::shared_ptr<
                     mgg_msgs::srv::PlannerSetExplorationRegion::Request>
                     req,
                 std::shared_ptr<
                     mgg_msgs::srv::PlannerSetExplorationRegion::Response>
                     res) { onExplorationRegionRequest(req, res); },
          rclcpp::ServicesQoS(), callback_group_);
```

in `makeGainContext`, after `ctx.no_gain_zones = ...;` add

```cpp
  ctx.gain_region = exploration_region_ ? &*exploration_region_ : nullptr;
```

after `onExplorationTargetRequest` add:

```cpp
void PlannerNode::onExplorationRegionRequest(
    const std::shared_ptr<mgg_msgs::srv::PlannerSetExplorationRegion::Request>
        request,
    std::shared_ptr<mgg_msgs::srv::PlannerSetExplorationRegion::Response>
        response) {
  const std::lock_guard<std::recursive_mutex> lock(planner_mutex_);
  if (!request->active) {
    exploration_region_.reset();
    ++tour_assignment_version_;
    response->success = true;
    response->message = "exploration region cleared";
    return;
  }
  const Eigen::Vector3d min(request->min.x, request->min.y, request->min.z);
  const Eigen::Vector3d max(request->max.x, request->max.y, request->max.z);
  if (!min.allFinite() || !max.allFinite() ||
      !(min.array() < max.array()).all()) {
    response->success = false;
    response->message = "exploration region must be finite with min < max";
    return;
  }
  mgg::BoundedSpaceParams region;
  region.type = mgg::BoundedSpaceType::kCuboid;
  region.setBound(min, max);
  region.setCenter(Eigen::Vector3d::Zero(), /*use_extension=*/false);
  exploration_region_ = region;
  // The tour's candidates change: solve again.
  ++tour_assignment_version_;
  response->success = true;
  response->message = "exploring inside the region only";
}

std::vector<mgg::FrontierCluster> PlannerNode::insideExplorationRegion(
    std::vector<mgg::FrontierCluster> clusters) const {
  if (!exploration_region_) return clusters;
  clusters.erase(std::remove_if(clusters.begin(), clusters.end(),
                                [this](const mgg::FrontierCluster& cluster) {
                                  return !exploration_region_->isInsideSpace(
                                      cluster.position);
                                }),
                 clusters.end());
  return clusters;
}
```

In `PlannerNode::tourCandidates`, wrap its final value: change its last `return <expr>;` to `return insideExplorationRegion(<expr>);` (every return in the function, if it has more than one).

`tour_assignment_version_` is the tour plan's member (its Task 6) that `refreshTour` passes to `tour_planner_->needsSolve(...)`; bumping it makes the tour solve again.

- [ ] **Step 6: Run the gates and commit**

```bash
/tmp/mgg-drone/tuf-run.sh on quick mgg_ros test_planner_node 'PlannerNodeTest.*Region*'
/tmp/mgg-drone/tuf-run.sh off test
/tmp/mgg-drone/tuf-run.sh on test
git add ros2/src/mgg_core/include/mgg_core/gain.h ros2/src/mgg_core/src/gain.cpp \
  ros2/src/mgg_core/test/test_gain.cpp ros2/src/mgg_msgs/srv/PlannerSetExplorationRegion.srv \
  ros2/src/mgg_msgs/CMakeLists.txt ros2/src/mgg_ros/include/mgg_ros/planner_node.h \
  ros2/src/mgg_ros/src/planner_node.cpp ros2/src/mgg_ros/test/test_planner_node.cpp
git commit -m "Explore only inside an operator's region when one is set"
```

Expected: both gates `0 errors, 0 failures`.

---

### Task 17: Battery reach caps tour costs and bids; bids carry the bidder's speed

**Repo:** MGGPlanner, lane `drone-hooks`.

**Files:**
- Modify: `ros2/src/mgg_core/include/mgg_core/tour_costs.h`, `ros2/src/mgg_core/src/tour_costs.cpp`, `ros2/src/mgg_core/test/test_tour_costs.cpp`
- Modify: `ros2/src/mgg_msgs/msg/TourBid.msg`
- Modify: `ros2/src/mgg_core/include/mgg_core/fleet_types.h`, `ros2/src/mgg_core/src/fleet_types.cpp`, `ros2/src/mgg_core/test/test_fleet_types.cpp`
- Modify: `ros2/src/mgg_core/src/fleet_auction.cpp`, `ros2/src/mgg_core/test/test_fleet_auction.cpp`
- Modify: `ros2/src/mgg_ros/src/fleet_conversions.cpp`, `ros2/src/mgg_ros/test/test_fleet_conversions.cpp`
- Modify: `ros2/src/mgg_ros/include/mgg_ros/planner_node.h`, `ros2/src/mgg_ros/src/planner_node.cpp`, `ros2/src/mgg_ros/test/test_planner_node.cpp`

**Interfaces:**
- Consumes: `mgg::TourCostMatrix`, `mgg::kUnreachableCost`, `mgg::GraphDistanceCache::from`, `mgg::reachedDistance`, `mgg::FrontierCluster::representative_vertex_id`, `mgg::TourBidData`, `mgg::bidderCosts`, `mgg::ClusterPool`, `mgg::CostEstimateFn`, `mgg_ros::fromTourBidMsg`/`toTourBidMsg`, `PlannerNode::{refreshTour, ownTourBid, tour_distances_, graph_revision_, planning_params_}`, the global graph's root (home) as vertex 0 (`seedGlobalGraph` creates `new mgg::Vertex(0, root_state)`).
- Produces:
  - `void mgg::capTourCostsByReach(TourCostMatrix& costs, const std::vector<double>& cluster_to_home, double reach_m);` — a cluster whose cost from the robot plus its way home exceeds `reach_m` becomes unreachable.
  - `TourBid.msg` fields `float64 speed_mps` (0: unknown), `float64 reach_m` (`.inf`: no limit), `geometry_msgs/Point home`; `TourBidData::{speed_mps = 0.0, reach_m = +inf, home = Zero}`; `wellFormed` refuses a negative/non-finite speed, a NaN or negative reach, a non-finite home.
  - `bidderCosts` caps every pool cluster by the bidder's reach (cost from pose + estimate back home) and divides costs by the bidder's speed: the auction compares time.
  - `PlannerNode`: subscription `flight_reach_m` (`std_msgs/Float64`, metres of flight left for exploring, `+inf` when unset), member `flight_reach_m_`, `std::vector<double> PlannerNode::homeDistances(const std::vector<mgg::FrontierCluster>&)`, constant `kHomeVertexId = 0`; the tour and the bid are capped by it; bids carry `speed_mps = planning_params_.v_max`. Test helper `PlannerNodeTestPeer::setFlightReach(PlannerNode&, double)`. SwarmDeck (Task 19) publishes `/<robot>/mgg/flight_reach_m`.

- [ ] **Step 1: Write the failing core tests**

In `ros2/src/mgg_core/test/test_tour_costs.cpp`, before the closing `}  // namespace`:

```cpp
TEST(TourCosts, ReachCapsClustersTheRobotCouldNotReturnFrom) {
  TourCostMatrix costs;
  costs.from_robot = {5.0, 10.0, mgg::kUnreachableCost};
  costs.between = {{0.0, 5.0, 1.0}, {5.0, 0.0, 1.0}, {1.0, 1.0, 0.0}};
  mgg::capTourCostsByReach(costs, {5.0, 10.0, 1.0}, 16.0);
  EXPECT_EQ(costs.from_robot[0], 5.0);  // 5 there + 5 back
  EXPECT_EQ(costs.from_robot[1], mgg::kUnreachableCost);  // 10 + 10
  EXPECT_EQ(costs.from_robot[2], mgg::kUnreachableCost);
  TourCostMatrix unlimited;
  unlimited.from_robot = {50.0};
  unlimited.between = {{0.0}};
  mgg::capTourCostsByReach(unlimited, {50.0},
                           std::numeric_limits<double>::infinity());
  EXPECT_EQ(unlimited.from_robot[0], 50.0);
}
```

In `ros2/src/mgg_core/test/test_fleet_types.cpp`, before the closing `}  // namespace`:

```cpp
TEST(FleetTypes, ADronesSpeedReachAndHomeMustBeValid) {
  mgg::TourBidData bid;
  EXPECT_TRUE(bid.wellFormed());
  EXPECT_TRUE(std::isinf(bid.reach_m));
  bid.speed_mps = -1.0;
  EXPECT_FALSE(bid.wellFormed());
  bid.speed_mps = 4.0;
  bid.reach_m = std::nan("");
  EXPECT_FALSE(bid.wellFormed());
  bid.reach_m = 120.0;
  bid.home = Eigen::Vector3d(0.0, std::numeric_limits<double>::infinity(), 0.0);
  EXPECT_FALSE(bid.wellFormed());
  bid.home = Eigen::Vector3d::Zero();
  EXPECT_TRUE(bid.wellFormed());
}
```

In `ros2/src/mgg_core/test/test_fleet_auction.cpp`, before the closing `}  // namespace`:

```cpp
mgg::ClusterPool twoClusterPool() {
  mgg::ClusterPool pool;
  pool.clusters = {cluster(1, 4, 8.0), cluster(2, 1, 20.0)};
  pool.member_ids = {{1}, {2}};
  return pool;
}

TourBidData droneBid() {
  TourBidData bid;
  bid.robot_id = 4;
  bid.pose = mgg::StateVec(0.0, 0.0, 0.0, 0.0);
  bid.clusters = {cluster(1, 4, 8.0)};
  bid.costs_from_pose = {8.0};
  bid.costs_between = {0.0};
  return bid;
}

const mgg::CostEstimateFn kStraight = [](const Eigen::Vector3d& a,
                                         const Eigen::Vector3d& b) {
  return (a - b).norm();
};

TEST(FleetAuction, BidderCostsAreTimeAtTheBiddersSpeed) {
  TourBidData bid = droneBid();
  bid.speed_mps = 4.0;
  const AuctionBidder drone =
      mgg::bidderCosts(bid, {0}, twoClusterPool(), kStraight);
  EXPECT_DOUBLE_EQ(drone.from_pose[0], 2.0);   // 8 m at 4 m/s
  EXPECT_DOUBLE_EQ(drone.from_pose[1], 5.0);   // an estimated 20 m
  EXPECT_DOUBLE_EQ(drone.between[0][1], 3.0);  // 12 m
  bid.speed_mps = 0.0;  // unknown: metres, as before
  EXPECT_DOUBLE_EQ(mgg::bidderCosts(bid, {0}, twoClusterPool(), kStraight)
                       .from_pose[0],
                   8.0);
}

TEST(FleetAuction, BidderCostsSkipClustersBeyondReach) {
  TourBidData bid = droneBid();
  bid.reach_m = 30.0;
  bid.home = Eigen::Vector3d::Zero();
  const AuctionBidder drone =
      mgg::bidderCosts(bid, {0}, twoClusterPool(), kStraight);
  EXPECT_DOUBLE_EQ(drone.from_pose[0], 8.0);                  // 8 + 8 <= 30
  EXPECT_EQ(drone.from_pose[1], mgg::kUnreachableCost);  // 20 + 20 > 30
}
```

Run: `/tmp/mgg-drone/tuf-run.sh off quick mgg_core test_tour_costs '*'`
Expected: compile error, `'capTourCostsByReach' is not a member of 'mgg'`.

- [ ] **Step 2: Implement the core**

In `tour_costs.h`, after `computeTourCosts` declare:

```cpp
/// A robot with limited flight left (a drone on battery, drone scout design
/// §4.3) does not take clusters it could reach but not return from: those
/// whose cost from the robot plus `cluster_to_home` exceeds `reach_m` become
/// kUnreachableCost. An infinite reach changes nothing.
void capTourCostsByReach(TourCostMatrix& costs,
                         const std::vector<double>& cluster_to_home,
                         double reach_m);
```

In `tour_costs.cpp`, at the end of `namespace mgg`:

```cpp
void capTourCostsByReach(TourCostMatrix& costs,
                         const std::vector<double>& cluster_to_home,
                         double reach_m) {
  if (!std::isfinite(reach_m)) return;
  for (std::size_t i = 0;
       i < costs.from_robot.size() && i < cluster_to_home.size(); ++i) {
    if (costs.from_robot[i] + cluster_to_home[i] > reach_m) {
      costs.from_robot[i] = kUnreachableCost;
    }
  }
}
```

In `fleet_types.h`, `struct TourBidData`, after `bool request_auction = false;` add:

```cpp
  /// The bidder's cruise speed, m/s; 0 when unknown (costs stay metres).
  double speed_mps = 0.0;
  /// Metres of flight the bidder has left for exploring and returning home;
  /// infinite without a battery limit (drone scout design §4.3).
  double reach_m = std::numeric_limits<double>::infinity();
  /// Where the bidder must return to within its reach, this robot's frame.
  Eigen::Vector3d home = Eigen::Vector3d::Zero();
```

(add `#include <limits>` if the header lacks it). In `fleet_types.cpp`, `TourBidData::wellFormed`, after `if (!pose.allFinite()) return false;` add:

```cpp
  if (!std::isfinite(speed_mps) || speed_mps < 0.0) return false;
  if (std::isnan(reach_m) || reach_m < 0.0 || !home.allFinite()) return false;
```

In `fleet_auction.cpp`, `bidderCosts`, replace its final

```cpp
  if (bid.current_target != kNoCluster) {
    bidder.current_target = pool.indexOf(bid.current_target);
  }
  return bidder;
```

with

```cpp
  if (bid.current_target != kNoCluster) {
    bidder.current_target = pool.indexOf(bid.current_target);
  }
  // A bidder that must keep flight to get home bids on nothing it could not
  // reach and still return from (drone scout design §4.3).
  if (std::isfinite(bid.reach_m)) {
    for (std::size_t p = 0; p < n; ++p) {
      const double back = estimated(pool.clusters[p].position, bid.home);
      if (bidder.from_pose[p] + back > bid.reach_m) {
        bidder.from_pose[p] = kUnreachableCost;
      }
    }
  }
  // Costs become time at the bidder's own speed, so a fast scout wins the
  // far clusters a slow robot would take long to reach.
  if (bid.speed_mps > 0.0) {
    for (std::size_t p = 0; p < n; ++p) {
      if (std::isfinite(bidder.from_pose[p])) bidder.from_pose[p] /= bid.speed_mps;
      for (std::size_t q = 0; q < n; ++q) {
        if (std::isfinite(bidder.between[p][q])) {
          bidder.between[p][q] /= bid.speed_mps;
        }
      }
    }
  }
  return bidder;
```

Run: `/tmp/mgg-drone/tuf-run.sh off quick mgg_core test_fleet_auction '*'` and the same for `test_tour_costs` and `test_fleet_types`. Expected: all pass.

- [ ] **Step 3: The message and its conversions**

In `ros2/src/mgg_msgs/msg/TourBid.msg`, after `bool request_auction ...` add:

```
float64 speed_mps                  # cruise speed; 0: unknown (costs in metres)
float64 reach_m                    # flight left to explore and return; .inf: no limit
geometry_msgs/Point home           # where it must return to, in its planning frame
```

In `ros2/src/mgg_ros/test/test_fleet_conversions.cpp`, before the closing `}  // namespace`:

```cpp
TEST(FleetConversions, ADronesSpeedReachAndHomeTravelWithTheBid) {
  TourBidData bid = sampleBid();
  bid.speed_mps = 4.0;
  bid.reach_m = 250.0;
  bid.home = Eigen::Vector3d(1.0, 0.0, 0.0);
  Eigen::Isometry3d t_ours_theirs = Eigen::Isometry3d::Identity();
  t_ours_theirs.translation() = Eigen::Vector3d(5.0, 0.0, 0.0);
  const TourBidData out = mgg_ros::fromTourBidMsg(
      mgg_ros::toTourBidMsg(bid, "robot_4/odom"), t_ours_theirs);
  EXPECT_EQ(out.speed_mps, 4.0);
  EXPECT_EQ(out.reach_m, 250.0);
  EXPECT_TRUE(out.home.isApprox(Eigen::Vector3d(6.0, 0.0, 0.0)));
}
```

In `fleet_conversions.cpp`, `fromTourBidMsg`, before `return bid;` add:

```cpp
  bid.speed_mps = msg.speed_mps;
  bid.reach_m = msg.reach_m;
  bid.home = t_ours_theirs *
             Eigen::Vector3d(msg.home.x, msg.home.y, msg.home.z);
```

and in `toTourBidMsg`, before `return msg;` add:

```cpp
  msg.speed_mps = bid.speed_mps;
  msg.reach_m = bid.reach_m;
  msg.home.x = bid.home.x();
  msg.home.y = bid.home.y();
  msg.home.z = bid.home.z();
```

Run: `/tmp/mgg-drone/tuf-run.sh off quick mgg_ros test_fleet_conversions '*'`. Expected: pass.

- [ ] **Step 4: Write the failing node test**

In `test_planner_node.cpp`, add to `PlannerNodeTestPeer`:

```cpp
  static void setFlightReach(PlannerNode& node, double reach_m) {
    auto msg = std::make_shared<std_msgs::msg::Float64>();
    msg->data = reach_m;
    node.onFlightReach(msg);
  }
  static double flightReach(PlannerNode& node) {
    const std::lock_guard<std::recursive_mutex> lock(node.planner_mutex_);
    return node.flight_reach_m_;
  }
```

and the test:

```cpp
TEST_F(PlannerNodeTest, ABidCarriesTheRobotsSpeedReachAndHome) {
  auto node = makeNode("drone_bid");
  PlannerNodeTestPeer::observeFloor(*node, -1.5, 4.0, -1.5, 1.5);
  PlannerNodeTestPeer::acceptOdometry(*node, 0.0, 0.0, 1.0);
  EXPECT_TRUE(std::isinf(PlannerNodeTestPeer::flightReach(*node)));
  PlannerNodeTestPeer::setFlightReach(*node, 180.0);
  PlannerNodeTestPeer::setFlightReach(*node, std::nan(""));  // ignored
  EXPECT_EQ(PlannerNodeTestPeer::flightReach(*node), 180.0);
  const mgg_msgs::msg::TourBid bid = PlannerNodeTestPeer::ownTourBidMsg(*node);
  EXPECT_EQ(bid.reach_m, 180.0);
  EXPECT_GT(bid.speed_mps, 0.0);
}
```

Run: `/tmp/mgg-drone/tuf-run.sh on quick mgg_ros test_planner_node 'PlannerNodeTest.ABidCarries*'`
Expected: compile error, `no member named 'onFlightReach'`.

- [ ] **Step 5: Wire the reach into the node**

In `planner_node.h`: add `#include "std_msgs/msg/float64.hpp"`; declare

```cpp
  /// Metres of flight left for exploring and coming home (drone scout
  /// §4.3), from the drone's adapter; +inf until one arrives.
  void onFlightReach(const std_msgs::msg::Float64::SharedPtr msg);
  /// Graph distance from each cluster's representative to home (vertex 0).
  std::vector<double> homeDistances(const std::vector<mgg::FrontierCluster>& clusters);
```

and the members

```cpp
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr flight_reach_sub_;
  double flight_reach_m_ = std::numeric_limits<double>::infinity();
```

In `planner_node.cpp`: near the top of the file (inside `namespace mgg_ros`, before the constructor) add

```cpp
/// seedGlobalGraph creates the global graph's root, home, as vertex 0.
constexpr int kHomeVertexId = 0;
```

in the constructor, after the subscriptions, add

```cpp
  flight_reach_sub_ = create_subscription<std_msgs::msg::Float64>(
      "flight_reach_m", 10,
      [this](const std_msgs::msg::Float64::SharedPtr msg) { onFlightReach(msg); });
```

and the methods:

```cpp
void PlannerNode::onFlightReach(const std_msgs::msg::Float64::SharedPtr msg) {
  if (std::isnan(msg->data) || msg->data < 0.0) return;
  const std::lock_guard<std::recursive_mutex> lock(planner_mutex_);
  if (msg->data != flight_reach_m_) ++tour_assignment_version_;
  flight_reach_m_ = msg->data;
}

std::vector<double> PlannerNode::homeDistances(
    const std::vector<mgg::FrontierCluster>& clusters) {
  std::vector<double> distances(clusters.size(), mgg::kUnreachableCost);
  const mgg::ShortestPathsReport* report =
      tour_distances_.from(*global_graph_, graph_revision_, kHomeVertexId);
  if (report == nullptr) return distances;
  for (std::size_t i = 0; i < clusters.size(); ++i) {
    distances[i] =
        mgg::reachedDistance(*report, clusters[i].representative_vertex_id);
  }
  return distances;
}
```

In `refreshTour`, change `const mgg::TourCostMatrix costs = mgg::computeTourCosts(...)` to `mgg::TourCostMatrix costs = mgg::computeTourCosts(...)` and right after it add:

```cpp
    mgg::capTourCostsByReach(costs, homeDistances(clusters), flight_reach_m_);
```

In `ownTourBid`, right after `costs = mgg::computeTourCosts(...)` inside the `if (mgg::Vertex* link = ...)` branch add the same line `mgg::capTourCostsByReach(costs, homeDistances(clusters), flight_reach_m_);`; and right after `bid.claim_stamp_s = tour_planner_->targetSince();` add:

```cpp
  bid.speed_mps = planning_params_.v_max;
  bid.reach_m = flight_reach_m_;
  if (const mgg::Vertex* home = global_graph_->getVertex(kHomeVertexId)) {
    bid.home = home->state.head<3>();
  }
```

(`GraphManager::getVertex(int)` looks a vertex up by id; the root exists once `ownTourBid` gets past its `getNumVertices() <= 1` check.)

- [ ] **Step 6: Run the gates and commit**

```bash
/tmp/mgg-drone/tuf-run.sh on quick mgg_ros test_planner_node 'PlannerNodeTest.ABidCarries*'
/tmp/mgg-drone/tuf-run.sh off test
/tmp/mgg-drone/tuf-run.sh on test
git add ros2/src/mgg_core/include/mgg_core/tour_costs.h ros2/src/mgg_core/src/tour_costs.cpp \
  ros2/src/mgg_core/test/test_tour_costs.cpp ros2/src/mgg_core/include/mgg_core/fleet_types.h \
  ros2/src/mgg_core/src/fleet_types.cpp ros2/src/mgg_core/test/test_fleet_types.cpp \
  ros2/src/mgg_core/src/fleet_auction.cpp ros2/src/mgg_core/test/test_fleet_auction.cpp \
  ros2/src/mgg_msgs/msg/TourBid.msg ros2/src/mgg_ros/src/fleet_conversions.cpp \
  ros2/src/mgg_ros/test/test_fleet_conversions.cpp ros2/src/mgg_ros/include/mgg_ros/planner_node.h \
  ros2/src/mgg_ros/src/planner_node.cpp ros2/src/mgg_ros/test/test_planner_node.cpp
git commit -m "Cap a drone's tour and bids by its battery reach, and bid in time at each robot's speed"
```

Expected: both gates `0 errors, 0 failures`.

---

### Task 18: Leaving and rejoining the auction

**Repo:** MGGPlanner, lane `drone-hooks`.

**Files:**
- Modify: `ros2/src/mgg_msgs/msg/TourBid.msg`
- Modify: `ros2/src/mgg_core/include/mgg_core/fleet_types.h`
- Modify: `ros2/src/mgg_core/include/mgg_core/fleet_coordinator.h`, `ros2/src/mgg_core/src/fleet_coordinator.cpp`, `ros2/src/mgg_core/test/test_fleet_coordinator.cpp`
- Modify: `ros2/src/mgg_ros/src/fleet_conversions.cpp`, `ros2/src/mgg_ros/test/test_fleet_conversions.cpp`
- Modify: `ros2/src/mgg_ros/include/mgg_ros/planner_node.h`, `ros2/src/mgg_ros/src/planner_node.cpp`, `ros2/src/mgg_ros/test/test_planner_node.cpp`

**Interfaces:**
- Consumes: `mgg::FleetCoordinator::{onBid, tick, group, claimedByOthers, bundle, hasAward}`, its members `last_heard_s_`, `last_bids_`, `claims_` (`ClaimRegistry::release(int) -> bool`), `collecting_`, `seq_`, `last_bid_s_`, `bundle_`, `has_award_`, `requested_`, `assignment_version_`, `kNever`; `PlannerNode::fleet_`.
- Produces: `TourBid.msg` field `bool leaving`; `TourBidData::leaving = false`; `FleetCoordinator::leave(double now_s)`, `FleetCoordinator::rejoin()`, `bool FleetCoordinator::leaving() const`; a peer receiving a leaving bid drops the robot from its group and releases its claims at once (not after `fleet.claim_ttl_s`); service `leave_fleet` (`std_srvs/SetBool`: true leaves, false rejoins) and `PlannerNode::onLeaveFleet(...)`; test helpers `PlannerNodeTestPeer::leaveFleet(PlannerNode&, bool)`, `PlannerNodeTestPeer::fleetLeaving(PlannerNode&)`. SwarmDeck (Task 19) calls `/<robot>/mgg/leave_fleet` on landing or "Explore here", and again (false) after take-off.

- [ ] **Step 1: Write the failing coordinator test**

In `ros2/src/mgg_core/test/test_fleet_coordinator.cpp`, before the closing `}  // namespace`:

```cpp
TEST(FleetCoordinator, ALandingDroneLeavesAndItsClaimsAreReleasedAtOnce) {
  mgg::FleetParams params;
  FleetCoordinator lead(1, params, 0.2);
  FleetCoordinator drone(2, params, 0.2);
  const FleetCluster pit{mgg::ClusterId(77), 2, Eigen::Vector3d(5, 0, 0), 1000.0};
  const mgg::OwnBidFn drone_bid = [&pit]() {
    mgg::TourBidData bid;
    bid.pose = mgg::StateVec(0, 0, 0, 0);
    bid.clusters = {pit};
    bid.costs_from_pose = {5.0};
    bid.costs_between = {0.0};
    return bid;
  };
  const mgg::OwnBidFn lead_bid = []() {
    mgg::TourBidData bid;
    bid.pose = mgg::StateVec(40, 0, 0, 0);
    return bid;
  };
  const mgg::CostEstimateFn estimate = [](const Eigen::Vector3d& a,
                                          const Eigen::Vector3d& b) {
    return (a - b).norm();
  };
  const mgg::ExploredFn explored = [](const Eigen::Vector3d&) { return false; };
  const auto exchange = [&](double now) {
    const mgg::FleetTickOutput d = drone.tick(now, drone_bid, estimate, explored);
    if (d.bid) lead.onBid(*d.bid, now);
    const mgg::FleetTickOutput l = lead.tick(now, lead_bid, estimate, explored);
    if (l.bid) drone.onBid(*l.bid, now);
    if (l.award) drone.onAward(*l.award, now);
  };
  double t = 0.0;
  for (; t < 6.0; t += 0.1) exchange(t);
  ASSERT_TRUE(drone.hasAward());
  ASSERT_EQ(lead.claimedByOthers(t).size(), 1u);

  drone.leave(t);
  EXPECT_TRUE(drone.leaving());
  EXPECT_TRUE(drone.bundle().empty());
  exchange(t + 0.1);
  EXPECT_EQ(lead.group(t + 0.1), std::vector<int>{1});
  EXPECT_TRUE(lead.claimedByOthers(t + 0.1).empty());

  drone.rejoin();
  exchange(t + 0.2);
  EXPECT_EQ(lead.group(t + 0.2), (std::vector<int>{1, 2}));
}
```

Run: `/tmp/mgg-drone/tuf-run.sh off quick mgg_core test_fleet_coordinator 'FleetCoordinator.ALandingDrone*'`
Expected: compile error, `'class mgg::FleetCoordinator' has no member named 'leave'`.

- [ ] **Step 2: Implement leaving**

In `ros2/src/mgg_msgs/msg/TourBid.msg`, after `geometry_msgs/Point home ...` add:

```
bool leaving                       # a deliberate exit (landing): release my claims now
```

In `fleet_types.h`, `struct TourBidData`, after `home` add:

```cpp
  /// The bidder is leaving the fleet on purpose (a drone landing, drone
  /// scout design §4.4): peers release its claims at once.
  bool leaving = false;
```

In `fleet_coordinator.h`, public section, after `takeOverOldestClaim` declare:

```cpp
  /// A deliberate exit (drone scout design §4.4): drop this robot's bundle
  /// and announce the exit in its bids, so peers release its claims at once
  /// instead of waiting fleet.claim_ttl_s. It neither bids nor auctions until
  /// rejoin().
  void leave(double now_s);
  /// Back in the fleet: bid at once and take part in the next auction.
  void rejoin();
  bool leaving() const { return leaving_; }
```

and in the private members, after `std::vector<int> pending_releases_;`:

```cpp
  bool leaving_ = false;
  bool leave_announced_ = false;
```

In `fleet_coordinator.cpp`, replace the first line of `onBid`'s body

```cpp
  if (bid.robot_id == robot_id_ || !bid.wellFormed()) return;
```

with

```cpp
  if (bid.robot_id == robot_id_ || !bid.wellFormed()) return;
  if (bid.leaving) {
    // A deliberate exit, not a silent peer: its claims go at once.
    last_heard_s_.erase(bid.robot_id);
    last_bids_.erase(bid.robot_id);
    if (claims_.release(bid.robot_id)) ++assignment_version_;
    if (collecting_) collecting_->bids.erase(bid.robot_id);
    return;
  }
```

In `tick`, right after `if (claims_changed) ++assignment_version_;` add:

```cpp
  if (leaving_) {
    // Announce the exit at once and then every auction interval, so a peer
    // that missed it still lets go; never auctioneer while away. `out` is
    // the FleetTickOutput declared at the top of tick().
    if (!leave_announced_ || now_s - last_bid_s_ >= params_.auction_interval_s) {
      TourBidData bid;
      bid.robot_id = robot_id_;
      bid.seq = ++seq_;
      bid.stamp_s = now_s;
      bid.leaving = true;
      out.bid = std::move(bid);
      last_bid_s_ = now_s;
      leave_announced_ = true;
    }
    collecting_.reset();
    return out;
  }
```

and at the end of the file (inside `namespace mgg`):

```cpp
void FleetCoordinator::leave(double) {
  leaving_ = true;
  leave_announced_ = false;
  bundle_.clear();
  has_award_ = false;
  requested_ = false;
  ++assignment_version_;
}

void FleetCoordinator::rejoin() {
  if (!leaving_) return;
  leaving_ = false;
  last_bid_s_ = kNever;
  ++assignment_version_;
}
```


In `fleet_conversions.cpp`: `fromTourBidMsg` add `bid.leaving = msg.leaving;` and `toTourBidMsg` add `msg.leaving = bid.leaving;`. In `test_fleet_conversions.cpp` extend `ADronesSpeedReachAndHomeTravelWithTheBid` (Task 17) with `bid.leaving = true;` before the round trip and `EXPECT_TRUE(out.leaving);` after it.

Run: `/tmp/mgg-drone/tuf-run.sh off quick mgg_core test_fleet_coordinator 'FleetCoordinator.*'`
Expected: all pass (the new test and the tour plan's).

- [ ] **Step 3: Write the failing node test**

In `test_planner_node.cpp`, add to `PlannerNodeTestPeer`:

```cpp
  static std::shared_ptr<std_srvs::srv::SetBool::Response> leaveFleet(
      PlannerNode& node, bool leave) {
    auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
    request->data = leave;
    auto response = std::make_shared<std_srvs::srv::SetBool::Response>();
    node.onLeaveFleet(request, response);
    return response;
  }
  static bool fleetLeaving(PlannerNode& node) {
    const std::lock_guard<std::recursive_mutex> lock(node.planner_mutex_);
    return node.fleet_ && node.fleet_->leaving();
  }
```

and the test:

```cpp
TEST_F(PlannerNodeTest, TheDroneLeavesAndRejoinsTheFleetOnRequest) {
  auto node = makeNode("leave_fleet");
  auto response = PlannerNodeTestPeer::leaveFleet(*node, true);
  ASSERT_TRUE(response->success) << response->message;
  EXPECT_TRUE(PlannerNodeTestPeer::fleetLeaving(*node));
  response = PlannerNodeTestPeer::leaveFleet(*node, false);
  ASSERT_TRUE(response->success);
  EXPECT_FALSE(PlannerNodeTestPeer::fleetLeaving(*node));
}
```

Run: `/tmp/mgg-drone/tuf-run.sh on quick mgg_ros test_planner_node 'PlannerNodeTest.TheDroneLeaves*'`
Expected: compile error, `no member named 'onLeaveFleet'`.

- [ ] **Step 4: The service**

In `planner_node.h`: add `#include "std_srvs/srv/set_bool.hpp"` (if absent), declare

```cpp
  /// A drone leaving the fleet on landing (true) or rejoining after take-off
  /// (false), drone scout design §4.4.
  void onLeaveFleet(const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
                    std::shared_ptr<std_srvs::srv::SetBool::Response> response);
```

and the member `rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr leave_fleet_srv_;`.

In `planner_node.cpp`, constructor, after `exploration_region_srv_ = ...` (Task 16):

```cpp
  leave_fleet_srv_ = create_service<std_srvs::srv::SetBool>(
      "leave_fleet",
      [this](const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
             std::shared_ptr<std_srvs::srv::SetBool::Response> res) {
        onLeaveFleet(req, res);
      },
      rclcpp::ServicesQoS(), callback_group_);
```

and the method:

```cpp
void PlannerNode::onLeaveFleet(
    const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
    std::shared_ptr<std_srvs::srv::SetBool::Response> response) {
  const std::lock_guard<std::recursive_mutex> lock(planner_mutex_);
  if (!fleet_) {
    response->success = false;
    response->message = "fleet assignment is off";
    return;
  }
  if (request->data) {
    fleet_->leave(now().seconds());
    response->message = "left the fleet; claims released";
  } else {
    fleet_->rejoin();
    response->message = "rejoined the fleet";
  }
  ++tour_assignment_version_;
  response->success = true;
}
```

- [ ] **Step 5: Run the gates, commit, push**

```bash
/tmp/mgg-drone/tuf-run.sh on quick mgg_ros test_planner_node 'PlannerNodeTest.TheDroneLeaves*'
/tmp/mgg-drone/tuf-run.sh off test
/tmp/mgg-drone/tuf-run.sh on test
git add ros2/src/mgg_msgs/msg/TourBid.msg ros2/src/mgg_core/include/mgg_core/fleet_types.h \
  ros2/src/mgg_core/include/mgg_core/fleet_coordinator.h ros2/src/mgg_core/src/fleet_coordinator.cpp \
  ros2/src/mgg_core/test/test_fleet_coordinator.cpp ros2/src/mgg_ros/src/fleet_conversions.cpp \
  ros2/src/mgg_ros/test/test_fleet_conversions.cpp ros2/src/mgg_ros/include/mgg_ros/planner_node.h \
  ros2/src/mgg_ros/src/planner_node.cpp ros2/src/mgg_ros/test/test_planner_node.cpp
git commit -m "Let a landing drone leave the fleet auction at once and rejoin after take-off"
git push origin drone-hooks
```

Then open a pull request of `drone-hooks` into `ros2` on `MISTLab/MGGPlanner` (`gh pr create --base ros2 --head drone-hooks`); once merged, note the merge commit SHA of `ros2` for Task 19's `MGG_REV`.

---

### Task 19: SwarmDeck hook-up: battery reach, leaving the fleet, "Explore here"; `MGG_REV`

**Repo:** SwarmDeck `planning-refactor`. Runs after Tasks 16–18 are merged on MGGPlanner `ros2`.

**Files:**
- Modify: `adapters/drone_battery.py`, `adapters/test/test_drone_battery.py`
- Modify: `adapters/flight_supervisor.py`, `adapters/test/test_flight_supervisor.py`
- Modify: `adapters/adapter_sim/drone_bridge.py`, `adapters/test/test_drone_bridge.py`
- Modify: `server/swarmdeck_server/api/gui_socket.py`, `server/tests/test_flight_relay.py`
- Modify: `adapters/protocol/README.md`
- Modify: `deploy/docker/Dockerfile.mgg`, `deploy/docker/Dockerfile.sim`, `deploy/docker/Dockerfile.robot-ros2` (`MGG_REV`), `docs/operations/drone-scout.md`

**Interfaces:**
- Consumes: MGG (Tasks 16–18) `/<robot>/mgg/set_exploration_region` (`mgg_msgs/srv/PlannerSetExplorationRegion`), `/<robot>/mgg/set_exploration_target` (`mgg_msgs/srv/PlannerSetExplorationTarget`, existing), `/<robot>/mgg/leave_fleet` (`std_srvs/srv/SetBool`), `/<robot>/mgg/flight_reach_m` (`std_msgs/Float64`); Task 14's supervisor; Task 15's `DroneBridge`; `MggObjectivePlanning._authority`, `_goal_in_frame`.
- Produces:
  - `drone_battery.flight_reach_m(config, remaining_s, cruise_mps, landing_s) -> float`.
  - `FlightSupervisor.start_operator_task(inputs, task: str) -> tuple[str | None, list]`, `FlightSupervisor.end_operator_task(inputs) -> list` (back to scouting); a low-battery return during an operator task says so and ends it.
  - `DroneBridge.flight_command` actions `explore_region` (`goal` = the clicked point as a navigate goal, component or navigation frame; the region around it is the drone config's `explore_half_extent_m`, `explore_below_m`, `explore_above_m`) and `resume_scouting`; helpers `_call_leave_fleet(leave: bool)`, `_call_region(active: bool, low, high)`, `_call_target(center | None)`, `_publish_reach(reach_m)`, `region_box(center, half_extent_m, below_m, above_m) -> tuple[tuple, tuple] | None` (module function).
  - Server GUI action `resume_scouting` (Task 20 routes `explore_region` through the live goal endpoint, which converts the clicked point into the robot's frame).

- [ ] **Step 1: Write the failing tests**

Append to `adapters/test/test_drone_battery.py`:

```python
from adapters.drone_battery import flight_reach_m


def test_reach_is_what_is_left_after_landing_and_the_reserve():
    # (600 - 10 - 120) s at 3 m/s, over the 1.3 route factor.
    assert flight_reach_m(CONFIG, 600.0, 3.0, 10.0) == pytest.approx(470 * 3 / 1.3)
    assert flight_reach_m(CONFIG, 100.0, 3.0, 10.0) == 0.0
```

Append to `adapters/test/test_flight_supervisor.py`:

```python
from adapters.flight_supervisor import RejoinFleet as _Rejoin


def test_an_operator_task_leaves_the_fleet_and_ends_in_scouting():
    sup = supervisor()
    assert sup.start_operator_task(inputs(0.0), "explore_region")[0] == LANDED_REASON
    t = fly(sup)
    reason, actions = sup.start_operator_task(inputs(t), "explore_region")
    assert reason is None and LeaveFleet() in actions
    assert sup.operator_task == "explore_region"
    scout = sup.end_operator_task(inputs(t + 1))
    assert _Rejoin() in scout and StartExploration() in scout
    assert sup.operator_task is None


def test_low_battery_breaks_off_an_operator_task_and_says_so():
    sup = supervisor()
    t = fly(sup)
    sup.start_operator_task(inputs(t), "explore_region")
    sup.battery.charge = 0.2
    sup.tick(inputs(t + 0.2, pose=(300.0, 0.0, 1.325, 0.0), armed=True))
    assert sup.state == RETURNING and sup.operator_task is None
    alert = next(a for a in sup.alerts() if a.code == "low_battery_return")
    assert "operator task" in alert.message
```

Append to `adapters/test/test_drone_bridge.py`:

```python
from types import SimpleNamespace
from unittest.mock import Mock


class FakeExploration:
    def __init__(self):
        self.active = False
        self.status = "idle"
        self.coordinator = None
        self.generation = 0

    def start(self):
        self.active = True
        self.status = "exploring"

    def stop(self, **_kwargs):
        self.active = False


def with_mgg(bridge):
    for name in ("_call_leave_fleet", "_call_region", "_call_target", "_publish_reach"):
        setattr(bridge, name, Mock())
    bridge.exploration = FakeExploration()
    bridge.objective_planner = SimpleNamespace(
        _authority=lambda: {},
        _goal_in_frame=lambda goal, authority: dict(goal, frame_id="robot_4/odom"),
        client=None,
    )
    return bridge


HERE = {"x": 10.0, "y": 0.0, "z": 1.3}


def test_explore_here_bounds_mgg_to_the_default_region_and_leaves_the_fleet(
    drone_module, sim_module
):
    bridge = with_mgg(make_bridge(drone_module, sim_module))
    assert bridge.flight_command("explore_region", goal=HERE) is None
    # DroneConfig defaults: +/- 5 m, 10 m below, 2 m above the clicked point.
    bridge._call_region.assert_called_once_with(
        True, (5.0, -5.0, -8.7), (15.0, 5.0, 3.3)
    )
    bridge._call_target.assert_called_once_with((10.0, 0.0, 1.3))
    bridge._call_leave_fleet.assert_called_once_with(True)
    assert bridge.exploration.active
    assert bridge.supervisor.operator_task == "explore_region"


def test_when_the_region_is_explored_the_drone_goes_back_to_scouting(
    drone_module, sim_module
):
    bridge = with_mgg(make_bridge(drone_module, sim_module))
    bridge.flight_command("explore_region", goal=HERE)
    bridge.exploration.active = False
    bridge.exploration.status = "locally_exhausted"
    bridge._flight_tick()
    bridge._call_region.assert_called_with(False, None, None)
    bridge._call_target.assert_called_with(None)
    bridge._call_leave_fleet.assert_called_with(False)
    assert bridge.exploration.active and bridge.supervisor.operator_task is None


def test_resume_scouting_ends_the_task_early(drone_module, sim_module):
    bridge = with_mgg(make_bridge(drone_module, sim_module))
    bridge.flight_command("explore_region", goal=HERE)
    assert bridge.flight_command("resume_scouting") is None
    assert bridge.supervisor.operator_task is None
    bridge._call_region.assert_called_with(False, None, None)


def test_explore_here_needs_a_flying_drone_and_a_point(drone_module, sim_module):
    landed = with_mgg(make_bridge(drone_module, sim_module, state=LANDED))
    assert landed.flight_command("explore_region", goal=HERE) == LANDED_REASON
    flying = with_mgg(make_bridge(drone_module, sim_module))
    assert "centre" in flying.flight_command("explore_region", goal={"x": 1.0})
    assert "centre" in flying.flight_command("explore_region", goal=None)
    flying._call_region.assert_not_called()


def test_reach_is_published_while_flying(drone_module, sim_module):
    bridge = with_mgg(make_bridge(drone_module, sim_module))
    bridge._flight_tick()
    reach = bridge._publish_reach.call_args.args[0]
    assert reach > 1000.0  # a full battery near home
```

Append to `server/tests/test_flight_relay.py`:

```python
def test_resume_scouting_is_a_gui_flight_action():
    assert gui_socket.flight_command_message({"action": "resume_scouting"})[
        "action"
    ] == "resume_scouting"
```

Run: `server/.venv/bin/pytest adapters/test/test_drone_battery.py adapters/test/test_flight_supervisor.py adapters/test/test_drone_bridge.py server/tests/test_flight_relay.py -q`
Expected: FAIL (`ImportError: cannot import name 'flight_reach_m'`, missing supervisor and bridge methods).

- [ ] **Step 2: Reach and operator tasks in the ROS-free core**

In `adapters/drone_battery.py`, after `time_needed_home` add:

```python
def flight_reach_m(
    config: BatteryConfig, remaining_s: float, cruise_mps: float, landing_s: float
) -> float:
    """Metres the drone may still fly out and back (drone scout §4.3): the
    time left after landing and the reserve, at cruise, over the route
    factor. MGG caps the drone's tour and bids by it."""
    spare = remaining_s - landing_s - config.reserve_s
    return max(0.0, spare) * cruise_mps / config.route_factor
```

In `adapters/flight_supervisor.py`, add after `stop`:

```python
    def start_operator_task(self, inputs: FlightInputs, task: str):
        """An operator task ("explore_region"): the drone leaves the fleet
        and its claims go while it is away (§3.5)."""
        refusal = self.route_refusal("navigate")
        if refusal is not None:
            return refusal, []
        self.operator_task = task
        return None, [LeaveFleet()]

    def end_operator_task(self, inputs: FlightInputs):
        """The task is done (or the operator ended it): back to scouting.
        Outside `flying` (a return or a landing took over) there is nothing
        to resume."""
        self.operator_task = None
        if self.state != FLYING:
            return []
        return [RejoinFleet(), StartExploration()]
```

and in `tick`, replace the `low_battery_return` alert block

```python
            self._alert(
                "low_battery_return",
                "warn",
                f"Low battery: returning home ({verdict.remaining_s:.0f} s left, "
                f"{verdict.needed_s:.0f} s needed)",
            )
```

with

```python
            abandoned = (
                "; breaking off the operator task" if self.operator_task else ""
            )
            self.operator_task = None
            self._alert(
                "low_battery_return",
                "warn",
                f"Low battery: returning home ({verdict.remaining_s:.0f} s left, "
                f"{verdict.needed_s:.0f} s needed){abandoned}",
            )
```

and in `_emergency`, after `self._machine.go(EMERGENCY_LANDING, inputs.now)` add `self.operator_task = None`.

- [ ] **Step 3: The bridge**

In `adapters/test/test_drone_bridge.py`, `make_bridge`, add `"_call_leave_fleet"`, `"_call_region"`, `"_call_target"` and `"_publish_reach"` to the names replaced by `MagicMock()` (every bridge test that leaves the fleet or ticks the flight now reaches MGG's services and the reach topic).

In `adapters/adapter_sim/drone_bridge.py`:

1. Imports: add `from std_msgs.msg import Float64` (to the `std_msgs.msg` import), `from adapters.drone_battery import flight_reach_m`, and `from adapters.flight_state import AIRBORNE, FLYING, LANDED, RETURNING` stays.
2. After the module constants add:

```python
FINISHED_EXPLORATION = ("complete", "locally_exhausted", "blocked", "stopped")


def region_box(center, half_extent_m, below_m, above_m):
    """The "Explore here" box around the clicked point: +/- half_extent_m
    horizontally, below_m down and above_m up (the drone config's defaults,
    validated there). None for a non-finite point."""
    if not all(math.isfinite(v) for v in center):
        return None
    x, y, z = center
    half, below, above = half_extent_m, below_m, above_m
    return (
        (x - half, y - half, round(z - below, 6)),
        (x + half, y + half, round(z + above, 6)),
    )
```

3. In `__init__`, after the existing publishers add:

```python
        from mgg_msgs.srv import PlannerSetExplorationRegion, PlannerSetExplorationTarget
        from std_srvs.srv import SetBool

        self._region_srv = PlannerSetExplorationRegion
        self._target_srv = PlannerSetExplorationTarget
        self._set_bool = SetBool
        self.pub_reach = node.create_publisher(Float64, f"{ns}/mgg/flight_reach_m", 10)
        self._leave_client = node.create_client(SetBool, f"{ns}/mgg/leave_fleet")
        self._region_client = node.create_client(
            PlannerSetExplorationRegion, f"{ns}/mgg/set_exploration_region"
        )
        self._target_client = node.create_client(
            PlannerSetExplorationTarget, f"{ns}/mgg/set_exploration_target"
        )
```

4. Add the MGG calls (asynchronous: never waited on, like `GoalExploration._send_target`):

```python
    def _call_leave_fleet(self, leave: bool) -> None:
        request = self._set_bool.Request()
        request.data = bool(leave)
        self._leave_client.call_async(request)

    def _call_region(self, active: bool, low, high) -> None:
        request = self._region_srv.Request()
        request.active = bool(active)
        if active:
            request.min.x, request.min.y, request.min.z = low
            request.max.x, request.max.y, request.max.z = high
        self._region_client.call_async(request)

    def _call_target(self, center) -> None:
        request = self._target_srv.Request()
        request.active = center is not None
        if center is not None:
            request.target.x, request.target.y, request.target.z = center
        self._target_client.call_async(request)

    def _publish_reach(self, reach_m: float) -> None:
        self.pub_reach.publish(Float64(data=float(reach_m)))

    def _clear_region(self) -> None:
        self._call_region(False, None, None)
        self._call_target(None)
```

5. Replace `leave_fleet` and `rejoin_fleet` with:

```python
    def leave_fleet(self) -> None:
        """Give up this drone's frontier claims at once (§4.4): SwarmDeck's
        reservations and MGG's auction."""
        exploration = getattr(self, "exploration", None)
        coordinator = getattr(exploration, "coordinator", None)
        if coordinator is not None:
            coordinator.release(exploration.generation)
        self._call_leave_fleet(True)

    def rejoin_fleet(self) -> None:
        self.node.get_logger().info(f"[{self.id}] flying again; rejoining the fleet")
        self._call_leave_fleet(False)
```

6. In `_fly_home`, as its first line add `self._clear_region()` (a return home ends "Explore here").
7. In `flight_command`, add these branches before the final `else:`:

```python
            elif action == "explore_region":
                reason, actions = self._start_region(inputs, goal)
            elif action == "resume_scouting":
                reason, actions = None, self._end_region(inputs)
```

and add the methods:

```python
    def _start_region(self, inputs, goal):
        """Fly to the clicked point and explore the default box around it
        (§3.5): MGG's exploration target is the point, its bounds the box."""
        refusal = self.supervisor.route_refusal("navigate")
        if refusal is not None:
            return refusal, []
        planner = getattr(self, "objective_planner", None)
        exploration = getattr(self, "exploration", None)
        if planner is None or exploration is None:
            return "exploration is not configured for this drone", []
        try:
            resolved = planner._goal_in_frame(goal, planner._authority() or {})
            center = (float(resolved["x"]), float(resolved["y"]), float(resolved["z"]))
        except (KeyError, TypeError, ValueError) as exc:
            return f"explore region centre: {exc}", []
        config = self.flight_config
        box = region_box(
            center,
            config.explore_half_extent_m,
            config.explore_below_m,
            config.explore_above_m,
        )
        if box is None:
            return "explore region centre: not a finite point", []
        reason, actions = self.supervisor.start_operator_task(inputs, "explore_region")
        if reason is not None:
            return reason, []
        self._call_region(True, *box)
        self._call_target(center)
        if exploration.active:
            exploration.stop(cancel_navigation=False)
        exploration.start()
        return None, actions

    def _end_region(self, inputs):
        if self.supervisor.operator_task != "explore_region":
            return []
        self._clear_region()
        return self.supervisor.end_operator_task(inputs)
```

8. In `_flight_tick`, after `actions = self.supervisor.tick(inputs, clear)` add:

```python
            exploration = getattr(self, "exploration", None)
            if (
                self.supervisor.operator_task == "explore_region"
                and exploration is not None
                and not exploration.active
                and getattr(exploration, "status", None) in FINISHED_EXPLORATION
            ):
                actions += self._end_region(inputs)
            if self.supervisor.state in AIRBORNE:
                telemetry = self.supervisor.telemetry(now, inputs.pose[2])
                self._publish_reach(
                    flight_reach_m(
                        self.flight_config.battery,
                        telemetry["remaining_s"],
                        self.flight_config.cruise_mps,
                        self.flight_config.landing_s(telemetry["height_m"] or 0.0),
                    )
                )
```

- [ ] **Step 4: The GUI action and the protocol**

In `server/swarmdeck_server/api/gui_socket.py` change `FLIGHT_ACTIONS = ("takeoff", "land")` to `FLIGHT_ACTIONS = ("takeoff", "land", "resume_scouting")`. In `adapters/protocol/README.md`, "### Drones", add: "`explore_region` carries `goal` (the clicked point, as a navigate goal): the drone leaves the fleet auction (its claims are released), flies to the point and MGG explores the box around it only (the drone config's `explore_half_extent_m`, `explore_below_m`, `explore_above_m`); when it is done the drone rejoins and scouts. `resume_scouting` ends the task early. A low-battery return ends the task and says so."

- [ ] **Step 5: Pin MGG**

Set `MGG_REV` to the merge commit of Tasks 16–18 on `ros2` in `deploy/docker/Dockerfile.mgg`, `deploy/docker/Dockerfile.sim` and `deploy/docker/Dockerfile.robot-ros2` (all three carry the same pin; `build-mgg-msgs.sh` then generates `PlannerSetExplorationRegion` and the new `TourBid` fields for the sim image). Add a row to `docs/operations/drone-scout.md` naming the MGG commit and what it adds.

- [ ] **Step 6: Run the gates and commit**

```bash
server/.venv/bin/pytest -q
server/.venv/bin/python -m pytest tests/deployment autonomy/tests -q
black adapters server/swarmdeck_server server/tests
black --check --diff .
git add adapters/drone_battery.py adapters/flight_supervisor.py adapters/adapter_sim/drone_bridge.py \
  adapters/test/test_drone_battery.py adapters/test/test_flight_supervisor.py adapters/test/test_drone_bridge.py \
  adapters/protocol/README.md server/swarmdeck_server/api/gui_socket.py server/tests/test_flight_relay.py \
  deploy/docker/Dockerfile.mgg deploy/docker/Dockerfile.sim deploy/docker/Dockerfile.robot-ros2 \
  docs/operations/drone-scout.md
git commit -m "Cap the drone's exploring by battery reach, leave the fleet on landing, and explore an operator's region"
```

Expected: every suite passes before the commit.

---

## Phase F — Delivery step 5: UI

### Task 20: Server: 3D drone goals and "Explore here" goals

**Repo:** SwarmDeck `planning-refactor`.

**Files:**
- Modify: `server/swarmdeck_server/api/replica_live.py` (`LiveGoal.explore_here`)
- Modify: `server/swarmdeck_server/api/teleop_routes.py` (`drone_camera_goal`)
- Modify: `adapters/adapter_sim/drone_bridge.py` (`_depth_hit` reports `z`)
- Test: `server/tests/test_replica_live.py`, `server/tests/test_flight_relay.py`, `adapters/test/test_drone_bridge.py`

**Interfaces:**
- Consumes: the live goal endpoint `POST /api/autonomy/replicas/components/live/{session}/goal` (component → navigation conversion, `navigation_goal`), `post_robot_camera_goal`, `camera_goal`, `footprint_half_diagonal`, `WALL_HIT_HEIGHT_M`, `WALL_CLEARANCE_M`, `WALL_GOAL_MIN_DISTANCE_M`; Task 19's adapter `flight_command` `explore_region`.
- Produces:
  - `LiveGoal.explore_here: bool = False`: the usual goal request with this flag set sends the drone `{"type": "flight_command", "action": "explore_region", "goal": <converted goal>}` instead of a navigate objective (the adapter explores its configured default region around the point, then scouts again); 409 for a robot without `flight`.
  - `teleop_routes.DRONE_GOAL_ABOVE_SURFACE_M = 1.0`, `teleop_routes.drone_camera_goal(point, pose, half_diagonal) -> dict | None`: for robots with `flight`, a camera click is a 3D goal — 1 m above a surface below the drone (a floor, a pit's bottom), or at a wall's height stopped short of it.
  - `DroneBridge._depth_hit(..., with_height=True)` adds the hit's navigation-frame `z`.

- [ ] **Step 1: Write the failing tests**

Append to `server/tests/test_replica_live.py`:

```python
def test_explore_here_goes_to_a_drone_as_a_flight_command(setup):
    client, registry, sink, _ = setup
    body = dict(
        robot_id="r0",
        component_id="component",
        solution_order=[0, -1],
        goal=dict(x=7, y=24, z=-5, yaw=0),
        explore_here=True,
    )
    assert client.post(BASE + "/goal", json=body).status_code == 409
    registry.robots["r0"].capabilities.append("flight")
    response = client.post(BASE + "/goal", json=body)
    assert response.status_code == 200
    sent = sink.send_json.call_args.args[0]
    assert sent["type"] == "flight_command" and sent["action"] == "explore_region"
    assert sent["goal"]["component_goal"]["z"] == -5
    assert "region" not in sent
```

Append to `server/tests/test_flight_relay.py`:

```python
import math

from swarmdeck_server.api.teleop_routes import drone_camera_goal

HOVERING = {"x": 0.0, "y": 0.0, "z": 1.3, "yaw": 0.0}


def test_a_drone_flies_one_metre_above_a_surface_it_clicked_below_it():
    goal = drone_camera_goal({"x": 5.0, "y": 0.0, "z": -4.0}, HOVERING, 0.354)
    assert goal == {"x": 5.0, "y": 0.0, "z": -3.0, "yaw": 0.0}


def test_a_drone_stops_short_of_a_wall_at_its_height():
    goal = drone_camera_goal({"x": 4.0, "y": 0.0, "z": 1.5}, HOVERING, 0.354)
    assert goal["x"] == 4.0 - (0.354 + 0.2) and goal["z"] == 1.5
    assert math.isclose(goal["yaw"], 0.0)
    assert drone_camera_goal({"x": 0.6, "y": 0.0, "z": 1.3}, HOVERING, 0.354) is None
    assert drone_camera_goal({"x": 4.0, "y": 0.0}, HOVERING, 0.354) is None
```

Append to `adapters/test/test_drone_bridge.py`:

```python
def test_a_camera_hit_reports_its_navigation_frame_height(
    drone_module, sim_module, monkeypatch
):
    bridge = make_bridge(drone_module, sim_module)
    bridge.base_height = 0.125
    monkeypatch.setattr(
        sim_module.RobotBridge,
        "_depth_hit",
        lambda self, bbox, image_header=None, polygon=None, *, with_height=False: (
            {"x": 5.0, "y": 0.0, "height": -3.0},
            None,
        ),
    )
    position, reason = bridge._depth_hit((0, 0, 1, 1), None, with_height=True)
    assert reason is None
    # Hovering at base_link z 1.3: the ground under base_link is 1.175, and
    # the hit is 3 m below that.
    assert position["z"] == pytest.approx(1.3 - 0.125 - 3.0)
```

Run: `server/.venv/bin/pytest server/tests/test_replica_live.py server/tests/test_flight_relay.py adapters/test/test_drone_bridge.py -q`
Expected: FAIL (the unknown `explore_here` field is ignored, so a navigate objective is sent instead of 409 / a flight command; `ImportError: cannot import name 'drone_camera_goal'`; `KeyError: 'z'`).

- [ ] **Step 2: The live goal endpoint**

In `server/swarmdeck_server/api/replica_live.py`: add `from ..bus import stamps`, and in `class LiveGoal`, after `explore_if_unknown: bool = False` add:

```python
    # A drone's "Explore here" (drone scout §3.5): explore the drone's default
    # region around the goal, then scout again.
    explore_here: bool = False
```

In `set_live_goal`, right after the `robot = registry.robots.get(...)` / `if robot is None: raise ...` lines add:

```python
    if command.explore_here and not registry.can(robot.robot_id, "flight"):
        raise HTTPException(409, "Only a drone can explore here")
```

and replace the final

```python
    if not await send_objective(
        registry,
        robot.robot_id,
        "navigate",
        goal,
        explore_if_unknown=command.explore_if_unknown,
    ):
        raise HTTPException(409, "Robot command connection is unavailable")
    return {"ok": True}
```

with

```python
    if command.explore_here:
        sent = await registry.send(
            robot.robot_id,
            {
                "type": "flight_command",
                "action": "explore_region",
                "goal": goal,
                **stamps(),
            },
        )
    else:
        sent = await send_objective(
            registry,
            robot.robot_id,
            "navigate",
            goal,
            explore_if_unknown=command.explore_if_unknown,
        )
    if not sent:
        raise HTTPException(409, "Robot command connection is unavailable")
    return {"ok": True}
```

- [ ] **Step 3: Camera goals for drones**

In `server/swarmdeck_server/api/teleop_routes.py`, after `camera_goal` add:

```python
# A drone flies to a surface it clicked below it, this far above it.
DRONE_GOAL_ABOVE_SURFACE_M = 1.0


def drone_camera_goal(
    point: dict[str, float], pose: dict[str, Any], half_diagonal: float
) -> dict[str, float] | None:
    """A drone's camera click as a 3D goal (drone scout §3.5).

    A hit more than WALL_HIT_HEIGHT_M below the drone is a surface to fly
    over (a floor, the bottom of a pit): the goal is DRONE_GOAL_ABOVE_SURFACE_M
    above it. Anything else is a wall or a ledge face: the goal is at the
    hit's height, backed off toward the drone like a ground robot's wall goal.
    None without the hit's `z`, or when that leaves too little room.
    """
    if "z" not in point:
        return None
    try:
        here_x, here_y = float(pose["x"]), float(pose["y"])
        here_z = float(pose.get("z", 0.0))
    except (KeyError, TypeError, ValueError):
        return None
    dx, dy = point["x"] - here_x, point["y"] - here_y
    yaw = math.atan2(dy, dx)
    if point["z"] < here_z - WALL_HIT_HEIGHT_M:
        return {
            "x": point["x"],
            "y": point["y"],
            "z": point["z"] + DRONE_GOAL_ABOVE_SURFACE_M,
            "yaw": yaw,
        }
    distance = math.hypot(dx, dy)
    kept = distance - (half_diagonal + WALL_CLEARANCE_M)
    if not math.isfinite(kept) or kept < WALL_GOAL_MIN_DISTANCE_M:
        return None
    return {
        "x": here_x + dx * kept / distance,
        "y": here_y + dy * kept / distance,
        "z": point["z"],
        "yaw": yaw,
    }
```

In `post_robot_camera_goal`, replace

```python
    goal = camera_goal(point, robot.pose, footprint_half_diagonal(robot))
```

with

```python
    if state.registry.can(robot_id, "flight"):
        goal = drone_camera_goal(point, robot.pose, footprint_half_diagonal(robot))
    else:
        goal = camera_goal(point, robot.pose, footprint_half_diagonal(robot))
```

- [ ] **Step 4: The drone reports the hit's height**

In `adapters/adapter_sim/drone_bridge.py`, in the status section, add:

```python
    def _depth_hit(
        self, bbox, image_header=None, polygon=None, *, with_height=False
    ):
        """RobotBridge's hit, plus its navigation-frame `z` for a camera goal:
        a drone's goals are 3D (§3.5)."""
        position, reason = super()._depth_hit(
            bbox, image_header, polygon, with_height=with_height
        )
        if position is not None and with_height and "height" in position:
            ground = self.map_pose().get("z", 0.0) - self.base_height
            position["z"] = round(ground + position["height"], 3)
        return position, reason
```

- [ ] **Step 5: Run the gates and commit**

```bash
server/.venv/bin/pytest -q
black server/swarmdeck_server/api/replica_live.py server/swarmdeck_server/api/teleop_routes.py adapters/adapter_sim/drone_bridge.py server/tests adapters/test/test_drone_bridge.py
black --check --diff .
git add server/swarmdeck_server/api/replica_live.py server/swarmdeck_server/api/teleop_routes.py \
  adapters/adapter_sim/drone_bridge.py server/tests/test_replica_live.py server/tests/test_flight_relay.py \
  adapters/test/test_drone_bridge.py
git commit -m "Send drones 3D camera goals and explore-here goals"
```

Expected: every suite passes before the commit.

---

### Task 21: UI: the drone's card, flight actions, Move up / Move down, and types

**Repo:** SwarmDeck `planning-refactor`.

**Files:**
- Modify: `ui/src/lib/types/protocol.ts`
- Create: `ui/src/lib/components/fleet/flightStatus.ts`, `ui/tests/flightStatus.test.ts`
- Create: `ui/src/lib/components/fleet/DroneFlightPanel.svelte`
- Modify: `ui/src/lib/components/fleet/RobotCard.svelte`
- Modify: `ui/src/lib/api/connection.ts` (`actions.takeoff`, `actions.land`, `actions.resumeScouting`; `actions.drive` takes an optional `vertical`)
- Modify: `ui/src/lib/components/controls/shortcuts.ts`, `ui/tests/shortcuts.test.ts` (`verticalKey`)
- Modify: `ui/src/lib/components/controls/DrivePanel.svelte` (Move up / Move down for robots with `flight`)
- Modify: `ui/package.json` (`test:fleet` runs the new test)

**Interfaces:**
- Consumes: Task 15/19 `robot_state.flight` (`state`, `battery_pct`, `remaining_s`, `needed_home_s`, `margin_s`, `margin_warning`, `recharge_remaining_s`, `auto_relaunch`, `operator_task`, `height_m`, `alerts`), capability `flight`, GUI message `flight_command` with `takeoff`, `land`, `resume_scouting`; Task 15's GUI `drive` payload field `vertical` (kept by the server for drones only).
- Produces:
  - Types: `Capability` gains `'flight'`; `FlightState`; `FlightAlert`; `FlightTelemetry`; `RobotState.flight?: FlightTelemetry | null`; `ClientMessage` gains `{ type: 'flight_command'; robot_id: string; action: 'takeoff' | 'land' | 'resume_scouting' }`, and the `drive` payload gains `vertical?: number`.
  - `flightStatus.ts`: `flightStateLabel(flight) -> string`, `formatDuration(seconds) -> string`, `heightLabel(height_m) -> string | null`, `type MarginTone`, `marginTone(flight) -> MarginTone`, `interface FlightControl { enabled; title }`, `takeoffControl(robot) -> FlightControl`, `landControl(robot) -> FlightControl`, `rechargeLabel(flight) -> string | null`, `DRONE_VERTICAL_MPS = 0.5`, `verticalVelocity(rise: boolean, descend: boolean) -> number`.
  - `shortcuts.ts`: `verticalKey(event) -> 'rise' | 'descend' | null` (R and Page Up rise, F and Page Down descend; the drive keys stay WASD / arrows).
  - `actions.drive(robotId, linear, angular, vertical?: number)`: `vertical` goes into the payload only when given.
  - `DroneFlightPanel.svelte` (props `robot: RobotState`), shown in `RobotCard` when `robot.flight` is present; Task 22 adds "Explore here" to it.
  - `DrivePanel.svelte`: Move up / Move down buttons and keys, shown and active only for a robot with `flight`.

- [ ] **Step 1: Write the failing helper tests**

Create `ui/tests/flightStatus.test.ts`:

```ts
import assert from 'node:assert/strict';
import test from 'node:test';

import {
  DRONE_VERTICAL_MPS,
  flightStateLabel,
  formatDuration,
  heightLabel,
  landControl,
  marginTone,
  rechargeLabel,
  takeoffControl,
  verticalVelocity
} from '../src/lib/components/fleet/flightStatus.ts';
import type { FlightTelemetry } from '../src/lib/types/protocol.ts';

function flight(overrides: Partial<FlightTelemetry> = {}): FlightTelemetry {
  return {
    state: 'landed',
    battery_pct: 90,
    remaining_s: 900,
    needed_home_s: 130,
    margin_s: 770,
    margin_warning: false,
    recharge_remaining_s: null,
    auto_relaunch: false,
    operator_task: null,
    height_m: null,
    alerts: [],
    ...overrides
  };
}

test('flight states read as the operator says them', () => {
  assert.equal(flightStateLabel(flight({ state: 'taking_off' })), 'TAKING OFF');
  assert.equal(flightStateLabel(flight({ state: 'emergency_landing' })), 'EMERGENCY LANDING');
  assert.equal(
    flightStateLabel(flight({ state: 'flying', operator_task: 'explore_region' })),
    'EXPLORING REGION'
  );
});

test('durations are minutes and seconds', () => {
  assert.equal(formatDuration(725), '12:05');
  assert.equal(formatDuration(59.6), '1:00');
  assert.equal(formatDuration(null), '—');
  assert.equal(formatDuration(Number.NaN), '—');
  assert.equal(heightLabel(1.23), '1.2 m');
  assert.equal(heightLabel(null), null);
});

test('the margin colour warns before the drone must turn back', () => {
  assert.equal(marginTone(flight()), 'ok');
  assert.equal(marginTone(flight({ margin_warning: true, margin_s: 90 })), 'warn');
  assert.equal(marginTone(flight({ margin_warning: true, margin_s: -5 })), 'danger');
});

test('take-off only from the ground, online and charged', () => {
  assert.equal(takeoffControl({ online: true, flight: flight() }).enabled, true);
  assert.equal(takeoffControl({ online: false, flight: flight() }).enabled, false);
  const flying = takeoffControl({ online: true, flight: flight({ state: 'flying' }) });
  assert.deepEqual([flying.enabled, flying.title], [false, 'Already flying']);
  const charging = takeoffControl({
    online: true,
    flight: flight({ recharge_remaining_s: 125 })
  });
  assert.equal(charging.enabled, false);
  assert.match(charging.title, /2:05/);
});

test('land only while in the air and not already landing', () => {
  assert.equal(landControl({ online: true, flight: flight() }).enabled, false);
  for (const state of ['taking_off', 'flying', 'returning'] as const) {
    assert.equal(landControl({ online: true, flight: flight({ state }) }).enabled, true);
  }
  assert.equal(landControl({ online: true, flight: flight({ state: 'landing' }) }).enabled, false);
});

test('the recharge countdown shows only while recharging', () => {
  assert.equal(rechargeLabel(flight({ recharge_remaining_s: 61 })), 'Recharging 1:01');
  assert.equal(rechargeLabel(flight()), null);
});

test('Move up and Move down give a vertical speed; both at once cancel', () => {
  assert.equal(verticalVelocity(true, false), DRONE_VERTICAL_MPS);
  assert.equal(verticalVelocity(false, true), -DRONE_VERTICAL_MPS);
  assert.equal(verticalVelocity(true, true), 0);
  assert.equal(verticalVelocity(false, false), 0);
});
```

(the import list at the top of the file already names `DRONE_VERTICAL_MPS` and `verticalVelocity`).

In `ui/tests/shortcuts.test.ts`, add `verticalKey` to the `shortcuts.ts` import list and append:

```ts
test('R and Page Up move a drone up, F and Page Down move it down', () => {
  assert.equal(verticalKey({ key: 'r', code: 'KeyR' }), 'rise');
  assert.equal(verticalKey({ key: 'R', code: 'KeyR' }), 'rise');
  assert.equal(verticalKey({ key: 'PageUp', code: 'PageUp' }), 'rise');
  assert.equal(verticalKey({ key: 'f', code: 'KeyF' }), 'descend');
  assert.equal(verticalKey({ key: 'PageDown', code: 'PageDown' }), 'descend');
});

test('drive keys and browser combinations are not vertical keys', () => {
  assert.equal(verticalKey({ key: 'w', code: 'KeyW' }), null);
  assert.equal(verticalKey({ key: 'ArrowUp', code: 'ArrowUp' }), null);
  assert.equal(verticalKey({ key: 'r', code: 'KeyR', ctrlKey: true }), null);
  assert.equal(verticalKey({ key: 'f', code: 'KeyF', metaKey: true }), null);
});
```

In `ui/package.json`, append ` tests/flightStatus.test.ts` to the `test:fleet` file list (`tests/shortcuts.test.ts` is already in it).

Run: `cd ui && npm run test:fleet`
Expected: FAIL (`Cannot find module .../flightStatus.ts`; `verticalKey` is not exported).

- [ ] **Step 2: The protocol types**

In `ui/src/lib/types/protocol.ts`:
- in `Capability`, after `| 'explore'` add

```ts
  /** A drone: takes flight_command and reports robot_state.flight. */
  | 'flight'
```

- after `export type AlertLevel = ...` add

```ts
export type FlightState =
  | 'landed'
  | 'taking_off'
  | 'flying'
  | 'returning'
  | 'landing'
  | 'emergency_landing';

export interface FlightAlert {
  code: string;
  level: AlertLevel;
  message: string;
}

/** A drone's flight and battery, as its adapter reports them. */
export interface FlightTelemetry {
  state: FlightState;
  battery_pct: number;
  /** Flight time left at cruise speed, seconds. */
  remaining_s: number;
  /** Time needed to fly home and land, reserve included, seconds. */
  needed_home_s: number | null;
  margin_s: number | null;
  margin_warning: boolean;
  recharge_remaining_s: number | null;
  auto_relaunch: boolean;
  /** 'explore_region' while on an operator task. */
  operator_task: string | null;
  height_m: number | null;
  alerts: FlightAlert[];
}
```

- in `RobotState`, after `exploration_coordination?: ...` add `flight?: FlightTelemetry | null;`
- in `ClientMessage`, after the `body_command` member add

```ts
  | { type: 'flight_command'; robot_id: string; action: 'takeoff' | 'land' | 'resume_scouting' }
```

  and change the `drive` member to

```ts
  | { type: 'drive'; robot_id: string; payload: { linear: number; angular: number; vertical?: number } }
```

- [ ] **Step 3: The helpers**

Create `ui/src/lib/components/fleet/flightStatus.ts`:

```ts
import type { FlightState, FlightTelemetry } from '../../types/protocol.ts';

const LABELS: Record<FlightState, string> = {
  landed: 'LANDED',
  taking_off: 'TAKING OFF',
  flying: 'FLYING',
  returning: 'RETURNING',
  landing: 'LANDING',
  emergency_landing: 'EMERGENCY LANDING'
};

export function flightStateLabel(flight: Pick<FlightTelemetry, 'state' | 'operator_task'>): string {
  if (flight.state === 'flying' && flight.operator_task === 'explore_region') return 'EXPLORING REGION';
  return LABELS[flight.state] ?? String(flight.state).toUpperCase();
}

export function formatDuration(seconds: number | null | undefined): string {
  if (seconds === null || seconds === undefined || !Number.isFinite(seconds)) return '—';
  const total = Math.max(0, Math.round(seconds));
  return `${Math.floor(total / 60)}:${String(total % 60).padStart(2, '0')}`;
}

export function heightLabel(height: number | null | undefined): string | null {
  return height === null || height === undefined || !Number.isFinite(height)
    ? null
    : `${height.toFixed(1)} m`;
}

export type MarginTone = 'ok' | 'warn' | 'danger';

/** Red once the flight left no longer covers the trip home, amber as it nears it. */
export function marginTone(flight: Pick<FlightTelemetry, 'margin_s' | 'margin_warning'>): MarginTone {
  if (flight.margin_s !== null && flight.margin_s <= 0) return 'danger';
  return flight.margin_warning ? 'warn' : 'ok';
}

export interface FlightControl {
  enabled: boolean;
  title: string;
}

type FlightRobot = { online: boolean; flight?: FlightTelemetry | null };

export function takeoffControl(robot: FlightRobot): FlightControl {
  const flight = robot.flight;
  if (!robot.online || !flight) return { enabled: false, title: 'Drone offline' };
  if (flight.state !== 'landed') return { enabled: false, title: 'Already flying' };
  if (flight.recharge_remaining_s !== null && flight.recharge_remaining_s > 0) {
    return {
      enabled: false,
      title: `Recharging: ${formatDuration(flight.recharge_remaining_s)} left`
    };
  }
  return { enabled: true, title: 'Arm and climb to the take-off height' };
}

export function landControl(robot: FlightRobot): FlightControl {
  const flight = robot.flight;
  if (!robot.online || !flight) return { enabled: false, title: 'Drone offline' };
  if (!['taking_off', 'flying', 'returning'].includes(flight.state)) {
    return { enabled: false, title: flight.state === 'landed' ? 'Already landed' : 'Already landing' };
  }
  return { enabled: true, title: 'Land here, on observed flat ground (or the nearest such spot)' };
}

export function rechargeLabel(flight: Pick<FlightTelemetry, 'recharge_remaining_s'>): string | null {
  const left = flight.recharge_remaining_s;
  return left !== null && left > 0 ? `Recharging ${formatDuration(left)}` : null;
}

/** Move up / Move down speed, m/s; the drone's adapter narrows it to its limits. */
export const DRONE_VERTICAL_MPS = 0.5;

export function verticalVelocity(rise: boolean, descend: boolean): number {
  if (rise === descend) return 0;
  return rise ? DRONE_VERTICAL_MPS : -DRONE_VERTICAL_MPS;
}
```

Append to `ui/src/lib/components/controls/shortcuts.ts`:

```ts
/**
 * Move up / Move down for a drone: R and F beside WASD, Page Up and Page Down
 * beside the arrows. Browser and OS combinations (Ctrl+R) are left alone.
 */
export function verticalKey(event: {
  key: string;
  code?: string;
  ctrlKey?: boolean;
  metaKey?: boolean;
  altKey?: boolean;
}): 'rise' | 'descend' | null {
  if (event.ctrlKey || event.metaKey || event.altKey) return null;
  const key = event.key.toLowerCase();
  if (key === 'r' || event.code === 'KeyR' || event.key === 'PageUp') return 'rise';
  if (key === 'f' || event.code === 'KeyF' || event.key === 'PageDown') return 'descend';
  return null;
}
```

Run: `cd ui && npm run test:fleet`
Expected: PASS.

- [ ] **Step 4: Actions**

In `ui/src/lib/api/connection.ts`, `actions`, replace `drive` with:

```ts
  /** `vertical` (m/s, up positive) is a drone's Move up / Move down; ground robots leave it out. */
  drive(robotId: string, linear: number, angular: number, vertical?: number) {
    if (!fleet.isEnabled(robotId)) return;
    const payload = vertical === undefined ? { linear, angular } : { linear, angular, vertical };
    sendAction({ type: 'drive', robot_id: robotId, payload });
  },
```

and after `bodyCommand` add:

```ts
  takeoff(robotId: string) {
    if (!fleet.isEnabled(robotId)) return;
    sendAction({ type: 'flight_command', robot_id: robotId, action: 'takeoff' });
  },
  land(robotId: string) {
    if (!fleet.isEnabled(robotId)) return;
    sendAction({ type: 'flight_command', robot_id: robotId, action: 'land' });
  },
  /** End a drone's "Explore here" task and send it back to scouting. */
  resumeScouting(robotId: string) {
    if (!fleet.isEnabled(robotId)) return;
    sendAction({ type: 'flight_command', robot_id: robotId, action: 'resume_scouting' });
  },
```

- [ ] **Step 5: The drone panel**

Create `ui/src/lib/components/fleet/DroneFlightPanel.svelte`:

```svelte
<script lang="ts">
  import { BatteryCharging, Plane, PlaneLanding, PlaneTakeoff, ScanSearch } from 'lucide-svelte';
  import { actions } from '$lib/api/connection';
  import type { RobotState } from '$lib/types/protocol';
  import {
    flightStateLabel,
    formatDuration,
    heightLabel,
    landControl,
    marginTone,
    rechargeLabel,
    takeoffControl
  } from './flightStatus';

  let { robot }: { robot: RobotState } = $props();

  const flight = $derived(robot.flight!);
  const takeoff = $derived(takeoffControl(robot));
  const land = $derived(landControl(robot));
  const tone = $derived(marginTone(flight));
  const recharge = $derived(rechargeLabel(flight));
  const height = $derived(heightLabel(flight.height_m));
  const button =
    'inline-flex h-6 items-center gap-1 rounded-full bg-surface-3 px-2 text-[9.5px] font-semibold text-fg-muted hover:bg-surface-4 disabled:opacity-40';
</script>

<div class="mt-1.5 flex flex-col gap-1 rounded-md bg-surface-2 px-2 py-1.5 text-[9.5px] tabular text-fg-muted">
  <div class="flex items-center justify-between gap-2">
    <span class="inline-flex items-center gap-1 font-semibold text-fg">
      <Plane class="h-3 w-3" />
      {flightStateLabel(flight)}{#if height}&nbsp;· {height}{/if}
    </span>
    <span
      class={tone === 'danger' ? 'font-semibold text-danger' : tone === 'warn' ? 'font-semibold text-warn' : ''}
      title="Battery; flight time left at cruise; time needed to get home and land, reserve included"
    >
      {flight.battery_pct.toFixed(0)}% · {formatDuration(flight.remaining_s)} left · home {formatDuration(flight.needed_home_s)}
    </span>
  </div>
  <div class="flex flex-wrap items-center gap-1.5">
    <button
      class={button}
      disabled={!takeoff.enabled}
      title={takeoff.title}
      onclick={(e) => {
        e.stopPropagation();
        actions.takeoff(robot.robot_id);
      }}
    ><PlaneTakeoff class="h-3 w-3" />Take off</button>
    <button
      class={button}
      disabled={!land.enabled}
      title={land.title}
      onclick={(e) => {
        e.stopPropagation();
        actions.land(robot.robot_id);
      }}
    ><PlaneLanding class="h-3 w-3" />Land</button>
    {#if flight.operator_task}
      <button
        class={button}
        title="End the operator task and go back to scouting with the fleet"
        onclick={(e) => {
          e.stopPropagation();
          actions.resumeScouting(robot.robot_id);
        }}
      ><ScanSearch class="h-3 w-3" />Resume scouting</button>
    {/if}
    {#if recharge}
      <span class="inline-flex items-center gap-1"><BatteryCharging class="h-3 w-3" />{recharge}</span>
    {/if}
    {#if flight.auto_relaunch}
      <span title="Takes off again by itself once recharged">auto relaunch</span>
    {/if}
  </div>
</div>
```

In `ui/src/lib/components/fleet/RobotCard.svelte`: add `Plane` to the `lucide-svelte` import and `import DroneFlightPanel from './DroneFlightPanel.svelte';`; before `{shortName}` inside the name `<span>` add `{#if robot.flight}<Plane class="mr-0.5 inline h-3 w-3" />{/if}`; and after the closing `</div>` of the `mt-1.5 flex items-center justify-between` row (just before `</Card>`) add:

```svelte
  {#if robot.flight}
    <DroneFlightPanel {robot} />
  {/if}
```

- [ ] **Step 6: Move up / Move down in the drive panel**

In `ui/src/lib/components/controls/DrivePanel.svelte`:

1. Imports: change the shortcuts import to `import { isGoalShortcut, isTypingTarget, verticalKey } from './shortcuts';`, add `ChevronsDown` and `ChevronsUp` to the `lucide-svelte` import, and add `import { verticalVelocity } from '../fleet/flightStatus';`.
2. After `const canDrive = $derived(...)` add:

```ts
  // Move up / Move down: only a drone flies (drone scout §5).
  const canFly = $derived(Boolean(activeId && fleet.can(activeId, 'flight')));

  type Vertical = 'rise' | 'descend';
  const VERTICALS: Vertical[] = ['rise', 'descend'];
  let verticalPointers = $state<Record<Vertical, number | null>>({ rise: null, descend: null });
  let verticalKeys = $state<Record<Vertical, boolean>>({ rise: false, descend: false });

  function verticalHeld(vertical: Vertical): boolean {
    return verticalPointers[vertical] !== null || verticalKeys[vertical];
  }

  function currentVertical(): number {
    return canFly ? verticalVelocity(verticalHeld('rise'), verticalHeld('descend')) : 0;
  }
```

3. Replace `labelFor` with:

```ts
  function labelFor(linear: number, angular: number, vertical = 0): string {
    const parts: string[] = [];
    if (linear > 0) parts.push('Forward');
    else if (linear < 0) parts.push('Reverse');
    if (angular > 0) parts.push('left');
    else if (angular < 0) parts.push('right');
    if (vertical > 0) parts.push('up');
    else if (vertical < 0) parts.push('down');
    const text = parts.join(' ');
    return text ? text[0].toUpperCase() + text.slice(1) : 'Ready';
  }
```

4. Replace `updateDrive` with:

```ts
  function updateDrive() {
    if (!activeId || !canDrive) return;
    const [linear, angular] = currentVector();
    const vertical = currentVertical();
    if (linear === 0 && angular === 0 && vertical === 0) {
      stopDrive();
      return;
    }
    navigation.cancelGoalMode();
    // A drone always carries its vertical speed, zero included; a ground robot never does.
    const flying = canFly;
    const send = () => {
      if (activeId) actions.drive(activeId, linear, angular, flying ? vertical : undefined);
    };
    send();
    driving = true;
    driveLabel = labelFor(linear, angular, vertical);
    stopTimer();
    driveTimer = window.setInterval(send, 120);
  }
```

5. Replace `resetKeys`, `releasePointer` and `resetPad` with:

```ts
  function resetKeys() {
    for (const direction of DIRECTIONS) keyDirs[direction] = false;
    for (const vertical of VERTICALS) verticalKeys[vertical] = false;
  }
```

```ts
  /** Release only what this pointer was holding; other fingers keep driving. */
  function releasePointer(pointerId: number): boolean {
    let released = false;
    for (const direction of DIRECTIONS) {
      if (padPointers[direction] === pointerId) {
        padPointers[direction] = null;
        released = true;
      }
    }
    for (const vertical of VERTICALS) {
      if (verticalPointers[vertical] === pointerId) {
        verticalPointers[vertical] = null;
        released = true;
      }
    }
    return released;
  }

  function resetPad() {
    for (const direction of DIRECTIONS) padPointers[direction] = null;
    for (const vertical of VERTICALS) verticalPointers[vertical] = null;
  }
```

6. After `pressArrow` add:

```ts
  function pressVertical(event: PointerEvent, vertical: Vertical) {
    if (!activeId || !canDrive || !canFly) return;
    event.preventDefault();
    verticalPointers[vertical] = event.pointerId;
    (event.currentTarget as HTMLButtonElement).setPointerCapture(event.pointerId);
    updateDrive();
  }
```

7. In the first `$effect` (the one reading `driveMode; canDrive;`), add `canFly;` after `canDrive;`.
8. In the keyboard `$effect`, in `down`, right after the `isGoalShortcut` block add:

```ts
      const vertical = canFly ? verticalKey(event) : null;
      if (vertical) {
        event.preventDefault();
        verticalKeys[vertical] = true;
        updateDrive();
        return;
      }
```

   and in `up`, right after `if (isTypingTarget(event.target)) return;` add:

```ts
      const vertical = verticalKey(event);
      if (vertical) {
        verticalKeys[vertical] = false;
        updateDrive();
        return;
      }
```

9. Replace `<span class="text-[9px] text-fg-dim">WASD / arrows</span>` with `<span class="text-[9px] text-fg-dim">{canFly ? 'WASD · R/F up, down' : 'WASD / arrows'}</span>`, and just before the Stop button (`aria-label="Stop robot"`) add:

```svelte
        {#if canFly}
          <!-- A drone's height: hold to climb or descend, release to hover. -->
          <div class="mt-1.5 grid grid-cols-2 gap-1.5">
            <button
              type="button"
              aria-label="Move up"
              title="Move up (R / Page Up)"
              aria-pressed={verticalHeld('rise')}
              disabled={!canDrive}
              class="arrow-key"
              class:arrow-held={verticalHeld('rise')}
              onpointerdown={(event) => pressVertical(event, 'rise')}
            >
              <ChevronsUp class="h-4 w-4" />
            </button>
            <button
              type="button"
              aria-label="Move down"
              title="Move down (F / Page Down)"
              aria-pressed={verticalHeld('descend')}
              disabled={!canDrive}
              class="arrow-key"
              class:arrow-held={verticalHeld('descend')}
              onpointerdown={(event) => pressVertical(event, 'descend')}
            >
              <ChevronsDown class="h-4 w-4" />
            </button>
          </div>
        {/if}
```

- [ ] **Step 7: Run the UI gates and commit**

```bash
cd ui && npm run check && npm test && npm run build && cd ..
git add ui/src/lib/types/protocol.ts ui/src/lib/components/fleet/flightStatus.ts \
  ui/src/lib/components/fleet/DroneFlightPanel.svelte ui/src/lib/components/fleet/RobotCard.svelte \
  ui/src/lib/api/connection.ts ui/tests/flightStatus.test.ts ui/package.json \
  ui/src/lib/components/controls/shortcuts.ts ui/tests/shortcuts.test.ts \
  ui/src/lib/components/controls/DrivePanel.svelte
git commit -m "Show a drone's flight, battery and home margin on its card, with take-off, land and Move up/down"
```

Expected: `svelte-check` reports 0 errors, every test passes, the build succeeds. Check in a browser against the SubT drone stack (the plan's Task 15 smoke setup): the panel reads well on light and dark themes, Take off is disabled while flying and Land while landed; with the drone selected and flying, the drive panel shows Move up / Move down, holding R (or the button) climbs it and releasing hovers it, and the badge reads "Up"; with a ground robot selected the buttons are absent and R/F do nothing; the WebSocket frames (devtools) carry `vertical` for the drone only.

---

### Task 22: UI: the drone at its height, 3D drone goals, take-off first, and "Explore here"

**Repo:** SwarmDeck `planning-refactor`.

**Files:**
- Create: `ui/src/lib/components/map3d/droneMarker.ts`, `ui/tests/droneMarker.test.ts`
- Modify: `ui/src/lib/components/map3d/robot3d.ts`, `ui/src/lib/components/map/mapRobot.ts`
- Modify: `ui/src/lib/components/fleet/flightStatus.ts`, `ui/tests/flightStatus.test.ts`
- Modify: `ui/src/lib/stores/navigation.svelte.ts`
- Modify: `ui/src/lib/components/map3d/liveReplicaFrame.ts` (`postLiveReplicaGoal`), `ui/src/lib/components/map2d/globalGoal.ts` (`postGlobalRasterGoal`), `ui/tests/globalGoal.test.ts`
- Modify: `ui/src/lib/components/map3d/Map3D.svelte`, `ui/src/lib/components/map2d/MapView.svelte` (`sendGoal`)
- Modify: `ui/src/lib/api/connection.ts` (`actions.offerTakeoff`)
- Modify: `ui/src/lib/components/fleet/DroneFlightPanel.svelte`
- Modify: `ui/package.json` (`test:map3d` runs the new test)

**Interfaces:**
- Consumes: Task 20's `explore_here` flag on the live goal endpoint; Task 21's types, `flightStatus.ts`, `DroneFlightPanel.svelte`, `actions.takeoff`; `MapRobot`, `Robot3DManager.update`; the `navigation` store and its goal mode; `fleet.get(id)`, `fleet.focus(id)`.
- Produces:
  - `droneMarker.ts`: `interface MarkerHeights { bodyZ: number; shadowBottom: number | null }`, `markerHeights(poseZ: number | undefined, groundZ: number, flying: boolean) -> MarkerHeights`.
  - `MapRobot.flight?: RobotState['flight']`; `Robot3DEntry.shadowLine: THREE.Line | null` (a line from the drone down to the ground under it).
  - `flightStatus.ts`: `droneGoalRefusal(robot) -> string | null`, `DRONE_GOAL_ABOVE_SURFACE_M = 1.0` (the server's camera-goal constant), `droneGoal(goal, robot)`.
  - `navigation`: `exploreHereRobot: string | null`, `armExploreHere(robotId)` (turns goal mode on), `clearExploreHere()`; leaving goal mode clears it.
  - `postLiveReplicaGoal(selection, robotId, order, goal, signal?, exploreIfUnknown = false, exploreHere = false)`, `postGlobalRasterGoal(robotId, scope, goal, fetchImpl?, exploreIfUnknown = false, exploreHere = false)`: `explore_here: true` is added to the request body only when set; `actions.offerTakeoff(robotId, reason)`.

"Explore here" reuses the goal click: the drone card's "Explore here" button arms goal mode for the drone, and the next goal click on the 2D or 3D map sends the usual goal request with `explore_here: true`. The drone flies to the point and explores its configured default region around it (Task 19), then scouts again. The point's height is the goal click's own: in 3D the clicked surface plus `DRONE_GOAL_ABOVE_SURFACE_M`, as for every drone goal; in 2D the drone's current height (`componentGoal`). There is no dialog and no drawn box.

- [ ] **Step 1: Write the failing tests**

Create `ui/tests/droneMarker.test.ts`:

```ts
import assert from 'node:assert/strict';
import test from 'node:test';

import { markerHeights } from '../src/lib/components/map3d/droneMarker.ts';

test('a ground robot stands on the ground', () => {
  assert.deepEqual(markerHeights(3.0, 0.5, false), { bodyZ: 0.5, shadowBottom: null });
});

test('a flying drone is drawn at its height with a line to the ground', () => {
  assert.deepEqual(markerHeights(2.2, 0.4, true), { bodyZ: 2.2, shadowBottom: 0.4 });
});

test('a landed drone needs no line, and a drone without height stands on the ground', () => {
  assert.deepEqual(markerHeights(0.5, 0.4, true), { bodyZ: 0.5, shadowBottom: null });
  assert.deepEqual(markerHeights(undefined, 0.4, true), { bodyZ: 0.4, shadowBottom: null });
});
```

In `ui/package.json`, append ` tests/droneMarker.test.ts` to the `test:map3d` list.

Append to `ui/tests/flightStatus.test.ts`:

```ts
import {
  DRONE_GOAL_ABOVE_SURFACE_M,
  droneGoal,
  droneGoalRefusal
} from '../src/lib/components/fleet/flightStatus.ts';

test('a goal for a landed drone asks for a take-off first', () => {
  assert.equal(droneGoalRefusal({ online: true, flight: flight() }), 'Landed: take off first');
  assert.equal(droneGoalRefusal({ online: true, flight: flight({ state: 'flying' }) }), null);
  assert.equal(droneGoalRefusal({ online: true }), null);
  assert.equal(droneGoalRefusal(undefined), null);
});

test('a drone goal flies above the clicked surface; other robots go to it', () => {
  const clicked = { x: 1, y: 2, z: -6, yaw: 0 };
  assert.deepEqual(droneGoal(clicked, { online: true, flight: flight({ state: 'flying' }) }), {
    x: 1,
    y: 2,
    z: -6 + DRONE_GOAL_ABOVE_SURFACE_M,
    yaw: 0
  });
  assert.deepEqual(droneGoal(clicked, { online: true }), clicked);
});
```

Append to `ui/tests/globalGoal.test.ts`:

```ts
test('an explore-here goal is the usual goal request with a flag', async () => {
  const calls: { url: string; body?: unknown }[] = [];
  const fetchImpl = (async (input: string | URL | Request, init?: RequestInit) => {
    const url = String(input);
    calls.push({ url, body: init?.body ? JSON.parse(String(init.body)) : undefined });
    const json = url.endsWith('/components')
      ? { active_session_id: 'mission-1' }
      : url.includes('/goal')
        ? { ok: true }
        : {
            session_id: 'mission-1',
            solution_order: [42, 0],
            robots: [
              {
                robot_id: 'robot_4',
                pose: { x: 0, y: 0, z: 1.3, yaw: 0 },
                T_component_navigation: [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]
              }
            ]
          };
    return new Response(JSON.stringify(json), { status: 200 });
  }) as typeof fetch;
  const original = globalThis.fetch;
  globalThis.fetch = fetchImpl;
  try {
    await postGlobalRasterGoal('robot_4', 'component:abc', { x: 3, y: 4 }, fetchImpl, false, true);
    await postGlobalRasterGoal('robot_4', 'component:abc', { x: 3, y: 4 }, fetchImpl, false);
  } finally {
    globalThis.fetch = original;
  }
  const posted = calls.filter((call) => call.url.endsWith('/goal')).map((call) => call.body as Record<string, unknown>);
  assert.equal(posted[0].explore_here, true);
  assert.equal((posted[0].goal as { z: number }).z, 1.3);
  assert.equal('explore_here' in posted[1], false);
});
```

Run: `cd ui && npm run test:fleet && npm run test:map3d`
Expected: FAIL (`droneMarker.ts` missing; `droneGoalRefusal` not exported; `explore_here` absent).

- [ ] **Step 2: The helpers and the goal requests**

Create `ui/src/lib/components/map3d/droneMarker.ts`:

```ts
export interface MarkerHeights {
  /** Height of the marker's base. */
  bodyZ: number;
  /** Ground height a line is drawn down to under a flying drone, or null. */
  shadowBottom: number | null;
}

/** Below this above the ground a drone is drawn without a line. */
const LINE_MIN_HEIGHT_M = 0.2;

/**
 * Where a robot's marker stands in 3D. A ground robot stands on the ground
 * under it; a drone is drawn at its own height, with a line down to the
 * ground so its height reads at a glance (drone scout design §5).
 */
export function markerHeights(poseZ: number | undefined, groundZ: number, flying: boolean): MarkerHeights {
  if (!flying || poseZ === undefined || !Number.isFinite(poseZ)) {
    return { bodyZ: groundZ, shadowBottom: null };
  }
  return { bodyZ: poseZ, shadowBottom: poseZ - groundZ > LINE_MIN_HEIGHT_M ? groundZ : null };
}
```

Append to `ui/src/lib/components/fleet/flightStatus.ts`:

```ts
/** Why a goal cannot be sent to this drone now; null for any other robot. */
export function droneGoalRefusal(robot: FlightRobot | undefined): string | null {
  const state = robot?.flight?.state;
  if (!state) return null;
  if (state === 'landed') return 'Landed: take off first';
  if (state === 'taking_off') return 'Taking off: send the goal once it flies';
  if (state === 'landing' || state === 'emergency_landing') return 'Landing';
  return null;
}

/**
 * A drone flies this far above the surface a 3D goal click lands on (a floor,
 * a pit's bottom, a ledge): the same height as the server gives a drone's
 * camera goals (teleop_routes.DRONE_GOAL_ABOVE_SURFACE_M).
 */
export const DRONE_GOAL_ABOVE_SURFACE_M = 1.0;

/** The goal click for this robot: a drone flies above the clicked surface. */
export function droneGoal<T extends { z: number }>(goal: T, robot: FlightRobot | undefined): T {
  return robot?.flight ? { ...goal, z: goal.z + DRONE_GOAL_ABOVE_SURFACE_M } : goal;
}
```

In `ui/src/lib/components/map3d/liveReplicaFrame.ts`, `postLiveReplicaGoal`: add a last parameter `exploreHere = false` and in the JSON body after `explore_if_unknown: exploreIfUnknown` add `...(exploreHere ? { explore_here: true } : {})` (ordinary goals keep their exact body). In `ui/src/lib/components/map2d/globalGoal.ts`, `postGlobalRasterGoal`: add the same last parameter `exploreHere = false` and pass it as the seventh argument of its `postLiveReplicaGoal(...)` call.

Run: `cd ui && npm run test:fleet && npm run test:map3d`
Expected: PASS.

- [ ] **Step 3: The marker**

In `ui/src/lib/components/map/mapRobot.ts`, `interface MapRobot`, add `flight?: RobotState['flight'];`.

In `ui/src/lib/components/map3d/robot3d.ts`: `import { markerHeights, type MarkerHeights } from './droneMarker';`; add `shadowLine: THREE.Line | null;` to `Robot3DEntry`; in `createRobot3D`'s returned object add `shadowLine: null`; in `update`, replace

```ts
      const groundZ = options.getGroundZ ? options.getGroundZ(robot.pose.x, robot.pose.y) : 0.0;
      entry.group.position.set(robot.pose.x, robot.pose.y, groundZ);
```

with

```ts
      const groundZ = options.getGroundZ ? options.getGroundZ(robot.pose.x, robot.pose.y) : 0.0;
      const heights = markerHeights(robot.pose.z, groundZ, Boolean(robot.flight));
      entry.group.position.set(robot.pose.x, robot.pose.y, heights.bodyZ);
      this.updateShadowLine(entry, heights);
```

and add the method (after `createRobot3D`):

```ts
  /** A drone's height, as a line down to the ground under it. */
  private updateShadowLine(entry: Robot3DEntry, heights: MarkerHeights) {
    if (heights.shadowBottom === null) {
      if (entry.shadowLine) entry.shadowLine.visible = false;
      return;
    }
    if (!entry.shadowLine) {
      const geometry = new THREE.BufferGeometry();
      geometry.setAttribute('position', new THREE.Float32BufferAttribute([0, 0, 0, 0, 0, 0], 3));
      const material = new THREE.LineDashedMaterial({
        color: new THREE.Color(fleet.colorOf(entry.id)),
        dashSize: 0.15,
        gapSize: 0.1,
        transparent: true,
        opacity: 0.8
      });
      entry.shadowLine = new THREE.Line(geometry, material);
      entry.group.add(entry.shadowLine);
    }
    const positions = entry.shadowLine.geometry.getAttribute('position') as THREE.BufferAttribute;
    positions.setZ(1, heights.shadowBottom - heights.bodyZ);
    positions.needsUpdate = true;
    entry.shadowLine.computeLineDistances();
    entry.shadowLine.visible = true;
  }
```

(`disposeEntry` already disposes every line in the group.)

- [ ] **Step 4: The navigation store and the goal paths**

In `ui/src/lib/stores/navigation.svelte.ts`: add to `state` `exploreHereRobot: null as string | null`; add to `navigation`:

```ts
  /** The drone whose next goal click is an "Explore here", or null. */
  get exploreHereRobot() {
    return state.exploreHereRobot;
  },
  armExploreHere(robotId: string) {
    state.exploreHereRobot = robotId;
    state.goalMode = true;
  },
  clearExploreHere() {
    state.exploreHereRobot = null;
  },
```

in `toggleGoalMode()` add `if (!state.goalMode) state.exploreHereRobot = null;` after the toggle, and in `cancelGoalMode()` add `state.exploreHereRobot = null;`.

In `ui/src/lib/api/connection.ts`, `actions`, after `resumeScouting` add:

```ts
  /** A goal was refused because the drone is on the ground: offer to launch it. */
  offerTakeoff(robotId: string, reason: string) {
    if (!fleet.isEnabled(robotId) || typeof window === 'undefined') return;
    if (window.confirm(`${robotDisplayName(robotId)}: ${reason}. Take off now? Send the goal again once it flies.`)) {
      this.takeoff(robotId);
    }
  },
```

(import `robotDisplayName` from `'$lib/robotDisplayName'` if `connection.ts` does not already).

In `ui/src/lib/components/map3d/Map3D.svelte`, import `{ droneGoal, droneGoalRefusal } from '../fleet/flightStatus'` and `{ actions } from '$lib/api/connection'` (if not imported), and replace the `sendGoal:` entry with:

```ts
    sendGoal: (live, id, goal) => {
      const robot = fleet.get(id);
      const refusal = droneGoalRefusal(robot);
      if (refusal) {
        actions.offerTakeoff(id, refusal);
        return Promise.reject(new Error(refusal));
      }
      const exploreHere = navigation.exploreHereRobot === id;
      if (exploreHere) navigation.clearExploreHere();
      return postLiveReplicaGoal(
        live.selection,
        id,
        live.solutionOrder ?? null,
        droneGoal(goal, robot),
        undefined,
        navigation.exploreIfUnknown,
        exploreHere
      );
    },
```

In `ui/src/lib/components/map2d/MapView.svelte`, import `{ droneGoalRefusal } from '../fleet/flightStatus'` and `{ actions } from '$lib/api/connection'` (if not imported), and replace the `sendGoal:` entry with:

```ts
    sendGoal: (id, scope, world) => {
      const refusal = droneGoalRefusal(fleet.get(id));
      if (refusal) {
        actions.offerTakeoff(id, refusal);
        return Promise.reject(new Error(refusal));
      }
      const exploreHere = navigation.exploreHereRobot === id;
      if (exploreHere) navigation.clearExploreHere();
      // A 2D click has no surface height: a drone flies level to it.
      return postGlobalRasterGoal(id, scope, world, fetch, navigation.exploreIfUnknown, exploreHere);
    },
```

- [ ] **Step 5: "Explore here" in the drone panel**

In `ui/src/lib/components/fleet/DroneFlightPanel.svelte`: add `import { navigation } from '$lib/stores/navigation.svelte';`, `import { fleet } from '$lib/stores/fleet.svelte';` and `Crosshair` to the `lucide-svelte` import; in the script add:

```ts
  const canExploreHere = $derived(robot.online && flight.state === 'flying' && !flight.operator_task);
  const armed = $derived(navigation.goalMode && navigation.exploreHereRobot === robot.robot_id);
```

and at the end of the second row (after the auto-relaunch span, before the row's closing `</div>`) add:

```svelte
    <button
      class={button}
      disabled={!canExploreHere && !armed}
      title="Click a point on the map: the drone flies there and explores around it, then scouts again"
      onclick={(e) => {
        e.stopPropagation();
        if (armed) {
          navigation.cancelGoalMode();
          return;
        }
        fleet.focus(robot.robot_id);
        navigation.armExploreHere(robot.robot_id);
      }}
    ><Crosshair class="h-3 w-3" />{armed ? 'Click a point on the map' : 'Explore here'}</button>
```

- [ ] **Step 6: Run the UI gates and commit**

```bash
cd ui && npm run check && npm test && npm run build && cd ..
git add ui/src/lib/components/map3d/droneMarker.ts ui/tests/droneMarker.test.ts \
  ui/src/lib/components/map3d/robot3d.ts ui/src/lib/components/map/mapRobot.ts \
  ui/src/lib/components/fleet/flightStatus.ts ui/tests/flightStatus.test.ts \
  ui/src/lib/stores/navigation.svelte.ts ui/src/lib/components/map3d/liveReplicaFrame.ts \
  ui/src/lib/components/map2d/globalGoal.ts ui/tests/globalGoal.test.ts \
  ui/src/lib/components/map3d/Map3D.svelte ui/src/lib/components/map2d/MapView.svelte \
  ui/src/lib/api/connection.ts ui/src/lib/components/fleet/DroneFlightPanel.svelte ui/package.json
git commit -m "Draw the drone at its height, fly 3D drone goals, and send it to explore where the operator clicks"
```

Expected: 0 `svelte-check` errors, every test passes, the build succeeds. Browser check against the SubT drone stack: the drone floats at its height with a dashed line to the ground in 3D (and its 3D planned path follows the EGO waypoints' heights), 2D/3D switching still works, a goal clicked for a landed drone offers a take-off, and "Explore here" followed by one map click sends the drone there; its card then reads EXPLORING REGION with "Resume scouting".

---

## Phase G — Delivery step 6: the live SubT run

### Task 23: Four ground robots and the drone in SubT

**Repo:** SwarmDeck `planning-refactor`.

**Files:**
- Create: `configs/5robot_subt_drone.yaml`
- Modify: `deploy/compose/docker-compose.yml` (`peer4`)
- Modify: `deploy/simulation_launch.py` (`MAX_SIMULATION_PEERS = 5`, alias `subt_drone`), `server/tests/test_sim_up.py`
- Create: `scripts/drone_run_report.py`, `tests/deployment/test_drone_run_report.py`
- Modify: `docs/operations/drone-scout.md`, `docs/operations/acceptance-log.md`

**Interfaces:**
- Consumes: everything before; the GUI socket `ws://<host>:8080/ws` (`robot_state`, `start_explore`, `flight_command`), `robot_state.flight`, `robot_state.peer_slam.by_peer`, `robot_state.pose`, `robot_state.home_pose`.
- Produces: scenario alias `subt_drone`; `drone_run_report.py` with `load_records(path) -> list[dict]`, `farthest_from_start(records, robot_id) -> float`, `landings(records, robot_id) -> list[dict]`, `relaunched_after_recharge(records, robot_id) -> bool`, `collision_alerts(records, robot_id) -> int`, `merged_with(records, robot_id) -> set[str]`, `run_report(records, drone, ground, reserve_s) -> dict`, `report_failures(report) -> list[str]`, `record(url, path, duration_s, drone)` (async), `main()`.

- [ ] **Step 1: Write the failing report tests**

Create `tests/deployment/test_drone_run_report.py`:

```python
"""The live SubT run's success criteria, from recorded robot_state."""

import importlib.util
import json
from pathlib import Path

PATH = Path(__file__).parents[2] / "scripts/drone_run_report.py"
spec = importlib.util.spec_from_file_location("drone_run_report", PATH)
report = importlib.util.module_from_spec(spec)
spec.loader.exec_module(report)


def state(t, robot, x, flight=None, by_peer=None):
    return {
        "t": t,
        "robot_id": robot,
        "pose": {"x": x, "y": 0.0, "z": 1.3 if flight else 0.2, "yaw": 0.0},
        "flight": flight,
        "peer_slam": {"by_peer": by_peer or {}},
    }


def flight(state_name, remaining=900.0, recharge=None, alerts=()):
    return {
        "state": state_name,
        "remaining_s": remaining,
        "recharge_remaining_s": recharge,
        "alerts": [{"code": code, "level": "warn", "message": code} for code in alerts],
    }


def good_run():
    return [
        state(0, "robot_0", 0.0),
        state(0, "robot_4", 0.0, flight("landed")),
        state(10, "robot_4", 0.0, flight("taking_off")),
        state(20, "robot_4", 60.0, flight("flying"), by_peer={"robot_0": 3}),
        state(20, "robot_0", 25.0),
        state(700, "robot_4", 10.0, flight("returning", 300.0, alerts=["low_battery_return"])),
        state(760, "robot_4", 0.0, flight("landing", 180.0, alerts=["low_battery_return"])),
        state(770, "robot_4", 0.0, flight("landed", 170.0, recharge=300.0)),
        state(1070, "robot_4", 0.0, flight("landed", 1043.0, recharge=0.0)),
        state(1072, "robot_4", 0.0, flight("taking_off", 1040.0)),
    ]


def test_a_good_run_meets_every_criterion():
    result = report.run_report(good_run(), "robot_4", ["robot_0"], reserve_s=120.0)
    assert result["drone_farthest_m"] == 60.0
    assert result["ground_farthest_m"] == 25.0
    assert result["merged_with"] == ["robot_0"]
    assert result["automatic_landings"][0]["remaining_s"] == 170.0
    assert result["relaunched"] is True
    assert result["collisions"] == 0
    assert report.report_failures(result) == []


def test_each_failed_criterion_is_named():
    run = good_run()
    run[3]["pose"]["x"] = 10.0  # never ahead of robot_0
    run[3]["peer_slam"]["by_peer"] = {}  # never merged
    run[7]["flight"]["remaining_s"] = 90.0  # landed inside the reserve
    run[9]["flight"]["state"] = "landed"  # never relaunched
    run[4]["flight"] = None
    run.append(state(900, "robot_4", 5.0, flight("flying", alerts=["collision"])))
    failures = " ".join(
        report.report_failures(
            report.run_report(run, "robot_4", ["robot_0"], reserve_s=120.0)
        )
    )
    for words in ("ahead", "merge", "reserve", "relaunch", "collision"):
        assert words in failures, words


def test_records_load_from_jsonl(tmp_path):
    path = tmp_path / "run.jsonl"
    path.write_text("\n".join(json.dumps(r) for r in good_run()) + "\n")
    assert len(report.load_records(path)) == len(good_run())
```

Run: `server/.venv/bin/python -m pytest tests/deployment/test_drone_run_report.py -q`
Expected: FAIL (`FileNotFoundError` for the script).

- [ ] **Step 2: Write the report script**

Create `scripts/drone_run_report.py`:

```python
#!/usr/bin/env python3
"""Record a live drone scout run and judge it against the success criteria.

Drone scout design §1: on the SubT simulation with 4 ground robots + 1 drone,
the drone explores ahead of the ground robots and its map merges with
theirs; it returns home and lands automatically with at least the reserve
left, recharges and relaunches; no collisions.

    # record 45 min from the dashboard server, launching the drone first
    python3 scripts/drone_run_report.py record --url ws://localhost:8080/ws \
        --out sessions/drone-run.jsonl --duration 2700 --drone robot_4
    # judge it
    python3 scripts/drone_run_report.py judge sessions/drone-run.jsonl \
        --drone robot_4 --ground robot_0 robot_1 robot_2 robot_3

Tracking error at 3 and 5 m/s and EGO's rates are measured by
swarmdeck_sim/nodes/drone_flight_check.py (docs/operations/drone-scout.md).
"""

from __future__ import annotations

import argparse
import asyncio
import json
import math
import sys
import time
from pathlib import Path


def load_records(path) -> list[dict]:
    return [
        json.loads(line)
        for line in Path(path).read_text().splitlines()
        if line.strip()
    ]


def _of(records, robot_id):
    return [r for r in records if r.get("robot_id") == robot_id]


def farthest_from_start(records, robot_id) -> float:
    """Farthest horizontal distance from where the robot's pose frame starts."""
    best = 0.0
    for r in _of(records, robot_id):
        pose = r.get("pose") or {}
        try:
            best = max(best, math.hypot(float(pose["x"]), float(pose["y"])))
        except (KeyError, TypeError, ValueError):
            continue
    return best


def _states(records, robot_id):
    return [
        (r["t"], r["flight"])
        for r in _of(records, robot_id)
        if isinstance(r.get("flight"), dict)
    ]


def landings(records, robot_id) -> list[dict]:
    """Each touchdown (-> landed), whether it followed a low-battery return,
    and the flight time left at it."""
    out = []
    previous = None
    returning = False
    for t, flight in _states(records, robot_id):
        codes = {a.get("code") for a in flight.get("alerts") or []}
        if flight["state"] == "returning" or "low_battery_return" in codes:
            returning = True
        if flight["state"] == "landed" and previous not in (None, "landed"):
            out.append(
                {"t": t, "automatic": returning, "remaining_s": flight["remaining_s"]}
            )
            returning = False
        previous = flight["state"]
    return out


def relaunched_after_recharge(records, robot_id) -> bool:
    recharging = False
    for _t, flight in _states(records, robot_id):
        if flight["state"] == "landed" and (flight.get("recharge_remaining_s") or 0) > 0:
            recharging = True
        if recharging and flight["state"] == "taking_off":
            return True
    return False


def collision_alerts(records, robot_id) -> int:
    count = 0
    active = False
    for _t, flight in _states(records, robot_id):
        now = any(a.get("code") == "collision" for a in flight.get("alerts") or [])
        count += int(now and not active)
        active = now
    return count


def merged_with(records, robot_id) -> set[str]:
    peers = set()
    for r in _of(records, robot_id):
        by_peer = (r.get("peer_slam") or {}).get("by_peer") or {}
        peers |= {peer for peer, count in by_peer.items() if count}
    return peers


def run_report(records, drone, ground, reserve_s) -> dict:
    ground_far = max((farthest_from_start(records, g) for g in ground), default=0.0)
    automatic = [l for l in landings(records, drone) if l["automatic"]]
    return {
        "drone_farthest_m": farthest_from_start(records, drone),
        "ground_farthest_m": ground_far,
        "merged_with": sorted(merged_with(records, drone) & set(ground)),
        "automatic_landings": automatic,
        "reserve_s": reserve_s,
        "relaunched": relaunched_after_recharge(records, drone),
        "collisions": collision_alerts(records, drone),
    }


def report_failures(report) -> list[str]:
    failures = []
    if not report["drone_farthest_m"] > report["ground_farthest_m"]:
        failures.append("the drone did not explore ahead of the ground robots")
    if not report["merged_with"]:
        failures.append("the drone's map did not merge with a ground robot's")
    landed = report["automatic_landings"]
    if not landed:
        failures.append("no automatic return and landing")
    elif any(l["remaining_s"] < report["reserve_s"] for l in landed):
        failures.append("an automatic landing used the reserve")
    if not report["relaunched"]:
        failures.append("no relaunch after recharging")
    if report["collisions"]:
        failures.append(f"{report['collisions']} collision(s)")
    return failures


async def record(url, path, duration_s, drone) -> None:
    """Record every robot_state; launch the drone and start it exploring."""
    import websockets

    out = Path(path)
    out.parent.mkdir(parents=True, exist_ok=True)
    start = time.monotonic()
    launched = exploring = False
    async with websockets.connect(url, max_size=None) as ws:
        with out.open("w") as sink:
            while time.monotonic() - start < duration_s:
                try:
                    raw = await asyncio.wait_for(ws.recv(), timeout=1.0)
                except asyncio.TimeoutError:
                    continue
                msg = json.loads(raw)
                robots = (
                    msg.get("robots", []) if msg.get("type") == "fleet_change" else [msg]
                )
                for robot in robots:
                    if robot.get("type", "robot_state") != "robot_state":
                        continue
                    t = round(time.monotonic() - start, 2)
                    sink.write(json.dumps({"t": t, **robot}) + "\n")
                    if robot.get("robot_id") != drone:
                        continue
                    flight = robot.get("flight") or {}
                    if not launched and flight.get("state") == "landed":
                        await ws.send(
                            json.dumps(
                                {
                                    "type": "flight_command",
                                    "robot_id": drone,
                                    "action": "takeoff",
                                }
                            )
                        )
                        launched = True
                    if launched and not exploring and flight.get("state") == "flying":
                        await ws.send(
                            json.dumps({"type": "start_explore", "robot_id": drone})
                        )
                        exploring = True


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="command", required=True)
    rec = sub.add_parser("record")
    rec.add_argument("--url", default="ws://localhost:8080/ws")
    rec.add_argument("--out", required=True)
    rec.add_argument("--duration", type=float, default=2700.0)
    rec.add_argument("--drone", default="robot_4")
    judge = sub.add_parser("judge")
    judge.add_argument("path")
    judge.add_argument("--drone", default="robot_4")
    judge.add_argument("--ground", nargs="+", default=["robot_0", "robot_1", "robot_2", "robot_3"])
    judge.add_argument("--reserve-s", type=float, default=120.0)
    args = ap.parse_args(argv)
    if args.command == "record":
        asyncio.run(record(args.url, args.out, args.duration, args.drone))
        return 0
    result = run_report(load_records(args.path), args.drone, args.ground, args.reserve_s)
    result["failures"] = report_failures(result)
    print(json.dumps(result, indent=2))
    return 2 if result["failures"] else 0


if __name__ == "__main__":
    sys.exit(main())
```

Run: `server/.venv/bin/python -m pytest tests/deployment/test_drone_run_report.py -q`
Expected: 3 passed.

- [ ] **Step 3: The five-robot scenario**

Create `configs/5robot_subt_drone.yaml`:

```yaml
# SwarmDeck session config: the SubT Finals fleet (two Bunkers, a Scout Mini,
# a Spot) and the drone scout (docs/superpowers/specs/2026-09-25-drone-scout-design.md).
# The drone stands behind the ground robots in the hangar, on its pad, facing
# the tunnel.
name: 5robot_subt_drone
seed: 20260801
world: subt_finals

fleet:
  departure: {clearance_m: 5.0, timeout_s: 30.0}
  robot_count: 5
  robot_prefix: robot_
  robot_type: bunker
  robot_types:
    robot_2: scout_mini
    robot_3: spot
    robot_4: drone
  floodlight: true
  odometry: fast_livo2
  # The drone has no wheels for Fast-LIVO2's wheel channel.
  odometry_types:
    robot_4: drift
  lidar:
    profile: os1_32
  drone:
    battery:
      auto_relaunch: true
      recharge_s: 300

map:
  start_poses:
    robot_0: {x: -14.5, y: 1.0, z: 0.15, yaw: 0.0}
    robot_1: {x: -14.5, y: -1.0, z: 0.15, yaw: 0.0}
    robot_2: {x: -16.5, y: 1.0, z: 0.15, yaw: 0.0}
    robot_3: {x: -16.5, y: -1.0, z: 0.15, yaw: 0.0}
    robot_4: {x: -18.5, y: 0.0, z: 0.05, yaw: 0.0}

alerts:
  unattended_threshold_s: 45
  nav_failure: true
  adapter_disconnect: true

video:
  width: 640
  height: 480
  fps: 15

recording:
  enabled: true
  output_dir: sessions
```

In `deploy/compose/docker-compose.yml`, after `peer3:` add:

```yaml
  peer4:
    <<: *peer0
    environment:
      <<: *peer-env
      SWARMDECK_PEER_INDEX: "4"
```

In `deploy/simulation_launch.py`, set `MAX_SIMULATION_PEERS = 5` and add `"subt_drone": "configs/5robot_subt_drone.yaml",` to `ALIASES`. In `server/tests/test_sim_up.py`, change `test_custom_scenario_rejects_more_than_four_peers` to write `robot_count: 6` and expect `match="at most 5 peers"` (rename it `test_custom_scenario_rejects_more_than_five_peers`), and add:

```python
def test_the_drone_scenario_starts_five_peers_and_the_drone():
    spec = launch.build_spec(arguments("--scenario", "subt_drone"), "test")
    assert spec["robot_platforms"]["robot_4"] == "drone"
    assert {"peer4", "drone"}.issubset(spec["services"])
```

Run: `server/.venv/bin/pytest server/tests/test_sim_up.py -q && server/.venv/bin/pytest swarmdeck_ros/src/swarmdeck_sim/test -q`
Expected: PASS (the new scenario also renders through `make_argos_session`).

- [ ] **Step 4: Commit the tooling**

```bash
black scripts/drone_run_report.py tests/deployment/test_drone_run_report.py server/tests/test_sim_up.py
black --check --diff .
git add configs/5robot_subt_drone.yaml deploy/compose/docker-compose.yml deploy/simulation_launch.py \
  server/tests/test_sim_up.py scripts/drone_run_report.py tests/deployment/test_drone_run_report.py
git commit -m "Add the four-robot plus drone SubT scenario and its run report"
git push tuf planning-refactor
```

- [ ] **Step 5: The live run on tuf**

```bash
ssh tuf 'cd ~/swarmdeck-ws/swarmdeck && ./scripts/sim-up --down; SWARMDECK_DRONE_SPEED_MPS=3 ./scripts/sim-up --scenario subt_drone --render gpu --explore 2700'
```

Wait until all five robots are online on the dashboard and the drone reports `landed`; check the real-time factor (`/clock` at 10 Hz, see Task 8) and note it. Then, on tuf:

```bash
ssh tuf 'cd ~/swarmdeck-ws/swarmdeck && server/.venv/bin/python scripts/drone_run_report.py record --url ws://localhost:8080/ws --out sessions/drone-run-3mps.jsonl --duration 2700 --drone robot_4' &
sleep 600
ssh tuf "docker exec swarmdeck-drone-1 bash -lc 'source /opt/ros/jazzy/setup.bash && source /opt/ego/install/setup.bash && timeout 60 ros2 topic hz /robot_4/flight/position_cmd | tail -n 4; timeout 60 ros2 topic hz /robot_4/ego/planning/bspline | tail -n 4'"
wait
ssh tuf 'cd ~/swarmdeck-ws/swarmdeck && server/.venv/bin/python scripts/drone_run_report.py judge sessions/drone-run-3mps.jsonl --drone robot_4'
```

Expected: the judge exits 0: the drone's farthest distance exceeds every ground robot's, its map merged with at least one ground robot (`merged_with` non-empty), at least one automatic return and landing with `remaining_s` ≥ 120, a relaunch after the 300 s recharge, and no collision; `position_cmd` near 100 Hz and a replan rate of at least 0.5 Hz while exploring.

Repeat once with `SWARMDECK_DRONE_SPEED_MPS=5` (output `sessions/drone-run-5mps.jsonl`). A failed criterion is a defect to investigate (superpowers:systematic-debugging), not a threshold to relax; report it to the supervisor with the judge's JSON if it cannot be fixed within the plan's scope.

- [ ] **Step 6: Operator-directed exploration in the lower level**

With the 3 m/s stack still up (or brought up again the same way), the drone flying and scouting, in the dashboard:

1. On the 3D map, with the drone selected and Set goal armed, click the floor of the SubT lower level reached by the ramp descent (about z = −3.9 m, see `deploy/patches/argos/README.md`), with "Explore if unknown" on. Expected: the goal is 1 m above the clicked floor (`DRONE_GOAL_ABOVE_SURFACE_M`), below the hangar floor; EGO flies it, and the drone reaches it (`nav_status` `succeeded`) with no collision alert.
2. Press "Explore here" on the drone's card and click a point on the lower level. Expected: the drone flies there and the card reads EXPLORING REGION; MGG logs "left the fleet; claims released" for the drone and the ground robots' next award no longer lists the drone (`docker logs swarmdeck-mgg-1 | grep -E "left the fleet|fleet award"`); the drone explores inside its default box around the point only (`explore_half_extent_m` 5, `explore_below_m` 10, `explore_above_m` 2); when the box is exhausted it rejoins (`rejoined the fleet`), bids again at the next auction and scouts.
3. Select the drone, hold Move down (F) for two seconds, then Move up (R): it descends, then climbs (the UI asks 0.5 m/s; the adapter caps descent at 0.4 m/s), and hovers on release; hold Move down over the lower level's floor and check it stops about 0.5 m above it.
4. Land it with Land on the lower level, then Take off, and check the landing refused or relocated if the ground under it was never observed.

Record each outcome (pass/fail with the observed messages) as rows in `docs/operations/drone-scout.md`.

- [ ] **Step 7: Record and commit**

In `docs/operations/drone-scout.md` add a "Live SubT run" section: the `sim-up` and `drone_run_report.py` commands above, and one row per run (date, SwarmDeck commit, `ARGOS_REF`, `EGO_REV`, `MGG_REV`, speed, real-time factor, the judge's numbers, the two `topic hz` rates). In `docs/operations/acceptance-log.md` add a row at the top of the table in its column format: date; the revisions; "tuf SubT Finals, 4 ground + drone, missions <ids>"; the results of both runs; and what they do not establish (real hardware, multi-drone behaviour, sustained runs beyond 45 min). Then:

```bash
git add docs/operations/drone-scout.md docs/operations/acceptance-log.md
git commit -m "Record the live SubT run with four ground robots and the drone scout"
```

