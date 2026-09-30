# Drone scout: design

Status: design, awaiting operator review. Date: 2026-09-25.
Scope: SwarmDeck (simulation profile, adapter, UI), MGGPlanner `ros2` (aerial hooks), and a pinned
fork of EGO-Planner-Swarm (`ros2_version`). This document is the integration spec; MGG changes are
also referenced from MGG's tour-exploration design.

## 1. Goal

Add a drone to the simulated fleet as a **fast scout for the team**: it explores ahead of the ground
robots at 3–5 m/s, its map merges with theirs so they get frontiers and routes, and it is limited by a
simulated 20-minute battery. It has two special actions, **Takeoff** and **Land**. The drone stack must
stay usable on real hardware without simulating PX4.

Decisions taken with the operator:

- Role: mainly a fast autonomous scout. Secondarily, the operator can send it to explore places the
  ground robots cannot reach — pits, shafts, drops, high ledges (§3.5).
- Sensing: the same stack as the ground robots (lidar, drift odometry + IMU, RGB-D camera), running the
  same MOLA mapping and C-SLAM peer.
- Low battery: automatic return home and landing, keeping a reserve for the flight home.
- After landing at home: simulated recharge/battery swap, then relaunch.
- Flight: MGG (aerial mode) decides where to go; **EGO-Planner-Swarm** flies there; a thin setpoint
  bridge drives the ARGoS drone. Rejected: a new SwarmDeck flight controller (more to build and
  validate), Nav2 at a fixed altitude (no vertical exploration), simulated PX4 (heavy, not needed).
- EGO-Planner's grid map becomes a rolling map that moves with the drone (see §3.3).
- DDS: measure FastDDS on Jazzy first; switch EGO-Planner's nodes to CycloneDDS only if the lag its
  README reports is still present.

Success means, on the SubT simulation with 4 ground robots + 1 drone:

- the drone explores ahead of the ground robots and its map merges with theirs;
- it returns home and lands automatically with at least the configured reserve left, recharges, and
  relaunches;
- no collisions;
- position tracking error stays small at 3 and 5 m/s (reported), and planning and trajectory rates stay
  healthy.

## 2. Platform (ARGoS and the SwarmDeck simulation)

- New `drone` profile in `ROBOT_PROFILES` (`swarmdeck_ros/src/swarmdeck_sim/scenario/spawn_fleet.py`),
  selectable per robot (`fleet.robot_types: {robot_4: drone}`).
- Body: the IRIDIA `drone` entity from the ARGoS fork (`src/plugins/robots/drone`), under the fork's
  Jolt physics (`jolt_drone_model.cpp`; tests `src/testing/jolt/drone_fly`, `drone_imu`,
  `drone_odometry`). Collisions with the SubT mesh must work (a crash is a crash); verify first.
- Flight system: the drone's `drone_flight_system` actuator (`SetTargetPosition`, `SetTargetYawAngle`,
  `Arm`, `SetOffboardMode`) — the same shape as PX4 offboard.
- Sensors: the generic `photorealistic_lidar` with a drone profile (wide vertical field of view, e.g.
  ±45°, fewer channels, 10 Hz, mounted under the body); the fork's drift-injected odometry and IMU
  (start-relative, same noise model as the ground robots); a front RGB-D camera.
- Limits (profile parameters): cruise 3 m/s, maximum 5 m/s, acceleration and yaw-rate limits;
  a preferred height band above the ground (e.g. 0.8–2.5 m, per mission).
- Battery (simulation): 20 minutes of flight; drain = hover rate + a term for speed and climb; no drain
  when landed and disarmed. Recharge at home after `battery.recharge_s` (default 300 s; 0 = instant
  swap).
- Home: a pad at the drone's surveyed start pose.

## 3. Flight chain

### 3.1 MGG (where to go)
- The drone runs MGG in aerial mode (`RobotType::kAerial`): 3D exploration paths on its MOLA map,
  navigate goals, Return Home. Ground-only checks (terrain, turn room, departures, unobserved ground)
  do not apply.
- It takes part in the tour and auction (MGG tour-exploration design) with its own speed, and its tour
  costs are capped by battery reach (§4.3).

### 3.2 Drone adapter (the hand-off)
- Receives MGG's paths through the same external-execution loop as the ground robots (PCI), but hands
  them to EGO-Planner instead of Nav2: the path's waypoints as a sequence of EGO goals, spaced so EGO
  can smooth between them, ending at the path's final pose. With the 8 m vertical rolling window,
  consecutive EGO goals must lie within 3.5 m of the drone's current height; subdivide climbs and
  descents before hand-off. As the window's edges fall on 0.1 m voxel boundaries, this leaves
  0.4–0.5 m of vertical margin above and 0.5–0.6 m below.
- Same progress and failure conventions as the ground robots (goal reached, no progress, stuck,
  trajectory failed). When the drone reaches the end, the adapter requests the next plan.
- EGO failing to find a trajectory is reported as a controller failure; MGG replans.

### 3.3 EGO-Planner-Swarm (flying there)
- Our pinned fork of `ros2_version`, built on Jazzy with PCL, planner packages only (not its simulator).
- Inputs: odometry and the lidar point cloud, in `drone/odom` (the frame MGG plans in); goal waypoints.
  Output: `traj_server` → `quadrotor_msgs/PositionCommand` at about 100 Hz.
- Obstacle avoidance with a safety margin; speed and acceleration limits; drone-to-drone trajectory
  exchange on their own topics.
- **Rolling map.** Upstream `plan_env/src/grid_map.cpp` allocates dense arrays for the whole
  `map_size` box (about 15 bytes per cell, fixed origin) and only clears outside a local window —
  roughly 9 GB for SubT at 0.1 m. The fork replaces it with a ring buffer centred on the drone (e.g.
  24 × 24 × 8 m at 0.1 m ≈ 4.6 M cells ≈ 70 MB, independent of the mission area): indices modulo the
  window, re-centring as the drone moves, cells leaving the window cleared, bounds checks against the
  window. Log-odds stored as `float`; only lidar **hits** inside the window are fused.
  Task 10 review amendment: returns outside the window still carve free-space misses up to the
  nearer of the window edge and the maximum ray length, instead of dropping the entire ray.
- Packaging: its own drone container; FastDDS by default; CycloneDDS for its nodes only if the
  measured lag requires it.
- License: EGO-Planner-Swarm is GPL-3.0. It runs as separate ROS nodes communicating over topics; the
  operator is aware.

### 3.4 Setpoint bridge (sim vs hardware)
- Simulation: a small node converts `PositionCommand` to the ARGoS drone's `SetTargetPosition` and
  `SetTargetYawAngle` through the ARGoS bridge. Tracking at 3–5 m/s is measured; if the error is too
  large the bridge leads the target along the command's velocity.
- Setpoints stop arriving: hold the last position (hover) and alert after a timeout.
- Hardware (interface only; built when drone hardware exists): the same `PositionCommand` to PX4
  offboard through MAVROS.

### 3.5 Operator-directed exploration (pits, shafts, drops)
- Secondary role, on operator command; scouting remains the default.
- Goals are 3D: a navigate goal (the usual goal click, or a camera goal) may lie below the floor the
  ground robots use (into a pit or down a shaft) or above it (a ledge). A 3D map click gives the
  clicked surface's height and the drone flies a fixed height (1 m) above it; a 2D map click keeps the
  drone's current height. MGG aerial mode plans to it; with "Explore if unknown", the drone explores
  toward it as the ground robots do.
- "Explore here": a single click, reusing the goal click. The operator arms "Explore here" for the
  drone and clicks a point on the map; the usual goal request goes with an "explore here" flag. The
  drone leaves the auction, flies to the point and explores a default region around it only (MGG's
  exploration target and bounds; the region's half-width and height range below and above the point
  come from the drone config), then returns to scouting. Its claims are released while it is away; a
  button returns it to scouting early. No dialog, no drawn box.
- The battery reserve still applies: the drone breaks off and returns home when it must, and the UI says
  so.
- Flying down into a pit or shaft relies on the lidar's vertical field of view and EGO-Planner's 3D
  avoidance; the landing check (§4.2) refuses landing on unobserved ground at the bottom.

## 4. Takeoff, landing and battery

### 4.1 Flight states (adapter)
`landed` (disarmed) → `taking_off` → `flying` (hovering, exploring or flying to a goal) → `returning`
→ `landing` → `landed`; `emergency_landing` from any flying state. Published in the fleet status.

### 4.2 Takeoff and landing
- Takeoff (UI button, or auto relaunch): allowed when landed, battery ≥ `battery.takeoff_min` (e.g.
  40 %), and the space above clear in the lidar map. Arm → offboard → climb to `takeoff_height_m`
  (e.g. 1.2 m) → hold → `flying`. Exploration resumes only if enabled for the drone.
  Clearance refuses returns more than 0.3 m above ground through `takeoff_height_m + 0.5` m,
  within radius `takeoff_height_m + 0.5 - (base_height_m + lidar_z) + 0.1` m.
  The +/-45° lidar first sees a ceiling at its height above the sensor in horizontal distance;
  the radius covers the band's top plus 0.1 m margin. Defaults give 1.755 m
  (`lidar_z = -0.080`, `base_height_m = 0.125`); no scan still refuses take-off.
- Land in place (UI button): hover, check that the ground below is observed and flat enough (the
  ground-robot "never onto unobserved ground" check); descend slowly; disarm on touchdown. If the ground
  below is not safe, move to the nearest safe observed spot within a few metres, or refuse and keep
  hovering.
- Land at home: Return Home flies to the pad and lands there the same way.

### 4.3 Battery and automatic return
- Every few seconds: needed = route home (MGG global-graph route, at cruise speed) × 1.3 + landing time
  + 2 min reserve; without an MGG route, straight-line distance × 1.5. When remaining flight time ≤
  needed: stop exploring, leave the auction, fly home, land.
- Return fails (no route or blocked): retry via Return Home; at the critical level (e.g. 1 minute left)
  land in place with an alert.
- The UI shows battery %, remaining flight time and time needed to get home, with a warning as the
  margin shrinks.
- Tour costs: the drone does not bid on clusters it cannot reach and still return from.
- A lost operator link stops teleop only, as for the ground robots: the link watchdog, the drive
  deadman and a dropped server connection hover a teleoperated drone. Everything autonomous carries
  on out of contact: scouting, flying to a goal, "Explore here", the return and the landing; the
  battery return always proceeds regardless of link state. A Stop that reached the drone before the
  link went still holds.

### 4.4 Recharge and the auction
- Landed at home and disarmed: the battery refills after `battery.recharge_s`; `battery.auto_relaunch`
  (default off; on in the SubT simulation) sends Takeoff afterwards. The UI shows the countdown.
- Landing for any reason announces that the drone is leaving and releases its frontier claims at once
  (a deliberate exit, not a silent peer). After takeoff it bids again at the next auction.

## 5. UI

- Robot card: drone icon; flight state; battery %, remaining flight time, time to get home (warning
  colour when tight); **Takeoff** and **Land** buttons, enabled only in valid states; recharge countdown
  and auto-relaunch indicator.
- Map: the drone drawn with its height (label or shadow line in 3D); its planned path in 3D.
- Commands: Return Home, goals and camera goals as for the ground robots, 3D for a drone (§3.5); a goal
  while landed asks for a takeoff first; Stop = hover in place (never cut the motors).
- Teleoperation: the drive panel shows Move up and Move down (buttons, and keys beside the drive keys:
  R / Page Up, F / Page Down) only for robots with the flight capability. The drive command carries an
  optional vertical velocity; ground robots ignore it. The drone adapter turns forward, turn and
  vertical commands into a moving position setpoint within its teleop limits (climb and descent
  speeds, horizontal speed and yaw rate), with the same drive deadman and link watchdog as the ground
  robots. Releasing the controls, the deadman and a lost link all hover.
- "Explore here" for the drone: one click on the map (§3.5) sends it into a pit, shaft or other
  region; the card shows it is on an operator task, and a button returns it to scouting.
- Alerts: low battery and return started; emergency landing; no safe ground below to land; takeoff
  refused (with the reason); trajectory setpoints lost (hovering).

## 6. Testing

- ARGoS drone profile: scripted takeoff, hover, fly to a point, land in SubT; tracking at 3 and 5 m/s;
  a wall crash is detected; lidar, odometry, IMU and camera publish at their rates.
- EGO fork: builds on Jazzy; rolling-map tests (occupancy stays correct as the box moves, paths across
  the box's edges, memory fixed whatever the mission size); FastDDS lag measured.
- Setpoint bridge: commands become ARGoS setpoints; hover when setpoints stop.
- Drone adapter (unit): flight-state transitions and conditions; battery model and reserve; automatic
  return, emergency landing, recharge and relaunch; leaving and rejoining the auction; takeoff before a
  goal.
- MGG: aerial planning with the drone's size and speed; tour costs capped by battery reach.
- Operator-directed exploration: a 3D goal into a pit below floor level is planned and reached; "Explore
  here" on a pit region explores it and returns to scouting; claims are released and re-bid.
- Live SubT run (4 ground + drone): the §1 success criteria.

## 7. Delivery

1. ARGoS drone profile and sensors, plus the setpoint bridge; flown by a scripted test.
2. EGO-Planner packaged: the pinned fork, the rolling map, Jazzy build, FastDDS measurement.
3. Drone adapter: flight states, battery, MGG → EGO hand-off.
4. MGG aerial hooks: battery-aware tour costs, leaving the auction on landing (after the tour/auction
   work lands).
5. UI.
6. Live SubT run.

## 8. Out of scope

- Real drone hardware integration (the PX4/MAVROS bridge is specified as an interface only).
- Multi-drone swarm behaviour beyond what EGO-Planner-Swarm provides.
- Changes to ground-robot planning.
