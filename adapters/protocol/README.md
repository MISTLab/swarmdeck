# SwarmDeck adapter protocol

This is the robot/backend interface. Protocol version 2 adds the optional
`slam_graph` message.

## Architecture

Adapters report continuous odometry-frame pose and operational telemetry over
`WS /adapter`. Swarm-SLAM owns collaborative corrected poses and replica
geometry; MOLA products provide occupancy to MGG. MGG routes are delivered to
the controller as `FollowPath` trajectories. Adapters do not upload grids,
scans, clouds, or keyframes.

The 2D dashboard map is rasterized from replica chunks by the server. The 3D
dashboard consumes the same replica products. Video uses RTSP.

## Transport

| Direction | Endpoint | Data |
|---|---|---|
| bidirectional | `WS /adapter` | Registration, telemetry, detections, commands |
| adapter -> backend | `POST /api/autonomy/chunks/<sha256>` | Replica geometry chunk |
| adapter -> backend | `POST /api/autonomy/replicas` | Replica manifest |
| adapter -> MediaMTX | `RTSP :8554/<robot_id>` | Video |


## Registration

The first WebSocket message is `hello`; reconnects send it again. The backend
replies with `hello_ack` or closes the socket.

```jsonc
{
  "type": "hello",
  "protocol": 2,
  "robot_id": "robot_0",
  "robot_type": "diffdrive",
  "adapter": "adapter_ros2/0.1.0",
  "ros": "jazzy",
  "coordinate_frame": "local",
  "capabilities": ["plan_objective", "camera", "battery", "network", "estop"],
  "footprint_radius": 0.35,
  "footprint": [[0.5, 0.3], [0.5, -0.3], [-0.5, -0.3], [-0.5, 0.3]]
}
```

`coordinate_frame` is `local`: pose and goals use the robot navigation frame,
which is its continuous odometry frame. `footprint` is optional and uses x
forward, y left.

## Robot state

Adapters send a complete `robot_state` at 5 Hz:

```jsonc
{
  "type": "robot_state",
  "robot_id": "robot_0",
  "t_mono": 18234.55,
  "pose": {"x": 1.2, "y": -3.4, "yaw": 0.78},
  "battery": 0.82,
  "mode": "nav",
  "nav_status": "active",
  "network": {"interface": "wlan0", "quality_pct": 71.4, "rssi_dbm": -58.0},
  "goal": {"x": 5.0, "y": 2.0},
  "planned_path": [{"x": 1.2, "y": -3.4}, {"x": 2.1, "y": -2.7}]
}
```

`planned_path` is the effective bounded route. `global_planned_path` and
`local_planned_path` may be included when available. `nav_status` is one of
`idle`, `active`, `succeeded`, `failed`, or `cancelled`. In both simulation
and ROS 2 hardware, `active` includes a pending replacement route: it indicates
an owned navigation objective, not necessarily controller acceptance or motion.

## Commands

```jsonc
{ "type": "plan_objective", "objective": "navigate", "goal": {"x": 4.0, "y": 1.5, "yaw": 0.0} }
{ "type": "plan_objective", "objective": "return_home" }
{ "type": "cancel_goal" }
{ "type": "drive", "linear": 0.28, "angular": 0.0 }
{ "type": "stop" }
{ "type": "set_mode", "mode": "teleop" }
{ "type": "body_command", "action": "stand", "height": 0.0 }
{ "type": "flight_command", "action": "takeoff" }
{ "type": "flight_command", "action": "land" }
{ "type": "explore", "enabled": true }
{ "type": "project_pixel", "request_id": "9f1c…", "u": 0.42, "v": 0.71 }
{ "type": "project_pixel_arm", "armed": true }
```

### Camera goals

An operator can set a navigation goal by clicking the robot's camera view.
The backend asks the robot where the click is with `project_pixel`: `u` and `v`
are the click as fractions of the video frame's width and height (the same
convention as a detection box). The adapter reads its depth over a small window
around the click, through the detection projection (depth image first, depth
cloud fallback, the same range, freshness and TF refusals), and answers on the
same socket:

```jsonc
{ "type": "pixel_projection", "robot_id": "robot_0", "request_id": "9f1c…", "point": {"x": 3.1, "y": -0.4, "height": 0.02}, "reason": null }
{ "type": "pixel_projection", "robot_id": "robot_0", "request_id": "9f1c…", "point": null, "reason": "no_depth" }
```

`point` is the hit in the navigation frame: its (x, y), and `height`, the
hit's height above the robot's floor, when the adapter knows it. The
simulation computes it from the camera mount; ROS 2 hardware from the hit's z
less base_frame's, plus `perception.base_height_m` (base_frame above the
floor, default 0). `point` is `null` when there is no valid depth at the click, and `reason` then says
why, as far as the adapter can tell:

| `reason` | Meaning |
|---|---|
| `no_depth` | No valid depth in the window: sky, beyond or nearer than the depth range, no depth stream or intrinsics, or a click outside the frame |
| `stale_depth` | The newest depth frame is older than the freshness limit |
| `no_tf` | No transform from the camera into the navigation frame |
| `depth_starting` | An on-demand depth stream has not delivered a first frame yet |

The dashboard shows "Depth camera starting, try again" for `depth_starting`
and "No depth at that point" for every other reason. With a point, the backend
sends an ordinary `navigate` objective under the rules of
`POST /api/robot/{id}/goal`, on the navigation ground (no `z`) and heading
from the robot toward the point. A hit more than 0.3 m above the robot's floor
is a wall or an object, never a goal: the goal is backed off toward the robot
by the footprint half-diagonal plus 0.2 m, and refused with "Click the floor,
not a wall" if that leaves less than 0.5 m from the robot.

`project_pixel_arm` says camera goal mode is on (or off) for this robot's
view. An adapter that opens its depth stream only on demand uses it to get the
stream ready; others ignore it. The simulation adapter without a detector keeps
the depth subscriptions open while armed or while a click is being projected,
and closes them when disarmed or 60 s after the last arm. A click waits up to
3 s for a fresh depth frame: a first subscription took 2.5 s to deliver on the
simulation host.

MGG goals are navigation-frame goals. Objective planning resolves and validates
mapping authority, then sends a trajectory to `FollowPath`; vendor adapters
may pass a navigation-frame goal to their native controller. `stop`, manual
drive, and a replacement objective cancel active route execution.

### Simulation velocity ownership

The simulation session remaps Nav2's smoothed output to
`/<robot_id>/cmd_vel_adapter`. The simulation adapter uses the same velocity
gate as ROS 2 hardware and is the sole publisher to `/<robot_id>/cmd_vel`:
only an accepted, current route with an active status can relay Nav2 output.
The relay does not depend on the operator link. Both adapters run the shared
20 Hz ROS watchdog separately from websocket telemetry (20 Hz of simulation time
in the sim, whose node runs on `use_sim_time`, so the rate follows the
real-time factor). The same watchdog consumes pending manual-drive commands and
enforces their deadman timeout, and its link watchdog stops teleop when the
operator link goes stale. See "Operator link loss" below.
Pending routes, cancellation, stop, and manual drive
close the relay; manual drive and recovery still publish directly through the
adapter. On sim and hardware, a terminal result that closes an open relay also
publishes one zero velocity, so the driver cannot retain the last moving
command while the smoother's delayed stop is blocked. An already closed relay
does not publish another zero. This adds one DDS hop after the smoother, not
another smoothing stage.
Bring up the updated session launch and adapter together; a legacy Nav2 launch
publishing directly to `cmd_vel` bypasses this gate. The generic Nav2 launch
and hardware launch defaults are unchanged.

As on hardware, a current objective may update its navigation status and plan a
replacement immediately after cancellation; it does not wait for the cancelled
action's terminal result. Generation checks still reject superseded commands.
Simulation retains its separate conservative recovery rule: loss of action
monitoring suppresses automatic reverse escape, but does not prevent a new
owned route from being planned.

Known gap: the simulation adapter asks `navigation_startup` to recover Nav2
only while the controller's `FollowPath` action server cannot be discovered.
Once `navigation_startup` has used up its automatic retries (see
`deploy/dds/README.md`), a controller that is visible but not active, for
example because its velocity smoother is missing, is never recovered
automatically: the robot rejects every goal. The operator must restart the
simulation.

### Drones

A drone advertises `flight`. Its `robot_state.pose` carries `z`, and
`robot_state.flight` reports the flight: `state` (`landed`, `taking_off`,
`flying`, `returning`, `landing`, `emergency_landing`), `battery_pct`,
`remaining_s` (flight time left at cruise), `needed_home_s`, `margin_s`,
`margin_warning`, `recharge_remaining_s`, `auto_relaunch`, `operator_task`,
`no_plan_s` (monotonic seconds of airborne scouting without an executable
path, including blocked holds/restarts once the wait began; null when no
wait is being tracked), `height_m`, `fallback_needed_s` (the time a landing at the fallback site where
the drone is needs, reserve included, or null), `budget_basis` (`home`,
`landing_site` or `home_no_site`: which budget the return is held to, while
flying or returning; null otherwise) and `alerts` (`code`, `level`,
`message`). The no-plan watchdog raises `no_plan` (warn) on return;
`landing_away` explains a qualified landing or `no route and no site:
vertical descent`. If the directly-under ground cannot be certified,
`no_landing_site` is critical and includes the failing check and its
measurements; operator intervention is required while the drone holds
between return retries. EGO health and battery emergencies take precedence.
`flight_command` takes
`takeoff`, `land`, `explore_region` and `resume_scouting`; a refusal is
reported through `alerts`. `explore_region` carries `goal` (the clicked
point, as a navigate goal): the drone leaves the fleet auction (its claims
are released), flies to the point and MGG explores the box around it only
(the drone config's `explore_half_extent_m`, `explore_below_m`,
`explore_above_m`); `operator_task` reads `explore_region` meanwhile. It
explores once MGG holds the box; if MGG does not confirm it, or exploration
cannot start, the task is undone and an `explore_region` alert says why.
When the box is explored the drone rejoins and scouts. `resume_scouting`
ends the task early. A low-battery return ends the task and says so; a stop, a
landing or a return ends it too, and so does anything else that stops the
exploration (an operator goal, teleop), which leaves the drone hovering out
of the auction until it explores again. A navigation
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

### Operator link loss

When a robot loses its link to SwarmDeck, only teleop stops. Robots exploring
caves are often out of radio contact for long periods and must keep doing
their part.

- Teleop stops. The drive deadman stops a manual drive whose commands stop
  arriving (`drive_timeout_s`). The link watchdog stops teleop when the link
  has shown no activity for `link_timeout_s`, and the adapter stops it as soon
  as it notices the server connection dropped. A latched manual drive is
  dropped.
- Autonomous work carries on: exploration, navigate goals, Return Home and
  exploring toward a goal. Nav2's velocity keeps reaching the robot, and no
  goal or exploration session is cancelled because the link dropped. The
  adapter's per-tick autonomy work (ROS 1 topic navigation, the simulation's
  wedge escape) keeps running while the server is unreachable.
- A Stop or Stop All that reached the robot before the link dropped still
  holds. Losing the link never restarts anything.
- When the link returns, the adapter reconnects and sends `hello` as usual,
  and the operator has control again. Reconnecting can take up to 30 s after
  the link returns, because the adapter's reconnect backoff doubles up to
  `RECONNECT_BACKOFF_MAX_S`. Until then the robot carries on with its
  autonomous work and a Stop cannot reach it.

Out of contact, SwarmDeck cannot stop the robot, so the physical e-stop
remains the safety authority.

A Stop sent just after the link drops can look delivered: the server's socket
can accept it for some seconds before it notices the link is gone. The server
therefore counts a stop to a robot that is not online as undelivered and raises
the `stop_all_undelivered` alert. A delivered stop stays unconfirmed until the
robot reports itself stopped (`estop`, or `idle` with no route or exploration
running). If that does not happen within 5 s, the UI shows the alert "Stop not
confirmed by <robot>: it may be out of contact and still moving. Use the
physical e-stop."

### Goal lock and the ROS spin thread

The ROS 2 hardware and simulation bridges serialize goal ownership with one
`_goal_lock`. Each bridge runs one ROS spin thread, and that thread processes
service replies, action futures, subscriptions and timers. Its callbacks also
take `_goal_lock`. The rule is:

**Never hold `_goal_lock` while waiting on anything the ROS spin thread must
process.**

A holder that polls a service reply blocks the spin thread on the lock, so the
reply never arrives and every wait runs to its timeout. The session therefore
checks a body command's map epoch under the lock and then runs
`body_command` without it. A body action does not use the map, so an epoch
advance while it runs changes nothing it depends on.

The periodic ROS-thread callbacks never wait for the lock: the link and
deadman watchdogs, the latched manual drive, the tilt guard, the route progress
watchdog and the Nav2 velocity relay check cheaply without it, take it only if it is free,
and otherwise skip to the next tick or velocity sample. The one-shot action
callbacks and the exploration, goal-exploration, mapping-authority and
objective-planning callbacks still take the lock with a blocking acquire. The
rule above keeps those waits short.

Known remaining risk: if a planner lacks `claim_objective`/`execute_claimed`,
the session's fallback for `plan_objective` and `return_home` calls the
bridge's planner with the lock held, and that planner waits on MGG replies.
Neither in-tree bridge reaches this fallback, because their objective planner
provides both methods.

## Collaborative graph

Protocol 2 adapters may report graph health:

```jsonc
{
  "type": "slam_graph",
  "robot_id": "robot_0",
  "keyframes": 82,
  "in_common_frame": true,
  "residual": 0.04,
  "inter_robot": ["robot_1"]
}
```

## Detections and reset

A `detections` message contains normalized image boxes and optional positions
only when fresh depth and TF make the position valid. Simulation reset is not
an adapter command: the host reset supervisor restarts the simulation in a
fresh mission (docs/operations/simulation-reset.md). Hardware adapters do not
advertise reset.

## Capabilities

| Capability | Contract |
|---|---|
| `plan_objective` | Accept MGG objective commands |
| `camera` | Publish video under `robot_id` |
| `battery` | Include `battery` in state |
| `network` | Include synchronized link quality |
| `estop` | Accept `stop` |
| `body` | Accept `body_command` |
| `flight` | Accept flight_command; report robot_state.flight |
| `reset` | Restartable by the simulation reset supervisor |
| `explore` | Start/stop configured exploration |
| `project_pixel` | Answer `project_pixel` from depth aligned with the `camera` video, in the frame the objective planner reads goals in |

Never advertise a capability the adapter cannot honour.
