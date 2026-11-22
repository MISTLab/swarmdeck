# MGG autonomous exploration

A single **Explore** button stays at the bottom of the **Fleet** tab, below
its scrollable robot list. It starts all connected, enabled robots that support
exploration, regardless of selection. The button reads **Stop exploration**
while any fleet robot is exploring; clicking it stops exploration across the
fleet. Each exploring robot's state badge reads **EXPLORING**, including while
its navigation stack executes a goal. Stop All also stops exploration. Manual
navigation, teleoperation and reset end the affected robot's session; it never
resumes automatically.

Losing the operator link does not end exploration. A robot out of radio
contact keeps exploring and following its route; only teleop stops. A Stop or
Stop All that reached the robot before the link dropped still holds. A Stop
sent just after the link drops can look delivered; the UI warns when a robot
does not confirm a stop within 5 s. When the link returns the operator has
control again, up to 30 s later while the adapter's reconnect backoff runs.
Out of contact, the physical e-stop is the safety authority. See
[operator link loss](../../adapters/protocol/README.md#operator-link-loss).

The button is disabled unless the adapter advertises `explore`. Enable this only
with a configured MGG planner and a working navigation stack. No planner service
is called merely by launching the dashboard or containers.

## Interface checked

MGG is built from the `ros2` branch of
[MGGPlanner](https://github.com/MISTLab/MGGPlanner), currently pinned at commit
`c27ac3fff5a243d95bff471ef5f91eea45589db2` (a frontier tour that orders the robot's
frontier clusters, on by default, and a fleet auction over them, off until SwarmDeck
stops leasing MGG exploration targets: `SWARMDECK_MGG_TOUR` and `SWARMDECK_MGG_FLEET`
in the `mgg` service; the run-8 fixes: an outward, de-duplicated local lattice, a
bounded heading penalty, a low-gain handoff, a bounded global search, quarantined
roadmaps re-admitted, and `no_go_zones`; the run-10 fixes: heading-aligned
lattice body sweeps, a low-gain handoff the tour no longer blocks (tour cluster
floor 9000), a robust ground slope, a bounded no-go escape, narrow ends that need
a way back, and peer frontiers scored from their owner's counts; the keyframe
source named explicitly (`roadmap_rebuild.graph_solution`, `roadmap_rebuild.robot_id`,
passed by the launch), with an error when it cannot be read; the run-10b fixes: a
tour route that cannot be driven sets its target aside and keeps the local path,
teammates' bodies close roadmap edges for each search (a Navigate or Return Home
blocked only by a teammate answers BLOCKED), the tour counts only real progress
toward its target, and a set-aside target stays aside for its retry period; the run-11 fixes: no
route is sent that ends within the controller's goal tolerance (`reach_distance`,
which MGG and PCI must share), a target the robot already stands on is set aside
with a growing retry, and the greedy search skips frontiers within that tolerance; the drone-scout planner
hooks (exploration region, flight reach, aerial home anchor, leaving the fleet,
`planner_config_state`), which ground robots do not use; the gate-terrain fixes: a
soft clearance preference through narrow passages (`PlanningParams.path_clearance_margin`),
weighted for route choice only, and a per-platform footprint cell-rise limit (Spot only;
see `deploy/mgg/fleet.launch.py`); MOLA grid cells in a flat hash table,
see [performance](performance.md), and roadmap sharing between planners with live
transforms, see "Roadmap sharing" below; exploration paths join the roadmap at
their first linkable pose, and path ends keep room for a ground robot to turn plus
`viewpoint_clearance_margin` clear of mapped obstacles when any candidate allows it,
see "Route-end clearance" below; routes cannot cross ground sloping sideways past
`max_cross_slope`, and exploration paths turn sharply only on level ground with room
to turn in place; the ground under the whole footprint must not tilt or step too far,
a boxed-in robot drives straight out, a ground robot never drives or turns onto
unobserved ground except in the blind disk at its start (a short gap between
observed ground on a ramp counts as ground), its gain is cast from its lidar's
mount height and paths prefer its current heading, see "Slopes and
turns" below; merged peers' frontiers are re-checked only near the robot, see
"Roadmap sharing" below; the global graph is
rebuilt from the robot's own trajectory when it cannot reach the robot, see
"Roadmap rebuild" below), selected by `MGG_REV` in
`deploy/docker/Dockerfile.mgg`, `Dockerfile.sim` and `Dockerfile.robot-ros2`. Planner
changes are made in that repository and the pin is advanced.
`deploy/docker/build-mgg-msgs.sh` builds only `mgg_msgs` from the same pin, so
service type hashes match across images. Upstream `902e868` alone does not
provide the external path execution, replan, lifecycle,
coordination-exclusion, or map-query contract described here. The upstream
top-level README still contains ROS 1 instructions; the relevant packages are
under `ros2/src`.

`MGG_REV` follows the head of that branch: planner changes are committed and
pushed there, then the revision is advanced. The head includes the shared
Explore stages with blocked-corridor feedback, the authority tilt tolerance,
the loader coherence retry, visibility retirement and validated-prefix
navigation. The four parameters `blocked_corridor_max_entries`,
`blocked_corridor_cell_size_m`, `blocked_corridor_ttl_s` and
`blocked_corridor_revision_window` are optional with clamped defaults.

Each robot gets its own namespace, normally `/<robot_id>/mgg`:

| Endpoint | ROS 2 type | Purpose |
| --- | --- | --- |
| `pci_trigger` | `std_srvs/srv/Trigger` | Start PCI's autonomous planning cycle |
| `pci_replan` | `std_srvs/srv/Trigger` | Request the next path after controller success, failure, or a rejected reservation |
| `pci_stop` | `std_srvs/srv/Trigger` | Stop planning; PCI also publishes an empty path |
| `status` | `std_msgs/msg/String` | Timestamped JSON lifecycle state: starting, exploring, waiting, complete, blocked, stopped |
| `command_path` | `nav_msgs/msg/Path` | PCI's current exploration path; transient-local QoS |
| `mggplanner` | `mgg_msgs/srv/PlannerSrv` | Internal PCI-to-planner request |
| `plan_objective` | `mgg_msgs/srv/PlanObjective` | The whole route over the global graph for Navigate or Return Home |
| `map_odometry` | `nav_msgs/msg/Odometry` | Robot pose in the planner's map frame |
| `mapping_cloud` | `sensor_msgs/msg/PointCloud2` | Live sensor clouds, retaining each sensor’s frame/stamp |

SwarmDeck launches PCI with `external_path_execution=true`. The adapter sends
the complete ordered `command_path`, including every MGG waypoint, to Nav2
`FollowPath` or the configured hardware trajectory action. That controller owns
path tracking, collision handling, arrival, and movement-failure detection. PCI
does not use its odometry proximity or stall watchdog to replace a path while
the controller is still executing it. A simulated drone flies the path through
EGO-Planner instead; its replanning route failures count as physical
no-progress failures, and the Nav2 rules below (controller class, monitoring latch) do not
apply to it ([drone scout](drone-scout.md), "Failed routes while exploring").

After the controller reports success, the adapter releases the peer reservation
and calls `pci_replan` for the next path. Physical no-progress failures and
recognised controller rejection/patience failures release the reservation and
enter the same bounded recovery. The controller class includes
`FAILED_TO_MAKE_PROGRESS`, `Controller patience exceeded`, `No valid trajectories`,
`NO_VALID_CONTROL` / `No valid control` and `INVALID_PATH` / `Invalid path`.
Typed Nav2 results are decoded using the installed action constants. Jazzy's
`INVALID_PATH` (103) is DWB pruning a path the robot has been pushed or
displaced off to nothing (run 12's Scout, with an empty message); a bare
`error_code=103` without the installed constant is not recognised, since
another action or release can use that number differently. Both rules hold
on level ground only. The inherited simulation tilt policy still applies to
every failed goal: with roll or pitch above 8°, an `Invalid path` or a bare
`error_code=103` (like a patience failure) becomes a `tilted recovery;
replanning`, which counts as physical evidence, records a terrain trip and
replans. The adapter logs each one as `tilted recovery (roll R°, pitch P°):
<reason>`. A tilted 104, 105 or 106 first backs out along its own track; see
[Tilt retreat](#tilt-retreat-backing-out-along-the-robots-own-track). A FollowPath `error_code=104` segment, if present,
is recognised with or without a preceding semicolon-separated message, including
the message-less patience failure seen in run 10b. Humble's FollowPath has no
`error_code`, so only textual diagnostics apply there. These controller failures
do not by themselves prove a physical stall or label terrain.
A robot that stops for a peer robot (see
[Peer separation while driving](#peer-separation-while-driving)) enters the
same recovery after a hold, but under its own budget (below).

The default permits two replacement paths, which means at most three failed
movement attempts including the original path, shared across both failure
classes. Each retry requests a fresh MGG plan through `pci_replan`, subject to
MGG's collision checks (including peer bodies) and the adapter's peer reservation
and goal-ownership checks; the adapter never resubmits the failed path.
The simulation adapter drives no reverse of its own after a failure: a level
stall (Nav2's progress checker, the route watchdog, or the local executor's
own check) is reported to MGG as `BLOCKED`, and MGG backs the robot out along
its track ("Not moving as commanded" below). Global-route peer-body validation
belongs to MGG, not this retry policy.

**Wedged sites** (`adapters/wedge_sites.py`, drone-r3 robot_2). A ground robot's
second level physical no-progress failure (`Failed to make progress`, or the
route-progress watchdog) within 1.0 m and 300 s of an earlier one excludes the
site from that robot's own exploration. The exclusion goes on
`/<robot>/mgg/scouting_exclusions` (`adapters/scouting_exclusions.py`): a disc
of 1.0 m centre-line reach, 0.5 m ahead of the base, for 300 s, at most 3 per
robot. It is never a fleet terrain zone and never shared with another robot.
MGG applies it to exploration only, never to operator goals or RETURN_HOME.
Tilted failures, peer stops, controller rejections and aerial robots record
none. A robot inside one of its own exclusions with no path waits in the same
bounded no-go windows as inside a terrain zone.

**Parked beside its own zone** (drone-r3 robot_1). A ground robot's session that
ends `locally_exhausted` or blocked within reach of one of its own zones in force
(a trip zone or a wedge exclusion) explores again 1 s after the first of them
expires. This happens once, and any operator command, goal, start or stop
first cancels it. Every operator command type the adapter session dispatches
(`stop`, `cancel_goal`, `drive`, `explore` on or off, `plan_objective`
navigate or return home, `flight_command`, `body_command`, `set_mode`: the
session's `OPERATOR_COMMAND_TYPES`) bumps the bridge's `operator_generation`
under the goal lock before any validation or early return, so a refused,
malformed or unavailable-service command counts too. Camera queries
(`project_pixel`, `project_pixel_arm`), server broadcasts (`pad_exclusions`)
and protocol messages (`hello_ack`) do not, nor do the adapter's own calls.
The session's whole ending transition runs under the goal lock, as an
operator takeover does, and snapshots the session, goal and operator
generations; the restart is published only while all three are unchanged,
and started only while the goal and operator generations still are, again
under the goal lock. Only the zone-expiry lookup runs outside it, so an
operator command at any point after the session ended wins.
Each failed movement starts a new 15-second replacement-planning window; time
spent executing a path does not consume the next window. Publishing or accepting
a replacement path does not reset the attempt budget, nor does recovery progress
(below); only an actual controller success clears it. A rejected replan, an
unavailable replan service, expiry of the recovery deadline, or the third failed
movement changes the robot to **EXPLORE BLOCKED**. The exact controller reason
is retained in navigation telemetry and included in retry/exhaustion logs.

**Peer stops have their own budget.** A peer yield, or a departure-priority
wait beyond its cap (see
[Peer separation while driving](#peer-separation-while-driving)), is not a
physical failure and never spends the movement attempts above. Each counts as
one peer stop instead, logged `<peer reason>; holding H s before a fresh MGG
plan, peer stop k of N (not a movement attempt)`. More than
`peer_yield_max_consecutive` peer stops without progress (default 6, bounded
to 0 to 100, in the exploration config) end the session **EXPLORE BLOCKED**
without motion, with the reason `controller recovery blocked after N peer stops
without progress; exploration is blocked: <peer reason>`. Independently, more
than `peer_yield_max_total` peer stops since the last goal success (default 18,
bounded to 0 to 1000; recovery progress does not reset this count) end it the
same way, with the reason `controller recovery blocked after N peer stops since
the last goal success; exploration is blocked: <peer reason>`. A priority wait
within its cap counts in neither budget. In a mixed sequence each physical or
controller failure (104, 105, 106, tilted recovery, …) counts once as a
movement attempt and each peer stop only as a peer stop, so physical exhaustion
still takes `controller_replan_max_attempts` + 1 physical failures. In run 15
(diag-run15 §2) three robots, 23.4 robot-min, were retired as "recovery
exhausted" after two or three ordinary yields (on-1 Spot and on-2 robot_0 with
yields only, off-3 robot_0 after a 105 and two yields), each while it still
received and drove replacement paths.

**Recovery progress resets the consecutive peer stops.** A controller success
resets the movement attempts and both peer-stop counts. Progress resets only
the consecutive peer stops: once the robot has driven at least 1.0 m on
recovery replacement paths since the first peer stop of the current streak,
that count resets to zero (logged `recovery progress, D m driven on replacement
paths since the peer stops began; resetting P peer stop(s), movement attempts
unchanged`) and measuring starts again from zero. Progress is executed motion
only: the vector sum, over each stint (a contiguous run of 0.2 s exploration
ticks with a recovery replacement path executing), of the robot's planning-frame
XY at the stint's last sample less its XY where the stint began (at path
submission). Displacement between stints never counts: a hold, a tilt retreat
(the bridge backs out with no replacement path executing), waiting for a path,
or a pose that jumps or is pushed while the robot stands, even if it stays
there. Progress never resets the movement attempts, so it cannot re-admit a
tilt retreat: a trip, retreat, drive back, trip loop exhausts after three trips
however the return path runs. Nor does it reset the peer stops since the last
goal success, the departure-priority wait cap, or the no-go/peer-stop retry
windows.

Terminal tilt limits still record the terrain trip and stop exploration.
In simulation, a recoverable tilt-limit or rising-tilt trip, or a tilted
104/105/106 controller failure, first backs the ground robot out along its own
track if admitted, and the replacement plan waits for that to end; see
[Tilt retreat](#tilt-retreat-backing-out-along-the-robots-own-track).
Transport, ownership and goal-generation failures, cancellations, and unknown
or unavailable reasons do not acquire movement retries. In simulation, a
lost-monitoring or unknown-status latch also makes a controller-class failure
terminal when its recorded goal generation matches the failing goal; a latch
without goal identity is treated as applying to the current goal. Every path
of one exploration session shares a goal generation, so a latch anywhere in a
session makes that session's later controller-class failures terminal; a latch
from an earlier generation (a previous Explore session or a cancelled goal)
does not block controller retries. This gate never applies
to physical no-progress or tilted-recovery failures. Controller-class failures
at terminal tilt still record the trip and stop, regardless of the latch's age.
The latch still suppresses simulation's automatic reverse recovery as before.
The operator can press
Explore again to begin a new session after correcting the cause.

A bounded exception to the recovery deadline applies when the robot stands
inside a no-go zone
(within `no_go_reach_m`, default 2.2 m, of a centre published to its MGG: the
1.5 m radius plus the largest simulated planning footprint's half-diagonal,
checked by `tests/deployment/test_mgg_launch.py`), and
PCI reports `waiting` with "no path … retrying". The recovery then gets
another 15-second window each time the deadline passes, and waits for PCI's own
retry, instead of stopping the session. Run 9's robot_0 stood inside a tilt-trip
zone on a slope: PCI retried after 1, 4 and 8 s, and the deadline stopped
exploration in between. The attempt count is unchanged, a later controller
failure still counts against it, and an operator command or a `blocked`/`complete`
planner status still ends the session. Once the zone expires (10 minutes), the
next deadline applies as usual. MGG never reports `blocked` there, so the
extra windows are bounded: after `no_go_retry_max_windows` of them (default 8,
2 minutes at the 15-second window) the next deadline stops exploration
**EXPLORE BLOCKED**, with the reason `controller recovery blocked: no
replacement path inside a no-go zone after N planner retries (...)`. A
replacement path restarts the count. In run 13 (diag-run13 §2), two robots
boxed in by their own tilted-recovery zones waited 214 and 527 s, until the
trial ended.

The same extra windows also apply outside a no-go zone when the most recent
failure was a peer yield or priority wait and PCI reports "no path … retrying".
Peers moving away can change the map and open a route: in run 14 off-3 a Spot
yielded near spawn, was boxed in, and the ordinary 15-second deadline blocked
it before that could happen. This uses the same `no_go_retry_max_windows` cap
and resets on a replacement path, but the cap reason is `controller recovery
blocked: no replacement path after a peer stop after N planner retries (...)`.
A later controller failure does not inherit peer-stop windows: outside a no-go
zone its ordinary recovery deadline applies. These passive waits add no
movement attempts and never override an operator command.

An empty native plan, or a path ending within PCI's minimum progress distance
(`reach_distance`, 0.3 m by default), is not arrival evidence and does not declare exploration
complete in external-execution mode. PCI remains in `waiting` and retries after
1, 2, 4, 8, then at most 10 seconds between attempts. A later usable path
continues the same session. Fleet completion remains relative to the planner's
mapped, reachable space, current component, and configured bounds; it does not
certify full global or physical-scene coverage. A failed start or 30-second
start timeout stops local navigation and requests PCI stop.

Peer coordination reserves the path endpoint only after transforming it with a
fresh, accepted map authority. Causal optimizer and map-revision metadata can
advance without cancelling an otherwise unchanged active reservation. Reordered,
stale, partial, or wrong-mission authority cannot refresh it. A component change,
a materially changed component-to-navigation transform, an expired authority,
or a conflicting lower-cost lease still invalidates it. Reservations use bounded
receipt-relative leases and are renewed while the full path executes.
A new claim is granted only after `exploration.reservation_settle_s` (default
0.5 s, bounded to 0 to 5 s) without hearing a conflicting peer claim; the path
is dispatched the moment that interval ends. The simulation sets 0.15 s, since
its robots' intentions are published and received by one process. A claim that
arrives after the grant still revokes it and stops the path.

Each `reservation invalidated by material map correction` also writes one
info line: the token, the correction and mapping-graph revisions at the grant
and now, the guard change (sum of squared transform-entry differences,
threshold 0.01), how far the reserved target and the remaining route (from
the path pose nearest the robot) moved in the reservation's own frame
(`deployment` or `component`), and the guard transforms before and after. It
only records the correction; the invalidation is unchanged.

The adapter logs one `exploration timing:` line per path at info level, when
the robot has moved 0.10 m from where it stood when the path was submitted, or
when the path ends before that (superseded, rejected, stopped, controller
terminal). Times are monotonic seconds from the path's arrival, taken before
it is validated: `->validated` (path checks done), `->granted` (peer
reservation), `->sent` (submitted to the controller), `->accepted` (the
controller accepted it; the simulation and ROS 2 bridges report this) and `->moved`
(sampled on the 0.2 s exploration tick, so an upper bound). `age` is the path's
age on the node clock at arrival, `replan->path` the planner round trip and
`terminal->replan` the delay from the previous controller result to the replan
request. The simulation and ROS 2 bridges also report the controller's terminal
result, and exploration requests the next path on it rather than on its next
periodic tick. At most one line a second is written; skipped lines are counted
in the next. A lost reservation's warning says how long after its grant it was lost.

Each peer bridge sends its map authority every second. While a fresh authority
cannot be built (stale sensor input, a failed transform, a lagging product, or a
stalled snapshot tick) it re-sends the last fresh one, so a short stall does not
expire MGG's snapshot. The re-send stops 10 seconds after the last fresh build
(`AUTHORITY_RESEND_MAX_S` in `swarmdeck_peer/cslam_bridge.py`); the bridge then
sends `resetting`, so a robot whose sensors, TF or bridge snapshot stay dead
loses map authority. The operator sees this as the server refusing Explore and
Home with `robot mapping authority is missing or stale`; the peer's
`status.json` (`authority_gap_ticks`, `authority_gap_reason`) names the cause.

Stops disable path intake first, cancel navigation, and issue zero velocity,
even if PCI's stop service is unavailable. Old latched paths and late service
responses cannot re-enable the session. A new start waits for earlier start/stop
requests to finish (or expire after 30 seconds if the planner restarted).
No independent path follower should also consume
`command_path`: that would bypass SwarmDeck's stop gate.

### What exploring robots tell each other

Every second each robot's MGG planner publishes a `coverage_attempts` snapshot,
which `adapters/coverage_exchange.py` relays unchanged over the mesh
(`coverage_link`) to the other robots' `coverage_peer_state`. Snapshots from
another deployment frame are dropped. Beside its failed cells the snapshot
carries, in the deployment frame, to 0.1 m:

- `trail`: where the robot has been, a point every 2 m (at most the last 600).
  The drone sends its trail too.
- `trail_z`: the heights of those points, in the same order (null: none);
  the route over the trails joins points only on one level.
- `position`: where it is.
- `heading`: its heading point. That is the global target it holds, else the
  end of its latest path (kept 5 s), else where it stands. Only local roaming
  reads it (below).
- `blocked` and `width`: where the robot was reported blocked (it did not move
  as commanded) and still keeps away from, the newest 16 as `[x, y, seconds
  left]` (to 10 s), and its body's width in metres (at most about 0.3 kB).
- `frontiers`: the ways on a ground robot has left behind, as `[x, y, z]`: the
  open frontiers of its own map 10–15 m from a ground trail (beyond the view
  range, below) that are another ground robot's (Ownership, below), the 16
  nearest to those robots (at most about 0.3 kB). Its own are not sent: it is
  about to take them.

A peer's position and heading point lapse 5 s after its last snapshot arrived;
its trail does not. The rules that use them, one sentence each:

| Rule | Where it acts |
|---|---|
| **Ownership.** An open frontier is the ground robot's that is nearest to it by route over the fleet's ground trails (to the trail point nearest the frontier; a robot off the trails, or a frontier more than 15 m from them, measures straight): a robot takes the nearest of its own, with none of its own the one it is least farther from than the robot nearest to it, drops a held target it took as its own once another ground robot is 4 m nearer to it than it is, and sends the frontiers of its map that are another's. In `fleet6-integ6-r1` (2026-11-19) 56 of the four followers' 96 targets were another robot's by route; they drove 40–160 m to them, and 72 of the 96 were dead ends. A target taken with another robot already nearer is kept as that robot comes on: dropped, it was the least farther still and taken again at once (`fleet6-integ9-r1`, 2026-11-20: the last robot out of the hangar, 16 times in 135 s). Replaces the claim by heading point and the tie between two robots' targets. | `selectCoverageTarget`, `fleetRoutes`, `sharedFrontiers` |
| **No retake.** A target released for lack of progress (10 s, on the way to it or with a ground robot within 3 m) is not spent, and is not offered to that robot again until it has moved 6 m from where it stalled; the 10 s start when the local planner first reports a path toward the target, so a robot waiting in the departure queue or without a path is not stalled. | `selectCoverageTarget`, `onLocalPlannerStatus` |
| **Trouble spots.** A place where a robot tipped or was reported blocked is shared, and a robot at least as wide as the reporter treats it as its own: where a robot tipped is a no-go zone for every platform (SwarmDeck shares those, see "Recoverable terrain trips"), where it was blocked is kept a body's radius from while exploring, for the reporter's own five minutes, by every robot no narrower; no target is offered or held in either. | `peerBlocked`, `inTroubleSpot`, local planner `setSharedBlocked` |
| **Local roaming.** Where another robot is, its heading point and the straight line between them (a point every 2 m, only to a heading point within 15 m) count as that robot's trail in the local planner's gain, so a follower turns off instead of chasing the leader's tip. | `coverageVisited` to `visited_by_others` |
| **Drone trail.** Ground a drone has flown over counts as seen (in the local gain, and in the 6–15 m band below), but ground robots do not route over it and it puts no frontier within reach. | `peerPoints` |
| **Drone goals.** The drone chooses its goals from what it has itself seen and flown: a viewpoint within 4 m of its own trail (bar its last 4 m) is no goal, and no other robot's trail, position or heading closes one. (With the other robots' trails counted, five ground robots left the drone no goal for 19 of 20 minutes, and the rule that then sent it over their trails gave it a goal across 10 m of rock: `fleet6-integ1-r1`, `fleet6-integ2-r1`, 2026-11-14.) Ground robots still count the drone's trail as seen. | `droneTrail` |
| **Drone's way back.** With nothing open in its window the drone flies back along its own trail to the nearest open viewpoint it passed; one it comes no nearer to by 0.5 m in 10 s is forgotten, judged from where the drone was when it last took the way back up (after the selector's goals). (Judged from the nearest it had been before those goals, a view 18 m off was forgotten 10 s after the drone resumed it 50 m off, and the drone, with nothing else left, stood in the hangar for 830 s: `fleet6-integ11-r1`, 2026-11-21.) | `PassedViews::wayBack` |
| **Drone with nothing left.** A drone with no open viewpoint in its window and none remembered flies to the nearest frontier the ground robots share (`peerFrontiers`), at its flight height (`aerial_home_height_m`, its take-off height) over it and not within 4 m of its own trail, the way it flies back to a view it passed (over its flown trail, the last leg certified as any path); one it comes no nearer to in 10 s is forgotten and not offered again. `drone_goal` source `shared_frontier`. (With nothing of its own left the drone had no goal and hovered in the hangar for 830 s: `fleet6-integ11-r1`, 2026-11-21.) | `PassedViews::offerShared` |
| **Never idle.** A robot whose local planner has nothing to gain takes a frontier (Ownership) of its own map that lies 6–15 m from a ground robot's trail, or of those shared (10–15 m), else one of its own whatever its distance from the trails, that is not looked at, spent, held back or off its floor. | `selectCoverageTarget` |
| **Shared frontiers.** Each robot shares the open frontiers of its map that are another ground robot's (bounded, 16); a robot with nothing fresh locally chooses among its own map's and those shared by Ownership, routed over the trails. A frontier within the view range (10 m) of a ground robot's trail is seen: not sent, not taken from another robot, and a shared one held ends once a ground trail comes within 10 m of it. (In `fleet6-integ14-r1`/`-r2`, 2026-11-21, 699 of the 1220 m the ground robots drove again toward targets in floor already seen went to shared frontiers 6–10 m off a trail, inside the sender's view: robot_1 and robot_2 drove 104 m and 109 m to a stub 8.8 m off robot_4's trail with nothing unseen within 20 m of it.) | `sharedFrontiers`, `peerFrontiers`, `selectCoverageTarget` |

A path that only follows another robot's trail (gain 0.3 a ray instead of 1)
is still driven, but the local planner reports it as `following another
robot's trail: no_gain`: nothing fresh. After 1 s of that the global planner
offers a way on of its own (Ownership; of its map or a shared one), never
another robot's: given the robot ahead's, a follower was drawn to that robot.
A frontier outside the 6–15 m band, or another robot's, is offered only once
the local planner has nothing at all to gain. A shared target ends when a
ground robot's trail has come within the view range (10 m) of it.

MGG logs each ground target when it is taken, `coverage target (x, y):`
followed by `frontier`, `frontier outside the band` or `another robot's
frontier`, with `, another robot nearer` when it was taken with none of its
own; and why it ended:
`coverage target (x, y) ended:` followed by `arrived`, `stalled near it, given
up`, `stalled on the way, released`, `stalled beside a robot, released`,
`another robot's, released` (another ground robot came 4 m nearer to a target taken as its own),
`where a robot tipped or was blocked, released` or `no longer a frontier`. Every
`coverage_progress` event carries `select_ms`, the cost of the last 1 Hz
selection with its trail route. After a search that offered nothing it also
carries `refused`: how many frontiers were held back after a stall
(`held_back`), where a robot tipped or was blocked (`closed`), in a cell already
looked at (`looked`), beside a spot where a target ended (`spent`), or off the
robot's floor (`level`).

The local planner node runs its input callbacks (scans at 10 Hz, odometry,
feedback) and its 0.5 s planning cycle on one thread. Each `local_plan` event
carries the cycle's `duration_ms` and `input_callbacks_ms`, the callbacks'
time since the previous cycle; their sum must stay under the 0.5 s period
for the node to keep up with its scans (`exploration-v2-events.md`).

Inside one robot the blocked spots travel on two latched `PoseArray` topics
(position x, y; z the seconds left): `local_planner/blocked_spots` from the
local planner to the global one, and `local_planner/shared_blocked_spots`
with the other robots' back.

Whether robots disperse is scored with `tools/subt_junction_audit.py`: per
robot, its junction passes, the passes with a branch no robot had entered on
offer, those that took one, and the branches it was the first to enter.

`configs/3robot_subt_hangar.yaml` (two Bunkers and a Scout Mini, no drone) is
the short fleet trial for these rules; score it with
`tools/subt_ground_score.py`. `configs/2robot_subt_drone.yaml` (one Bunker and
the drone) and `configs/4robot_subt_drone.yaml` (the same three ground robots
and the drone) are the trials for the drone among ground robots.

### Peer separation while driving

How ground robots keep out of each other's way, one rule each:

1. **Map.** Another robot's body is never written into a robot's persistent
   map: in simulation the peer bridge drops the lidar returns on it at capture
   (`SWARMDECK_PEER_BODY_MASK`, on whenever the launcher knows the platforms),
   so no robot is left standing in a map as a ghost where it once stood.
2. **Obstacle.** MGG's local planner plans on its own rolling map of the raw
   scan, where another robot is an obstacle for as long as the lidar sees it
   and is gone about a second after it has left: the planner routes round a
   standing robot where there is room, and reports blocked where there is
   none.
3. **Stop.** A robot stops when, at both robots' speeds, it would come within
   both half-lengths plus 0.1 m of another robot before it could brake
   (below).
4. **Give way.** Of two robots in each other's way where only one fits, the
   one with the higher id backs out along its own track, and the lower id
   waits and drives on (below). On a Navigate or Return Home neither fails
   for standing 10 s with no way on while the other is within 5 m in front
   ([Navigate, return home, and terrain](#navigate-return-home-and-terrain); the 120 s idle limit still applies).
5. **Departure.** From the grouped start the server releases the robots one
   at a time, the front one first ([ARGoS simulation](#argos-simulation)).

MGG has no notion of another robot: it is told nothing about where one is or
is going. In run 12 Scout robot_2 and Spot robot_3 drove routes through one
corridor and met head-on. In simulation the bridge therefore watches every
ground robot's FollowPath route, exploration and Navigate/Return Home alike,
at its 20 Hz watchdog rate (`adapters/peer_separation.py`), using the fresh
peer poses (by robot id, at most 3 s old) that peer coordination already
receives. These exist only with a surveyed deployment frame
(`SWARMDECK_COORDINATION_FRAME=deployment`).

- **Predicted contact.** Each tick predicts, over a horizon H = the peer
  pose's age + 0.1 s watchdog latency + this robot's stopping time (speed /
  `peer_brake_decel_mps2`, default 0.5 m/s², conservative until measured),
  this robot moving along the rest of its route at its odometry speed, but
  never less than the fastest it drives, 1.5 m/s (odometry shows no speed
  for the first 0.2 s of a start, while the robot may already be
  accelerating; along its heading for a route in another frame), and the
  peer moving at the velocity of its last poses, after first extrapolating
  its stale pose to now. A peer with a single pose so far counts as standing,
  with its pose age × 1.5 m/s added to the required gap. The speed is the
  platform's own limit (`RobotBridge.LOCAL_FENCE_LIMITS`, what Nav2 drives it
  at); the monitor has no default (one of 0.6 m/s stayed for a month after
  the robots went to 1.5 m/s).
- **Required gap.** The two robots' half chassis lengths, from the platform
  table (the long axis, so conservative across the width), plus
  `peer_gap_margin_m` (default 0.1 m): a Scout needs 0.956 m from a Spot, a
  Bunker 1.1615 m, two Bunkers 1.123 m.
  `peer_stop_distance_m` in the bridge's exploration config replaces the gap.
- **Stop.** When the predicted minimum centre distance over H is below the
  required gap and more than 0.02 m below the age-corrected current
  distance, or below the half-length sum and below the current distance at
  all (the physical floor), the goal is cancelled with a zero Twist. As in
  MGG's own sweep rule, a route that keeps or increases the separation
  proceeds even when it starts inside the gap: a Scout parked 0.85 m from a
  Spot can drive away from it or along a tangent (after its turn, below),
  while one starting toward it stops on the first tick, before it moves. Its
  failure
  reason, which the bridge also logs, is `yielding to peer <id> (predicted
  gap <g> m < <required> m within horizon <H> s; now <d> m, pose age <a> s,
  speed <v> m/s)`. There is no direction cone or "closing" test of its own:
  a crossing, head-on or catching-up peer stops the route through the
  prediction, while a route passing a parked peer at the required gap (a
  Scout 0.96 m or a Bunker 1.17 m abeam of a parked Spot), leaving a staged
  neighbour, or pulling away from a receding peer is not stopped.
- **Departing from rest close to a peer.** Two robots that start together,
  each trusting the other to stand still, can both turn into the same space
  before either sees the other move (review r2: two Scouts 0.70 m apart on
  converging curves ended 0.56 m apart). A peer is in the close zone while
  the age-corrected distance is below the required gap plus the distance a
  peer starting from rest closes before this robot sees it and stops:
  1.5 m/s × (0.6 s publication period + 0.1 s latency) + 1.5² / (2 ×
  `peer_brake_decel_mps2`), 3.3 m by default, derived from the monitor's
  parameters. A robot departing from rest (measured speed below 0.05 m/s)
  with a peer in that zone:
  - as the **higher** robot id, relies on the peer standing still only if its
    velocity is known from two poses, its newest pose is at most one
    publication period old, and it is below 0.05 m/s; otherwise any predicted
    minimum below the required gap (including the current distance) stops it;
  - as the **lower** robot id, waits its turn: `waiting for peer <id> to
    depart (departure priority: waiting <s> s more for the higher id to stand
    still; …)`, until the peer has stood still for `peer_close_settle_s`
    (4 s, the lower id's hold) since the latest of: the start of that
    stillness, the first tick this robot wanted to leave with the peer in the
    zone, and the last time a peer of still higher id stood in the peer's own
    close zone (a peer that stands still only because it waits its own turn
    says nothing about staying put). The intent is forgotten when the peer
    leaves the zone, or after 15 s without an active route.

  So in a close group started together the robots leave in descending id
  order; a robot parked beside a retired or idle peer leaves after one
  settle period. A robot already moving is not held; the prediction applies.
  The physical floor is absolute.
- **Never reverse.** A yield starts no tilt retreat, is not
  relabelled a tilted recovery, and records no terrain zone. A yield at the
  terminal tilt still stops as that terminal tilt failure.
- **Giving way.** Two robots that meet where only one fits each see a closed
  tunnel in their own map, and no stop above opens it. The robot with the
  higher id gives way: once it has stood for 3 s with MGG's local planner
  reporting blocked and a ground robot of lower id within 5 m in front of it
  (as far round as abeam; peer coordination's poses, which are off by up to
  1.5 m while a robot drives on drifting odometry), the local executor
  reports BLOCKED to MGG, naming no path, and logs `giving way to <id>, <d> m
  ahead: no way on for 3 s (...); backing out along its track`. MGG then
  backs the robot out along its own track, three body lengths or to the
  first place it can turn, exactly as for a robot that did not move as
  commanded ("Not moving as commanded" under
  [Slopes and turns](#slopes-and-turns)); while
  exploring it also keeps a body's radius from that spot for five minutes, so
  it leaves a tunnel it cannot pass in to the robot that is in it. It gives
  way to the same robot again only once that robot has come on 0.5 m: a
  robot coming on pushes it back, step by step, to where the other's planner
  finds room to pass it; one that stands for another reason (stalled, parked)
  is given way to once, not shuttled before. The lower id never backs out
  for a higher one: it stands until its way is clear. A robot behind is not
  given way to (that is where the way back lies), nor is a drone.
  Constants: `GIVE_WAY_RANGE_M`, `GIVE_WAY_AFTER_S`, `GIVE_WAY_AGAIN_M` in
  `adapters/peer_separation.py`; `_give_way` in `adapters/local_execution.py`.
- **Hold, then replan.** Exploration and objective recovery hold the robot
  for `peer_yield_hold_s` (2 s, bounded to 0 to 10 s, in the exploration and
  planning configs) and then take a fresh plan; MGG routes it round the
  peer's observed body or answers blocked. In exploration a yield for
  predicted contact counts as a peer stop, not a movement attempt; more than
  `peer_yield_max_consecutive` of them without progress, or more than
  `peer_yield_max_total` since the last goal success, end in **EXPLORE
  BLOCKED** (see the peer-stop budget under [Interface checked](#interface-checked)
  above). In Navigate/Return Home a yield still counts as a failed movement
  attempt against the shared budget, so repeated yields end in a failed goal.
  Waiting a turn to depart is not a failure: it holds and replans without
  spending either budget (a robot in a chain of n close robots waits n − 1
  turns), up to
  `peer_priority_wait_max_s` of holds per goal (30 s, bounded to 0 to
  600 s; reset by a controller success in exploration, by a new objective
  for Navigate/Return Home). The cap is charged the wait actually held (the
  hold, or the controller backoff when that is longer), and a wait of
  nothing (`peer_yield_hold_s` and the backoff both zero) counts as an
  ordinary peer stop in exploration (a movement attempt in Navigate/Return
  Home). Beyond the cap a further wait counts the same way, so a peer that
  keeps moving nearby cannot hold a robot forever. A
  terminal failure of a Navigate/Return Home goal (the cap reached with the
  budget spent, for example while a recovery holds) takes the goal from any
  recovery already under way: it neither replans nor submits a route, which
  the bridge also refuses under its goal lock. A lost-monitoring latch on the
  goal makes an exploration yield terminal, as for controller-class
  failures. Every cancelled route handle of the goal's generation is kept
  until its result arrives, so a late `CANCELED` of an earlier route cannot
  relabel a later yield.
- **Aerial peers.** A drone (a platform spec with `flight`) has no monitor,
  and no ground robot's monitor watches it: it never stops a route, never
  makes a robot wait its turn, and takes no part in the id order
  (`fleet_aerial_ids` in `adapter_sim.py`). Peer poses are 2-D and carry no
  flight state, so a drone hovering over or beside a route cannot be told
  from one standing in the way, landed or airborne alike. A flying drone
  keeps clear of the ground robots itself.
- **Deadlock.** When two robots yield to each other, the one with the lower
  robot id (numeric order: robot_9 before robot_10; the id string breaks a
  tie such as robot_1 and robot_01) holds twice as long, so the other
  replans first; a turn-waiting robot holds as the lower id. The rule needs
  no messages; a robot yielding to a peer that is not yielding back simply
  holds longer.
- **Margin.** Peer poses are published about every 0.5 s from the 0.2 s
  exploration tick, so a received pose can be 0.6 s old. In the head-on
  regression (0.6 m/s each way, poses up to 0.6 s old, braking at 0.5 m/s²
  after the cancellation, 240 phase/gap combinations) both robots stop
  2.07-2.40 m apart, centre to centre, against a Scout/Spot half-length sum
  of 0.86 m. Pose age is measured from receipt; transport delay before
  receipt is not seen. The real braking after a cancelled goal is not
  measured yet: each yield's log line gives the predicted gap, horizon and
  pose age for comparison. Two Scouts parked 0.65-1.60 m apart and started
  together on converging curves (720 phase/spacing combinations) never come
  closer than 0.65 m (half-length sum 0.61 m); groups of three and four
  0.8 m apart leave in descending id order without closing in.
- **Prediction limit.** Peers are predicted at constant velocity from their
  last poses. Two robots that are both already moving, or a moving robot
  that turns toward a peer just departing from rest near it, can converge
  in a way neither predicts until the next pose; only departures from rest
  are ordered.

  **Asynchronous starts (known residual, review r3).** Departure order is
  decided locally from 2 Hz poses, with no exchange of intent, so it cannot
  exclude every start that is not simultaneous. The sequence:
  1. the lower id gets a route first, beside an idle higher id, and waits
     its turn (one 4 s hold);
  2. just as its settle period expires and it replans, the higher id gets
     its first route;
  3. each sees the other known, fresh and standing, and both leave;
  4. until the next pose (up to 0.6 s later) each predicts the other still
     standing, and braking from then on no longer keeps them apart on
     converging routes.

  For two Scouts 0.70 m apart on the review's converging curves the
  reviewer derived about 0.58 m; a sweep of higher-id start offsets
  3.8–4.6 s over publication phases and 0.70/0.90 m spacings put 12 of 306
  runs below the 0.612 m half-length sum, the worst at 0.537 m.
  `test_higher_id_starting_as_the_lower_ids_settle_expires_keeps_apart`
  encodes three of those cases as expected failures. A fix needs a
  departure-intent protocol (broadcast the intent to leave, wait one
  publication period, the highest id wins) and higher-rate peer state; it is
  a separate follow-up. The monitor is still a strict addition over run 12,
  which had no execution-time separation at all.
- **Scope.** Simulation ground robots only; the ROS 1 and ROS 2 hardware
  bridges have no monitor yet. The gap is between centres with each robot
  counted by its half-length, so it is conservative across the width. A
  peer that does not yield itself (one without a monitor) can still drive
  into a stopped robot; the monitor never reverses away.

## ARGoS simulation

`scripts/sim-up` starts the peer Swarm-SLAM, MOLA, indexed query, MGG and ARGoS
services together. MGG remains idle until you press Explore. For Bistro:

```bash
./scripts/sim-up --scenario bistro --drift
```

The default planner backend is `mola_snapshot`, with the `mola` indexed query
provider. MGG builds a read-only spatial index from each robot's coherent MOLA
product; it does not accumulate a second map from raw clouds or depth images.
Capture-time sensor transforms and qualified rays in the peer map supply the
geometry and observed free space. The relay still supplies odometry and camera
extrinsics. See [current stack operations](current-stack.md) for lifecycle and
port options.

The MOLA grid resolution is 0.20 m. Ground checks use measured surface heights;
the terrain-step limits are 0.15 m for Bunker and Scout and 0.30 m for Spot, with
a 30-degree slope limit. Robot dimensions, sensor offsets and controller step
limits come from the simulation platform table, so the adapter accepts the same
platform steps as the planner. The supplied planning bounds are ±60 m horizontally.
These settings apply to simulation; hardware needs its own qualified profile.

In MOLA mode, MGG reads the immutable native planner grid directly. It does not
heights so a coarse floor voxel cannot protrude upward into the robot's body
solely because of its cell boundary. Missing height evidence remains conservative,
and strict observed-volume checks retain full voxel bounds. The separate legacy

Sparse LiDAR rays do not observe the whole body volume or the floor underneath
a stationary robot. The simulation's explicit `observed_ground` body policy
preserves unknown occupancy and vetoes known obstacles. Its separately enabled
`provisional_unknown` ground policy permits a bounded connector from the
physical starting pose to measured floor. One return beneath the robot does not
prove that the floor ahead is observed, so the local graph's root retains this
connector even when its own ground height is known. Its reach remains bounded
independently of the ordinary graph-edge limit.

The final indexed query also checks paths already accepted by native terrain
projection. Its surface fit needs several nearby columns, so sparse LiDAR rings
can leave gaps between measured supports. Under the simulation's provisional
policy, each interval of missing terrain is bounded by the same connector
limit, including the distance to any closing measured sample. A height change
across a gap cannot exceed the platform step limit. Occupied cells, known insufficient
clearance, excessive roughness, steps and drops remain vetoes throughout. A route
selected by Explore must finish on measured support. Qualified MOLA Navigate
and Home may end a local section in an unknown interval within that same
distance bound, anchored at the physical start or the last measured support.
An entirely unknown bootstrap section is subject to the same bound. These
intervals remain unknown; they are not written into the map as free space.
Hardware retains strict observed-volume and terrain requirements unless its
deployment explicitly qualifies and enables the provisional policy.

The lattice candidate filter uses the same body-evidence policy as edge
validation. Requiring mostly ray-cleared body volume at that earlier stage can
discard usable ground before terrain projection, especially for the taller Spot
model. Allowing unknown body cells does not supply ground: candidates must meet
the terrain policy's measured-support or bounded-connector requirements, and
known obstacles still reject them.

Qualified MOLA exploration starts at the robot's measured pose. A nearby floor
return must not move that starting pose vertically; the first edge connects it
to measured terrain while retaining the step and collision checks. The extra
body check sweeps a circular footprint that encloses the robot at every yaw,
avoiding the unused corners of its enclosing square. It checks occupied
voxel boundaries and has a fixed work budget. Hardware's strict body policy is
unchanged.

For MOLA routes in this qualified simulation policy, a route height can be
refined once from the indexed ground fit. Native projection may use a nearby
return while the fit estimates ground under the footprint centre. Only the
smallest height correction needed to enter the existing tolerance band is
applied. It must remain within the platform step limit and preserve the physical
start, XY route and heights already within tolerance. The adjusted route must
pass the native swept-body check again, followed by a second indexed terrain
and body query against the same map revision. Both queries share one timeout;
routes already within tolerance use only one. This query samples
terrain at horizontal intervals, keeping sample positions consistent across
height refinement; the native body sweep still checks the full 3D segment.
Navigate and Home keep their complete local endpoint and global destination;
only Explore may return a shorter validated prefix. Strict hardware profiles
retain their existing admission requirements.

While a robot follows a qualified MOLA route, the remaining-route validator
preserves those accepted heights and samples between them. It checks the latest
map for footprint terrain, occupied space, steps and geofence violations within
a bounded lookahead. Resampling keeps the geometry that planning approved;
reprojecting it onto a nearby floor return could falsely reject that route.

If a candidate's far end fails these checks, qualified simulation exploration
can use its already-validated prefix to collect more ground data. The prefix
must end on measured support at least `partial_route_min_progress_m` (1 m by
default) from the physical start, before the first rejected sample. Every
included sample retains the same terrain and body checks; adjusted heights
still need the second query. This fallback applies only to exploration and
does not shorten manually requested destinations or Return Home routes.

MOLA mode sizes the graph's maximum edge and initial connector from the selected
LiDAR's first ground-return ring, with one map-cell margin and grid rounding.
For the Bistro VLP16 this gives 3 m for Bunker, 2 m for Scout and 4 m for Spot;
the maximum supported configuration is 5 m. These are reach limits, not unchecked
forward-motion commands. A path still needs a measured endpoint and the same
terrain and collision validation.

Unchanged optimizer poses advance the replica publication and causal solution
order without replacing the map snapshot. Captures and actual pose corrections
advance the mapping graph revision. This avoids rebuilding identical MOLA
products and repeatedly interrupting an idle robot's planner.

Each planning cycle admits a fresh mapping snapshot before graph construction.
An expensive graph build must not expire its own snapshot simply by holding
the callback lock. The query still uses the exact captured revision and source
stamp, checks the live authority and transform after each response, and rejects
provider staleness or a changed MOLA generation before publishing the route.

The native MOLA read lease also retains that fresh, immutable map throughout
the planning call. It permits publication during the indexed query while
preserving the caller's map view; actual corrections still invalidate the
result. Other callers cannot acquire an expired snapshot, and completing a
lease does not extend its freshness. This prevents longer graph searches from
invalidating themselves while their lock delays a heartbeat refresh.

To test actual fleet startup against a running four-robot simulation:

```bash
server/.venv/bin/python tests/deployment/exploration_acceptance.py \
  --simulation --base-url http://localhost:8080 --duration 180
```

The test starts from a verified idle fleet, presses Explore through the GUI
protocol, and requires path observations, an executing state and at least five
metres of displacement in each robot's stable navigation frame. A brief startup
movement followed by a stall is insufficient. It supports separate local
components and always sends Stop All at the end. Also inspect completed routes
and subsequent progress: passing this startup test does not establish full scene
coverage or exploration completion.

Measured results for this test, including the 2026-09-16 four-robot Bistro
trial, are in the [acceptance log](acceptance-log.md).

with NVIDIA rendering, add the MGG overlay to the same files and environment
used for the simulation:

```bash
SWARMDECK_CONFIG=/app/configs/4robot_bistro.yaml \
SWARMDECK_ODOMETRY=drift \
docker compose -f deploy/compose/docker-compose.yml \
  -f deploy/compose/docker-compose.gpu.yml \
  --profile argos up --build -d
```

Keep your existing odometry/rendering variables when adding the overlay to an
existing deployment. Recreating `sim` restarts its ROS stack and local maps; it
loads the adapter's exploration support. The overlay enables
`SWARMDECK_MGG_ENABLED=1`, builds a pinned MGG image, and starts one planner/PCI per
configured robot. MGG stays idle until Explore is pressed.

The sidecar shares the simulator's network namespace. The peer launcher selects
a fresh mission and ROS domain; the direct legacy overlay uses domain 42. The
isolated test overlays share sim's IPC namespace with peers and MGG, using the
large-data SHM profile for local delivery and retaining UDP for remote hosts.
publication at 2 Hz. It also projects the depth camera at
2 Hz, sampling every fourth pixel, to observe ground inside the elevated
LiDAR’s blind region. Camera extrinsics come from the same platform table
as the simulated sensor. No synthetic floor is inserted. Missing historical TF
suppresses the observation. Odometry waits in a bounded ten-message queue
for up to one simulated second for its matching TF, avoiding callback-order
races without substituting a newer pose.
voxels and the same platform-specific collision and terrain limits.

PCI's forward bootstrap is disabled (`bootstrap_distance=0`);
exploration waits for actual mapped geometry. Each planner maintains its own
graph and merges the others' roadmaps into it (below).

### Roadmap sharing

Every planner publishes its global roadmap on the shared `/mgg/graphs` topic
and merges the other planners' roadmaps from it, so a robot does not re-explore
what another already covered. A roadmap is merged only with a transform from
the sender's planning frame (`robot_N/odom`) into the receiver's, never an
assumed identity: `deploy/mgg/robot_poses.py` publishes those transforms on
`/robot_N/mgg/neighbour_transforms` (MGG `neighbour_pose_source: topic`), and
MGG drops a roadmap whose transform is missing or older than
`neighbour_transform_ttl_sec` (5 s). `robot_poses.py` stops publishing a
transform once either robot's placement has not been refreshed for 3 s (no map
authority, or no paired ground truth and odometry), and before every plan MGG
quarantines a merged roadmap whose transform is no longer current: its edges
are cut and its vertices take no part in linking, expansion or search until a
current transform joins it again. The source is selected with
`--robot-poses` in `scripts/sim-up` (`ROBOT_POSES=` for `make up-sim`,
`SWARMDECK_ROBOT_POSES` in the `mgg` service):

- `cslam` (default, and the only source on hardware): C-SLAM's inter-robot
  estimate, from the peers' map authorities. Two robots in the same map
  component give `inv(T_component_planning of ours) @ T_component_planning of
  theirs`. **Consequence:** the simulation keeps inter-robot closures off by
  default (`SWARMDECK_INTER_ROBOT_CLOSURES=false`), so with `cslam` the
  planners share nothing until C-SLAM links two robots into one component.
- `ground_truth` (simulation only): the ARGoS bridge's `/robot_N/ground_truth`
  paired with `/robot_N/odom` of the same tick places every odometry frame in
  the world, so the planners share from the start.

`robot_poses.py` logs once per neighbour when it has no transform
(`no transform to robot_1 (not in the same C-SLAM map component yet)`) and once
when it gains one (`sharing roadmaps with robot_1`); MGG logs
`Swarm Graph Merge: Connected with robot N` and `roadmap update from robot N`.

Roadmaps are exchanged at ground height: the sender lowers its vertices by its
driving height and the receiver raises them by its own, so a Spot's roadmap
lands at a Bunker's driving height. The receiver does not take over an edge
that exceeds its own step and grade limits (a Spot's 0.30 m step is not a
Bunker's). Merged vertices follow the transform when it moves them by more than
5 cm, and all their edges are judged again where they now stand. A neighbour
whose roadmap no longer holds a vertex it sent, or holds it elsewhere in its
own frame, restarted (a map reset restarts its planner): what was merged from
its old run is cut out and its new roadmap merged afresh. All planners must run
the same MGG revision: an MGG from before roadmap sharing sends driving height,
not ground height.
A merged peer's frontier is re-checked only when the robot's new local graph
comes within `update_radius` of it; the others are left to their owner. When
the owner stops marking a vertex as a frontier, its next broadcast demotes it
here too.
MGG's communication range (15 m between the robots' latest positions) still
applies.

On hardware, `deploy/mgg/hardware.launch.py` takes the planner's robot id from
the robot's position in `SWARMDECK_PEER_NAMES` (the merge drops a roadmap with
its own id) and accepts only `cslam`. Each robot's `/mgg/graphs` and the peers'
`map_authority` stay on that robot's own DDS domain until the peer bridge
relays them, so hardware robots do not share roadmaps yet.

### Roadmap rebuild

MGG rebuilds its global graph from the robot's own trajectory. It reads the
keyframes from `graph_solution.json` in the robot's peer root. The C-SLAM bridge
already writes that file, so SwarmDeck needs no change.

- **When:** on start, when the graph holds only its seed, or when neither the
  robot's pose nor a new exploration path can reach the graph. A graph that still
  reaches the robot is kept.
- **Home:** vertex 0 is the home keyframe.
- **Edges:** the robot drove the trajectory, so a driven edge treats unobserved
  space as passable. Every other check is kept: ground, slope, cross slope,
  footprint plane, observed ground ahead and known obstacles in the robot's box.
- **Tipped keyframes:** a keyframe where the robot tipped past its
  `max_inclination` is left out.
- **Frontiers:** the robot's own frontiers are lost with the old graph. Merged
  neighbour roadmaps come back with their next broadcast. The first failed global
  search after a rebuild that dropped frontiers answers no path, not exploration
  complete, so PCI retries. A later failed search is exploration complete, as
  before.
- **Rate limit:** each trigger rebuilds at most once per 10 s
  (`roadmap_rebuild.min_interval_s`), and not again on the same trajectory and
  map.

Each rebuild logs one line, `global graph rebuilt from N keyframes (...)`.
Every objective answer is now logged with the objective, the robot and the goal,
for example `objective RETURN_HOME route (robot at 4.50, 0.00; goal 0.00, 0.00,
0.07): ...`. The old `objective route:` and `objective refused:` lines are gone.

Known limitations:

- A mapped peer robot on the track can split the chain. Home is then out of reach.
- Spot's planning box does not fit under low overhangs that Spot walked under.
  The chain breaks there.

MGG forgets a goal-exploration target when it restarts. While SwarmDeck explores
toward a goal, it sets the target again once the restarted MGG's
`planner_config_state` (a greater `incarnation`) shows it without one: the
target is reconciled against MGG's published configuration, not against the
service's availability (`adapters/exploration_target.py`; see
[drone scout](drone-scout.md) for the reconciler).

### Route-end clearance

An exploration or global route ends where the robot can turn: MGG checks a
vertical cylinder at each candidate end for occupied voxels. For a ground robot
its radius is the turning radius (`0.5 × hypot(size.x, size.y)`), plus 0.05 m of
arrival slack, plus `PlanningParams.viewpoint_clearance_margin` (default 0.1 m).
An aerial robot keeps its inscribed radius (`0.5 × min(size.x, size.y)`) plus the
margin. Simulation leaves the margin at 0.1 m for every platform. With it, a
Bunker needs 0.79 m, a Scout Mini 0.57 m and a Spot 0.75 m.

- **Pull back:** a path is shortened to its last clear vertex when it has one.
- **Prefer clear:** a path with no clear vertex is dropped while some other path
  ends clear, even one with less gain.
- **Reservations:** another robot's reservation is checked where each candidate
  actually ends. A branch whose only gain lies inside a reservation is never
  pursued, not even through a clear prefix.
- **Near or gainless ends are not clear:** a clear end within `reach_distance`
  of the robot, or on a path that leads to no gain, does not count as clear.
- **Fallback:** when no path ends clear (for example a passage narrower than twice
  that radius), MGG chooses exactly as before, so exploration never stalls where it
  used to continue. A robot may then enter a corridor too narrow to end in. Each
  such end is logged as a WARN "... ends without viewpoint clearance ..." with a
  running count; count these lines to see how often the fallback runs.
- **No path when a path goes nowhere:** when the best path ends within
  `reach_distance` (0.3 m) of the robot, or leads to no gain, MGG sends no path.
  The answer is no path, not exploration complete, so PCI retries. The round
  counts as a low-gain round, which leads to global repositioning. A robot with no
  room to turn departs instead, as when boxed in.

Limits: the check sees only obstacles already in the planner map. In simulation
the Nav2 footprint critic guards the fallback case; hardware does not have that
critic yet.

### Slopes and turns

- **Cross-slope limit (hard):** a ground edge whose sideways slope, relative to
  its own direction, exceeds `PlanningParams.max_cross_slope` is refused,
  including on the global roadmap. A ramp driven along its axis reads 0 and stays
  open. Simulation sets 18 degrees for Bunker and Scout Mini and 12 degrees for
  Spot (`deploy/mgg/fleet.launch.py`); hardware keeps MGG's 18 degree default
  unless `exploration.planner.max_cross_slope_deg` is set in the robot config.
- **No sharp turns on slopes (preference):** exploration paths may turn more than
  45 degrees only where the ground slopes less than 8 degrees.
- **Room to turn (preference):** a turn over 45 degrees needs the robot's
  circumscribed circle clear of mapped obstacles.
- Both preferences are enforced through path selection and the shortcut: a
  bounded search (at most 100,000 states) looks for a compliant route to each
  frontier with gain before falling back to the old choice. Each fallback is
  logged as a warning that says whether the search was capped, completed or not
  run.
- **Every route is turn-checked:** return home, navigate and global
  repositioning routes follow the same two rules as exploration paths. A
  non-compliant route is replaced by the cheapest compliant one between the same
  vertices when the bounded search finds it; otherwise it is kept with a warning.
- **Unknown slope counts as steep:** where the planner cannot measure the ground
  slope at a turn, the turn is refused as one on a slope.
- **Footprint ground plane (hard):** along every edge, at most every 0.2 m and
  on short edges too, MGG fits a plane to all map cells under the robot's
  footprint. The edge is refused when that plane tilts past
  `PlanningParams.max_footprint_tilt` (radians), or when a cell lies further than
  `PlanningParams.max_footprint_step` (metres) from it. This catches rock piles
  that the centre-line and side-line checks miss. Both limits are 0 (off) in MGG.
- **Cell rise (hard):** `PlanningParams.max_footprint_cell_rise` (metres)
  refuses an edge where two neighbouring ground cells under the footprint differ
  in height by more. It is 0 (off) in MGG. SwarmDeck sets it so that a robot
  never drives over a rise it cannot climb: a Bunker or Scout Mini takes what
  its steepest grade (`max_inclination`, 27°) rises over a 0.2 m cell plus the
  0.05 m step its body climbs (`RobotSpec.max_step_height`), 0.152 m; Spot
  0.25 m, below its leg step. The rock a Scout tipped on in `fleet6-integ4-r1`
  stepped 0.15–0.16 m between its edge cells and the floor's; the recorded
  SubT ramps under a driving Bunker step up to 0.143 m.
- **Observed ground only (hard):** a ground robot never drives or turns onto
  ground it has not observed. At every point of an edge, at least
  `PlanningParams.min_observed_ground_fraction` (default 0.75, 0 = off) of the
  cells under the leading half of the footprint must have observed ground.
  Roadmap edges are checked in both directions. A turn in place needs the same
  fraction under the turning circle, and no column of the circle wholly
  unobserved. This keeps a robot off a ledge over an unseen drop. On sparse maps
  the robot waits for the ground to be seen before it drives on.
- **Boxed-in departure:** a robot with no room to turn where it stands drives
  straight out along its heading, ahead first, then in reverse when
  `PlanningParams.departure_reverse_allowed` is true (MGG's default). MGG checks
  the robot's own rectangle, turned to its heading, and ignores the cells it
  stands on. When no straight departure exists, the robot may first turn a
  little, up to 30 degrees in 5 degree steps. It stops at the first pose at least
  0.5 m out with room to turn, at most 2 m. With no such departure the request
  answers no path, which is retryable; a boxed-in robot is never reported as
  exploration complete.
- **Turn onto a forward path:** a forward path that sets off behind the robot
  is certified for the turn on the spot the controller makes onto it (room to
  turn and the footprint swept through the turn), not for backing out. Only a
  path MGG marks reverse may set off with either end of the body leading.
  Where the robot has no room to turn it backs out along its own track to the
  first place it can, but, unless it was reported blocked, only to reach a
  candidate behind it, more than a body length off, that it has no room to
  turn to; with nowhere to go it stands and reports why (MGG `40c5a14`).
- **Standing on refused terrain:** a stopped robot with somewhere to go,
  every way to it refused at its certificate for refused terrain under the
  footprint (`footprint_on_refused_terrain`; a way refused for its turn does
  not count against that), finds the
  same every cycle. MGG treats that as the executor's report that the robot
  did not move (next item): it backs the robot out along its own track,
  certified against the map as any way back is, and while exploring keeps
  away from the spot. Once for a spot: within a back-out's reach (three
  body lengths) of a spot remembered in the last five minutes it is not
  backed out again, so a robot sent on into the same ground stands there
  and its route ends as one with no way on. The local plan event says so
  (`stands_on_refused_terrain`) and names the ground (`candidate_refusals.
  terrain`: each column's verdict, where it lies from the robot, where along
  the path its footprint met it). Before, it stood: mid-ramp 173 s, among
  rocks 182 s, and from 551 s to the end of a fleet run (2026-11-14).
- **Not moving as commanded:** MGG's map has 0.2 m cells, so a lip under
  that (5 to 14 cm planks at the foot of SubT's ramp) reads as floor, and the
  simulated Bunker, a box, cannot push a corner onto one. The local executor
  compares what the robot was sent (after the fence) with its odometry over
  2 s; with less than a quarter of the commanded turn and of the commanded
  travel it gives the path up and reports `LocalPathFeedback` state
  `BLOCKED` (`adapters/local_execution.py`, `CommandedMotion`); Nav2's
  progress checker and the route watchdog, when they stop a level robot, are
  reported the same way. MGG then
  backs the robot out along its own track, more than its length, and while
  exploring keeps its paths a body's radius from that spot for five minutes
  (the newest 32 spots; after that it may be tried again, so a report where
  nothing holds the robot does not close a tunnel for good). One spot per
  place it jams: a new spot replaces every remembered one within a body
  length and a turning radius of it, the spots its straight drive out could
  not keep a turning radius from; one per map cell, the spots a Bunker left
  every 0.5 to 1 m astride a rail refused that drive both ways in 1137 of
  1383 cycles (fleet6-integ13, 2026-11-22). The way back
  along its own track is the way the robot came: a zone or spot it stands
  in refuses that only if it would end nearer the centre than it started.
  Held to leaving straight away from the centre, as any other path is, the
  way back was refused for the zone's whole life wherever its first step
  came any nearer the centre: a spot's 300 s where the robot had settled or
  crept past the reported spot (fleet6-integ1-r1 robot_3, which backed out
  the cycle its spot was forgotten), and a tilt zone's 600 s where an
  aborted tilt retreat had left the robot 0.18 m beside its track, 0.18 m
  from the centre: the 0.22 m back onto its track passed 4 cm nearer it
  (integ2 robot_1, 165 to 718 s). An operator's
  route (Navigate, Return Home) is not held away from them. A way back that
  does not move the robot either is not tried again. Before, Nav2's progress
  checker took 20 s, counted no turn, and the same path was planned again:
  fleet6-base-r1 robot_0 stood 16.6 minutes there (2026-11-14).
- **Driven ground:** ground the robot has driven stays traversable unless
  something now stands where its body was. MGG sweeps the body, less a map cell
  each side, turned along the segment, as every other body check is. Swept as
  a map-aligned box, a Bunker driving along its map's y axis had its length
  laid across a 1.7 m SubT passage: 0.25 m off the middle its own track read
  as occupied, so every edge out of its pose and its way back were refused
  (`fleet6-base-r1`, 2026-11-14; MGG test
  `BacksOutBesideAWallWhicheverWayTheMapIsTurned`). The single-robot spot
  configs spawn facing along that passage, so they did not show it.
  The whole physical body is also swept, against everything occupied but the
  cells where the body, when it drove there, met what the map then held; on
  its own track (the way back) the whole body is swept at the heading it drove
  there, not turned along the segment: turned along a 6 cm first segment
  where the robot had slid sideways, a tilted Bunker's body lay across SubT's
  crosswise passage and its way back was refused for 995 s
  (`fleet6-integ9-r1`, 2026-11-20; MGG test
  `ItsWayBackIsCheckedAtTheHeadingItDroveThere`). Occupied cells inside the
  robot's own body where it stands are excused while it stands there: they are
  its own returns or the ground it rests on; tilted in that passage, cells
  there that turned occupied after it stopped refused every way back (MGG test
  `WhatTheMapHoldsInsideItsStandingBodyDoesNotHoldItThere`). The terrain
  under the footprint is judged the same way: on its own track a pose the
  robot's body has already rested on, at the heading it drove there and with
  its measured tilt then (from odometry) within `max_footprint_tilt`, is not
  refused for the terrain under the footprint, unless that ground has changed
  since by more than `max_footprint_step` (a pit or rise on the track is still
  refused; so is a pose where it stood tilted past the limit). Turned along
  the 0.13 m first segment of its way back, a Bunker's footprint met the raised
  side of SubT's V-floored dead-end tube and every way back was refused for
  821 s (`fleet6-integ11-r2` robot_1; MGG tests
  `ItsWayBackOverWhereItRestedIsNotRefusedForTheTerrain`,
  `WhereItRestedTiltedPastTheLimitItsWayBackIsStillChecked`,
  `GroundThatChangedOnItsTrackSinceItRestedThereIsStillRefused`). The reverse
  controller (`FollowReversePath`) does not check the costmap, so MGG is the
  check that applies.
- **Other robots' bodies in the local map:** returns that fell inside another
  robot's reported body (within 1.1 m of the position SwarmDeck's peer
  coordination reports at 5 Hz on `/<robot>/mgg/local_planner/peer_positions`,
  from 0.1 m under its base up) are kept while it stands there and forgotten
  (unknown, for the next scans to see) once it has moved more than a body
  length away. A ray passing over a body's top never clears it: the last
  robot out of the hangar kept the faces of the four that had stood before it
  as walls across its way (`fleet6-integ9-r1`, 2026-11-20; MGG test
  `AReportedBodyIsKeptWhileItStandsAndForgottenOnceItHasMovedOn`).
- **Boxed in:** a completed local search that admits no edge out of where the
  robot stands reports `boxed_in` (status reason `…: boxed_in`, `local_plan`
  event `blocked_cause`), whatever the robot was looking for. It used to
  report `no_gain` while exploring, which the global planner reads as
  exhausted ground. Nothing hands over on `boxed_in` yet.
- **Standing start:** a lidar does not see the ground just under the robot.
  While the keyframe trajectory shows a ground robot still at its start, cells
  with no ground found in a disk of `hanging_root_edge_length_max` around its
  first pose count as observed ground. Ground found far below still counts as a
  drop. Without a keyframe trajectory this does not apply.
- **Measured tilt at the robot:** where the slope at the robot's own position is
  unknown, MGG uses the tilt from its odometry, if that is below 8 degrees.
- **Gain from the lidar:** a ground robot's gain rays start at its lidar,
  `SensorParams.<sensor>.mount_height` over the ground under the viewpoint
  (simulation: base height + lidar height, Bunker 0.72 m, Scout 0.4525 m, Spot
  0.97 m; 0 keeps rays at the viewpoint). There is no height cap: the old 0.8 m
  `gain_max_height_above_ground` existed only because the planner grid carved
  few rays and left explored air unknown, which the full per-keyframe carve now
  fixes. Aerial robots are unchanged.
- **Ramp crests:** a short gap in observed ground (at most 3 cells) between
  two observed cells at a drivable grade counts as ground, unless observed free
  space lies 0.3 to 5 m below it. A path end on a measured slope above 8 degrees
  needs no turning room itself, but must have a vertex with room to turn
  within 2 m back along its path; the robot descends in steps of at most 2 m.
- **Heading preference (scoring):** path scoring prefers the robot's current
  heading, with `PlanningParams.path_direction_penalty` 1.0 (MGG's default;
  hardware sets it too). An exploration target overrides the heading with the
  bearing to the target.
- **Expected plan cost:** about +10 to 25 ms per plan from the footprint check.

Simulation sets these limits per platform (`deploy/mgg/fleet.launch.py`):

| Platform | `max_inclination` | `max_cross_slope` | `max_footprint_tilt` | `max_footprint_step` | `departure_reverse_allowed` |
| --- | --- | --- | --- | --- | --- |
| Scout Mini | 27° | 18° | 25° | 0.08 m | true |
| Bunker | 27° | 18° | 20° | 0.10 m | true |
| Spot | 30° | 12° | 25° | 0.25 m | true |

Every platform keeps MGG's defaults for `viewpoint_clearance_margin` (0.1 m)
and `min_observed_ground_fraction` (0.75). `max_footprint_cell_rise` is
0.152 m for the Scout Mini and the Bunker and 0.25 m for Spot (Cell rise,
above).

On the SubT maps, the Bunker limits keep all of the ramp and refuse both run-5
rocks. The Scout limits keep 99% of the ramp and refuse the Bunker's run-5 rock
on long edges. No Scout limits refuse the Scout's run-5 rock without closing the
ramp. Spot may cross rock faces. Every simulated platform reverses through the
sim Nav2 DWB (`min_vel_x` -0.15).

The planner and PCI both use `reach_distance` 0.3 m, MGG's default; SwarmDeck
sets it on neither, so they agree. That agreement also relies on MGG's
`bistro.yaml`, the planner's base parameters in the MGG image, not setting it;
`test_planner_and_pci_share_mgg_default_reach` checks only SwarmDeck's overrides.
It must stay at least the sim Nav2 `xy_goal_tolerance` (0.25 m), and every
platform sets `reverse_exit_max_length` 6 m (MGG's default);
`test_sim_reverse_departures_match_the_controller` checks both and the DWB
reversing.

Hardware keeps MGG's defaults unless the robot config sets
`exploration.planner.max_footprint_tilt_deg`, `max_footprint_step_m` or
`departure_reverse_allowed`; set the last to false for a robot whose controller
cannot reverse.

## ROS 2 hardware

Hardware must run the MGG image built from the pinned `swarmdeck` branch. A
workspace built from upstream `902e868` is incompatible with the adapter
lifecycle. Build the image from the repository root, or use the equivalent image
built by the robot-local deployment profiles:

```bash
docker build -f deploy/docker/Dockerfile.mgg -t swarmdeck-mgg:local .
```

The Dockerfile checks out `MGG_REV` from that branch and builds `mgg_ros` and
`mgg_pci`; the planner offers only the `mola_snapshot` map backend. For development outside
the image, build the same pinned source; do not launch an upstream workspace. Exploration uses standard Trigger and Path
messages in the adapter. The opt-in `planning.backend: mgg` objective interface
also requires matching generated `mgg_msgs` in the adapter, including
`PlanObjective` and `RefineObjectiveRoute`. Rebuild the simulation, mapping and
ROS 2 adapter images together with MGG when that interface changes.

The checked-in Spot and Aslan vendor-stack profiles enable exploration without
enabling that objective interface. Before enabling MGG Navigate/Home on either,
build and source a matching `mgg_msgs` overlay in its adapter runtime; the
vendor image alone does not supply this contract.

The supplied image launches `deploy/mgg/robot.launch.py`. Configure it with the
real topic and frame names; the equivalent direct launch inside a patched and
sourced workspace is:

```bash
ros2 launch deploy/mgg/robot.launch.py \
  odom:=/lio_sam/mapping/odometry cloud:=/ouster/points \
  params:=/absolute/path/to/spot-site-mgg.yaml use_sim_time:=false
```

The parameter file must target `/**/mggplanner_node` and describe the robot's
collision size, sensor extrinsics, ground clearance, and site's allowed planning
bounds. The upstream foot-bot demo parameters are not hardware calibration.
in another frame. `odom.child_frame_id` must resolve into that frame through TF.
Use `base_frame:=...` to select the chassis when the odometry child names a
sensor frame. Use `tf:=... tf_static:=...` if the robot has nonstandard TF topics. Use an actual
sensor cloud with correct extrinsics, not an accumulated global cloud whose
origin no longer describes individual LiDAR rays.

Add to the ROS 2 adapter YAML and restart the adapter:

```yaml
exploration:
  enabled: true
  namespace: /spot_0/mgg
  frame: map
```

ROS 1 adapters do not advertise exploration. Hardware deployment must validate
its navigation action, TF, planner parameters, and actual stopping behavior;
unit tests and a container build do not establish physical-robot performance.

### Robot-local deployment

The ROS 2 deployment profiles for **Botman, Aslan, Spot, and Asimov** include
an `mgg` service. Each robot builds and runs its own pinned MGG image; the
operator computer does not run their planners. `make deploy ROBOT=botman`
(and `aslan`, `spot`, or `asimov`) includes this service in the normal deployment.
It maps while idle and starts navigation only when Fleet → Explore is pressed.
Scout/TARS's ROS 1 deployment is unchanged.

The sidecar joins the robot's existing ROS domain over host networking, using
standard ROS messages/services between its Jazzy runtime and the Humble adapter.
It consumes the raw Ouster cloud on the Bunkers/Spot and the Mid-360 cloud on
Asimov. Registered or accumulated SLAM clouds must not replace these inputs:
the sensor-frame origin is required for correct free-space raycasting.

`hardware.launch.py` reads the same adapter YAML as the robot adapter. It uses
`base_frame` explicitly when resolving timestamped poses: SuperOdometry and
LIO-SAM odometry child-frame names do not necessarily describe the robot body.
Aligned depth and CameraInfo use the hardware's existing optical-frame TF;
16-bit millimetre and 32-bit metre depth are supported. Both sensor streams
are limited to 2 Hz; depth is sampled every fourth pixel. No synthetic camera
transform or floor is added on hardware.

The shared planner defaults are in `deploy/mgg/config/hardware.yaml` (500
vertices, a 20-degree slope limit, no shared graphs). Each adapter YAML supplies
its nominal body height, existing footprint and local planning bounds under
`exploration.planner`. These bounds default to ±60 m in the robot's map frame;
set them to the actual site and check the body envelope and sensor calibration
before field use. Spot still requires its usual claim, power and standing
state; Explore does not perform those body actions.

Validation covers launch configuration, ROS sensor projection, frame selection,
and adapter start/stop behavior. A Humble adapter also passed start, path delivery and stop checks against
native Jazzy PCI in isolated Docker containers. Physical driving and the
robot’s actual sensor/TF connectivity still need an on-robot check; these
tests do not establish that a particular hardware deployment is ready to move.

## Navigate, return home, and terrain

Navigate and Return Home retain a complete graph route to the requested
destination. The grid planner refines only the next local section (8 m by
default), and the indexed terrain query validates that section before the
controller follows it. Reaching a local endpoint advances the retained route;
it does not complete the operator's command. The displayed global route and
requested destination remain fixed while local sections advance. Arrival is
reported only after the final section reaches the requested endpoint.

For a Navigate destination outside existing topology, the graph may include a
tentative connection toward that destination. It supplies a global direction,
not free-space or ground evidence. The robot must pass the same local terrain,
body, and obstacle checks as each section becomes relevant. Unknown distant
terrain therefore need not invalidate the entire request before motion starts.
Local grid repair stays within the current section; it does not replace a
long graph route with a full-distance grid search.

When the indexed terrain validation of a Navigate or Home section fails only
because its tail is unmeasured (unknown occupancy, ground or roughness not yet
observed, or the provisional connector bound), the planner returns the
validated prefix as the executable section: it ends on measured support, makes
at least `partial_route_min_progress_m` of progress, and carries a
continuation so the next section is refined on arrival as more floor is
measured. Occupied space, steps, drops, clearance, roughness and geofence
findings anywhere in the section still fail it closed. The adapter ends the
objective after three consecutive validated sections that bring the closest
planned endpoint no nearer to the goal (`PREFIX_NO_PROGRESS_LIMIT` in
`adapters/objective_planning.py`), with the reason
`MGG objective route came no closer to its goal`.

Continuation retains the exact goal in the stable planning frame. Transforming
the UI goal happens before planning; the final path is compared in that same
frame. Route tokens, mission/component authority, and current map checks fence
continuations, and cancellation invalidates outstanding work.

A Navigate goal where this robot's map has no ground, but another robot's
merged roadmap passes within 1.5 m in xy, is attached to that roadmap: the
other robot drove there, which is the evidence of traversable ground. The goal
keeps its x and y (the route still ends on it) and takes that vertex's height;
the link is refused only through space this robot's map knows to be occupied.
The route then follows the other robot's edges, which the shortcut leaves in
place, and the local controller follows it while the robot maps its own way. A
segment the controller cannot pass ends the navigation with the controller's
reason, like any other obstruction (after the usual
`controller_replan_max_attempts` replans for a no-progress failure).

Graph poses use driving height, while UI goals use navigation-base height.
An unsupported tentative goal inherits the preceding graph pose's driving
height before local sections are clipped. This avoids interpolating between
different height conventions and inventing a step. Local terrain projection
still resolves the floor as the robot approaches the destination.

The ARGoS Jolt stand-ins are rigid bodies. Bunker and Scout climb what their
native bodies climb, 0.05 m; the pose-changing step helper that lifted them over
0.15 m was removed on 2026-10-07. Spot keeps its native bounded lift, planned to
0.30 m. This is not wheel suspension or articulated leg dynamics.
The low proximity obstacle band remains conservative so Spot can see Scout;
automatic navigation may avoid some physically traversable low obstacles.

MGG uses the same platform step limits when testing projected edges. Ground
probes can cross unobserved air to find known occupied floor, without inserting
synthetic ground. Missing support retains the existing graph height instead of
turning the `-1` sentinel into an artificial upward jump. The root uses the same
collision-box offset as projected vertices even inside the sensor blind spot;
MOLA's sensor-derived connector limits are described above. The
simulation fleet gives each explicit Navigate/Home grid refinement a 2000 ms
deadline. Refinement is local even when the destination is much farther away.
The terrain service reports geometric steps and surface roughness separately;
MGG applies the platform step limit and its own roughness limit to those metrics.
This remains a deadline, not a promised route. Exploration
keeps its shorter graph-search budget, and hardware retains its configured MGG
default unless a site profile overrides it. The traversal lifecycle and external
path execution live in MGG's `ros2` branch at the pinned commit (see
[interface checked](#interface-checked)); advance `MGG_REV` and
rebuild every MGG and message image together when the planner changes.
External execution leaves movement failure and its
bounded replacement budget to the robot controller boundary. Empty or
near-endpoint planner results remain waiting work and use the bounded retry
schedule described above. A stopped session cannot publish a late planner
result.

**Return home** is per robot. The simulation adapter records its first complete,
fallback. The server keeps this robot-local position and converts through the
current fleet alignment when issuing the normal navigation command. Home is
not a teleport or automatic emergency behavior. The button waits for valid home
telemetry and navigation capability; physical adapters that do not report
`home_pose` leave it disabled. Restarting the simulation adapter records a new
home; keep the server and simulation in the same run when resetting map frames.

With MGG, **Return home** routes to the home the adapter sends: the home keyframe
expressed through the current map correction (`T_navigation_home`), so the route
ends within 1 mm of it and still matches after C-SLAM corrections. MGG falls back
to its first roadmap vertex only for a non-finite goal. A goal on a floor above
the robot's altitude is found by searching up to `max_goal_ground_rise` (6 m) above
the goal as well as below it. A robot whose body touches a wall may leave along a
centre-line-checked link to the nearest roadmap vertex; that link serves only the
current route and is never stored, shared or reused.

A ground robot is guided home over the ground the fleet has driven: every
robot's trail (a point every 2 m, with its height) joined into one graph. These
rules keep that route drivable:

- To a goal on its own trail (home) the robot goes back over its own trail;
  over the other robots' trails only when its own gives no route. Ground it
  has driven needs no terrain proof, another robot's does: a Scout Mini sent
  home the shorter way over a Bunker's trail stood in a passage it had never
  driven with every way on refused.
- Trail points are joined only on one level (within 1.5 m in height), so the
  route never jumps between floors that lie one above the other.
- A Navigate route never passes through a no-go zone. Where a zone lies across the only
  trail, MGG answers `BLOCKED` ("the route enters a no-go zone") instead of a
  route its local planner would refuse; with another driven way round, it takes
  that.
- **A Return Home route may cross tilt no-go zones laid before the Home.** A
  robot sent home is given no terrain zone the adapter knew when its Home
  began (`MggObjectivePlanning.home_generation`, from the Home's claim until a
  newer goal replaces it; a new Home starts again): its route home is the
  shortest over the trails, through such a zone where one lies on it, whether
  or not there is a way round. It crosses under the live tilt guard (25°
  recoverable, 30° terminal) and the local planner's terrain certification;
  the zone stays in force for every other robot. A zone laid during the Home,
  its own trip or another robot's, is given to it as before, and so is an
  earlier zone it trips at again. (A zone across the only way home refused every
  route home of 10 robots in `fleet6-integ12-r2` to `fleet6-integ14-r2`; none
  came home, 7 failing 11–93 s after the command with "no way on for 10 s: …
  no_goal".) A judgement call flagged to the operator: zones are planning
  memory of where a robot tripped, and a robot left out for good is the worse
  outcome.
- A Navigate or Return Home whose planner has reported no way on (blocked, or
  no target) for 10 s with the robot standing fails, with the planner's reason
  (`adapters/local_execution.py`, `NO_WAY_ON_S`). The 10 s do not run while
  another ground robot, of any id, is within 5 m in front of it
  (`adapters/peer_separation.py`, `robot_in_front`): that robot may move, and
  a robot given way to must wait out the other's back-out. Exploration,
  drones and a route behind another robot keep the 120 s idle timeout.
- The goal of a ground robot's Return Home follows the home keyframe: once a
  map correction has moved it 0.1 m in the planning frame, the route is
  continued to where it is now (`MggObjectivePlanning._follow_home`), so the
  robot ends where the map places home, not where odometry drifted to.

`tools/subt_home_bench.py` measures Return Home from nine places of the SubT
world ([exploration score](exploration-score.md)).

**Departure first (older MGG only).** MGG at the exploration v2 lane head
never answers `DEPARTURE_FIRST`: a robot with no room to turn backs out under
its local planner, and `PlanObjective` answers only `SUCCEEDED`,
`CONTINUE_ROUTE` or a refusal. The status value 5 stays reserved in
`PlanObjective.srv`, and the adapter keeps the handling below for an MGG from
before that change. Such an MGG, from a narrow endpoint where a Navigate or
Return Home route starts with a turn the robot has no room for, answers
`DEPARTURE_FIRST` instead of `SUCCEEDED`: `path` is a validated leg from the
robot to a refuge where it can turn, and `reason` says why, for example
`reverse to refuge first: 1.8 m; then request the objective again`. The
adapter (`adapters/objective_planning.py`) handles it as follows:

- The map identity is checked as for a route; a mismatch is stale, as today.
- The leg must start within `planning.departure_start_tolerance_m` (0.35 m,
  MGG's stored-exit gate: `reach_distance` plus 0.05 m) of the robot's pose in
  the planning frame. It need not end at the goal. A leg starting farther away,
  or no current pose, fails the objective.
- The leg goes to the controller as any route does, with reversing allowed
  (the sim DWB's `min_vel_x` is -0.15). The peer separation monitor, the tilt
  guard and tilt retreat apply to it. The adapter logs
  `objective: departing to refuge first (<reason>)`.
- It is neither completion nor a failed attempt. At the refuge the objective
  stays active and is requested again at once, with no backoff and no
  controller attempt spent.
- A failed leg takes the normal controller recovery: a no-progress or
  peer-stop failure replans the objective; any other failure ends it.
- An objective may take at most 2 legs. A third `DEPARTURE_FIRST` fails it with
  `MGG asked for a third departure leg; at most 2 per objective (<reason>)`.
- Any other unknown status remains a failure.

The adapter reads the constant with a fallback to 5, so it works with
`mgg_msgs` from before the constant existed. Simulation allows reverse
departures for Spot, Bunker and Scout (`departure_reverse_allowed`), with the
reverse exit capped at `reverse_exit_max_length` 6 m. MGG's `reach_distance`
(0.3 m) stays at least the Nav2 `xy_goal_tolerance` (0.25 m), so a leg the
controller calls reached is one MGG takes as reached. `tests/deployment/test_mgg_launch.py`
checks both.

Regression checks include adapter/backend tests and `adapters/test/ros/mgg_contract_smoke.py` against native PCI
in an isolated ROS domain with an inert navigation sink.

Run the native PCI test without robot access:

```bash
docker run --rm --network none -e ROS_DOMAIN_ID=173 \
  -e FASTDDS_BUILTIN_TRANSPORTS=UDPv4 -v "$PWD:/workspace:ro" -w /workspace \
  --entrypoint bash swarmdeck-mgg:local -lc '
    source /opt/ros/jazzy/setup.bash
    source /opt/mgg/ros2/install/setup.bash
    export PYTHONPATH=/workspace:"$PYTHONPATH"
    python3 adapters/test/ros/mgg_contract_smoke.py'
```

Completion and repeated-stall outcomes are tested with native PCI and controlled
planner responses; a full Bistro coverage run is not part of that short
regression. Live Bistro results are in the [acceptance log](acceptance-log.md).

### Recoverable terrain trips: fleet no-go zones

A recoverable tilt-limit, rising-tilt/no-progress or tilted-controller-recovery
failure records the trip position before MGG is asked to replan (in
simulation, the bridge records it for every goal that fails on tilt, from the
pose at the failure; see the tilt retreat below). A terminal tilt
still stops exploration, but its position is recorded first: run 9's robot_2
re-tripped 1.1 m from an unrecorded terminal trip 103 s later. Generic
no-progress failures do not label terrain.

The zone's centre is under the base, so every way out of the trip departs the
zone outward, back over the driven track included. A centre placed ahead along
the chassis heading (run 9's fix for a robot that stood 0.5 m from an earlier
trip's centre) trapped a robot that tipped while reversing: the rock was behind
it, so the only outward way led back over it (2026-10-21 single-Bunker trials).

A trip within **1 m** (3-D, in the shared frame) of any robot's active zone adds
no zone. Run 9 added a copy on every re-alert of a robot still tilted in place,
for example three copies of (16.49, −62.04). The existing zone keeps its
original expiry.

The adapter retains each centre for **10 minutes**, publishes it to every
participating adapter on `/swarmdeck/terrain_exclusions`, and projects it into
each ground robot's own planning frame (a drone's planner gets none: it flies
over where a ground robot tipped; nor does a robot sent home get those laid
before its Home, see Return Home
above). Surveyed deployment transforms bridge unmerged
components; without a survey, only robots in the same verified map component can
share a centre. Missing transforms are skipped with a warning, never guessed.
Altitude is retained so a trip on one floor does not exclude another floor.

MGG integration contract (requires the matching MGG no-go consumer):

- `/<robot>/mgg/no_go_zones`: `geometry_msgs/PoseArray`, reliable transient-local
  depth 1. Header frame is the robot's configured planning frame. Position is the
  disc centre; orientation is ignored.
- A message **replaces** the entire current set. Empty arrays remove expired
  zones. SwarmDeck republishes on a set/transform change or expiry, even when
  exploration is stopped; MGG must not give these latched zones a short peer TTL.
- `no_go_radius_m` is an MGG parameter, default **1.5 m**, which
  `deploy/mgg/robot.launch.py` pins (`NO_GO_RADIUS_M`). The consumer must block
  traversal through these discs, as it does peer bodies, not merely discount
  frontier gain or reject endpoints. The older `coordination_exclusions` input
  only affects selection and is deliberately not used for terrain hazards.
- **One radius for every zone.** The run-9 diagnosis asked for a smaller radius
  (0.8–1.0 m) for "tilt rising" alerts than for trips. This contract cannot
  carry one: MGG 57ab402 reads only `position.x/y` of each pose and applies
  `no_go_radius_m` to all of them, through one `mgg::NoGoZones` reach. Nor can
  several smaller discs stand in for one large one: a robot inside overlapping
  discs must move away from every centre at once, which can leave it no way out.
  So SwarmDeck publishes every zone, rising or trip, with MGG's single radius,
  and relies on the forward centre and de-duplication above. A per-zone radius
  needs an MGG change: a per-centre reach in `NoGoZones` (departure, edge
  blocking and `setNoGoDiscs`), and a radius in the message. For example, a
  second topic `no_go_zones_small` with its own `no_go_small_radius_m`, which
  keeps this contract as is.

TTL transport uses host wall time (bounded to 600 s on receipt); keep adapter
host clocks synchronized. The receiver uses monotonic time after receipt. A
report received before authority is retained until its receipt-time expiry and
projected when authority becomes available. A transient authority gap holds only
previously valid projections, bounded by that same TTL; a disconnected or
unsurveyed robot cannot be promised terrain protection. This is planning memory, not a replacement for
the live tilt guard or controller collision checking.

### Tilt retreat: backing out along the robot's own track

**Operator decision (2026-09-27): "Back out automatically."** A ground robot
that tilts past its recoverable limit (`tilt_limit_deg`, 25° by default) backs
out by itself, slowly, retracing its own recent track, instead of waiting inside
its own no-go zone. At the SubT hangar gate (diag-gate), a Scout tilted to 27°
on the rubble apron: the zone blocked its way ahead, MGG refused a straight
reverse on the first 0.25 m (cross-slope 25.4° > 18°), and it waited 600 s for
the zone to expire, then retripped at once.

The logic is ROS-free in `adapters/tilt_retreat.py`; only the simulation bridge
wires it today.

**Operator decision (2026-09-27): "Trust its own track."** The retreat moves
only along a track the robot drove forward, level (below `tilt_limit_deg`),
moments earlier. Along that track it does **not** apply these checks:

- the tilt limit itself: it moves while the tilt is above `tilt_limit_deg`;
- MGG's map-based terrain checks: cross-slope, footprint plane (tilt and
  residual) and step/cell rise. The robot just drove that ground level, which
  is better evidence than the map; MGG refused the gate reverse on
  cross-slope for exactly this ground.

It still enforces these checks:

- **peers:** a peer body within 0.8 m of the next crumb, from the fresh peer
  poses peer coordination already receives (surveyed deployments only);
- **no-go zones:** every active zone published to the robot's MGG except the
  one zone that stands for this trip (see below), for both the track and the
  robot's actual motion;
- **staying on its track:** the trust covers only the track itself. More
  than 0.25 m from it, the retreat aborts. The retreat starts where the
  robot's coast from its trip ends: the ground up to 0.5 m straight ahead of
  where it began, along the heading it began at, is its track, and the tilt it
  reaches there is the trip's, so it backs to where it began. stallfix-r2's
  Bunker tripped at 1 m/s and was 0.39 m further on at the first tick; the
  retreat aborted with nothing retraced, MGG led it on out of its zone into a
  dead-end alcove, and the zone across the alcove's mouth held it there for
  the last 7 minutes. tilttrap-r1's (first build) slid 4 cm further up a rock
  from 26° to 28°: the retreat held still on the rise, aborted, and the robot
  stayed perched at 28° for 9 minutes;
- **worsening tilt:** more than 2° above the worst of the tilt at the start,
  the tilt reached while still coasting on, and the highest tilt its own track
  was driven at (each crumb keeps it). Above that the robot holds still (zero
  velocity); the retreat aborts only once the tilt has stayed up for 0.6 s, so
  a momentary spike or rocking passes. drone-r3 robot_0's retreat aborted on a
  10° to 13° rise in its first 3 cm, over a track it had driven at up to
  15.6°. Trimming the track (below, or after a retreat) drops the tilt of the
  ground it discards with it, so only the remaining track counts;
- **the terminal tilt limit** (30° by default), which stays terminal;
- **odometry freshness and continuity:** pose and attitude arrive together
  from each `odom -> base_link` TF as one timestamped sample. A sample older
  than 0.5 s stops the retreat, and so does a jump over 0.5 m between two
  consecutive samples. A sample is published to the retreat only together
  with its continuity check, so no tick steers on an unchecked one. Motion is
  never renewed from an unchanged sample: each non-zero command needs a sample
  newer than the one that authorized the previous command, since the body has
  been moving since. A tick without one publishes a zero Twist (a hold) and
  advances nothing, until fresh odometry arrives or the sample goes stale at
  0.5 s. With TF at 10 Hz or faster, each 5 Hz tick nominally has a new one;
- **forward-driven track only:** it never follows a stretch the robot drove in
  reverse off its track. Reversing back over its own forward track (within
  0.15 m of it) trims the track back to that point instead, so rocking in place
  keeps the ground driven forward behind it. drone-r3 robot_0 rocked 0.15 m for
  20 s and was left 0.18 m of track.

Details:

- **Breadcrumbs.** The bridge records one crumb per 0.1 m of travel, over the
  last 5 m, only while the tilt is below `tilt_limit_deg`. Each crumb keeps
  the robot's heading and whether it drove forward to reach it. Continuity is
  judged on every sample, of any tilt and during a retreat too. A jump over
  0.5 m between consecutive samples restarts the track, and so does a level
  pose more than 0.5 m from the last crumb (a stretch driven past the limit).
  A jump during a retreat also stops it. The crumbs backed over are dropped
  afterwards.
- **Trigger.** The tilt guard's recoverable limit failure (`tilt N° past
  the M° limit (...); replanning`) below the terminal limit, during exploration
  or a navigate/return-home goal. Also (diag-run13 §2) a stalled Nav2
  controller, 104 (patience exceeded), 105 (failed to make progress) or 106
  (no valid control), with roll or pitch above 8°: the tilted recovery whose
  zone at the robot's own pose left run 13's off-2 Scout without an admissible
  end for 527 s. Its trip is recorded first, and the retreat is the same:
  admission, stops, breadcrumbs, and only this trip's zone exempt; the zone
  stays for every other purpose. Rising-tilt cancellations (`tilt rising …
  without progress`) also trigger this retreat: run 14's off-1 robot_1 stalled
  at the hangar hazard after a 13° rise. Like the tilted-controller retreat,
  success requires actual XY clearance beyond its own zone's reach, or the
  2 m bound gives a **bounded** outcome. Admission and stops are unchanged,
  including refusal of a recent track driven in reverse.
  The terminal form, other tilted Nav2 failures (103, for one), and a
  lost-monitoring latch keep their existing behaviour.
- **Refusals** (logged as `no tilt retreat: <why>`, existing behaviour
  otherwise):
  - no planner owns the goal's recovery, or its movement attempts are spent;
  - the zone set is unavailable: unreadable in the odometry frame, or nothing
    projected yet (an empty projection, by contrast, means no zones);
  - the odometry sample is stale;
  - no recorded track, or the robot stands more than 0.5 m from its newest
    crumb;
  - the newest stretch was driven in reverse;
  - the robot's heading differs from its last crumb's by more than 30°;
  - the track enters another no-go zone at once;
  - two retreats already started within 1.5 m of this start (for the life of
    the adapter).
- **Motion.** Reverse at 0.15 m/s in the robot's own frame, pure-pursuit
  steering along the crumbs backwards (0.25 m lookahead, curvature at most
  1 /m), for at most 2.0 m of track, stopping where the robot had reversed
  earlier. Commands go straight to `cmd_vel`, never
  through Nav2, whose costmap and critics refuse a tilted start. Motion runs on
  the adapter's 5 Hz state tick. A 20 Hz watchdog on the ROS timer applies the
  freshness and continuity stops between ticks, so a TF dropout stops the robot
  at the first check once the sample is 0.5 s old: nominally 0.55 s after the
  last TF, or 0.7 s by the state tick if the ROS timer stalls.
- **No-go zones.** These are the centres TerrainExclusions projects into the
  robot's planning frame (`{robot}/odom`, the frame the retreat steers in). A
  zone counts as entered within `no_go_reach_m` (2.2 m) of its centre, the
  same reach the adapter uses to judge a robot inside a zone. Exactly one zone
  is exempt, named when the trip is recorded, before the retreat starts
  (`TerrainExclusions.last_trip_zone`): the zone the trip added, or, when the
  trip was within `DUPLICATE_ZONE_M` (1 m) of existing zones and added none,
  the single nearest of them. Every other zone is enforced, however near. A
  path standing inside a zone may only move away from its centre, as MGG's
  start-zone exemption allows. The remaining path is checked before starting
  and on every tick, so a zone published meanwhile counts too. The motion is
  checked too: before each command is sent, the current pose and the command
  driven for 0.3 s (one tick plus margin) are checked by the same rules. The
  retreat stops before entering, at the last point outside.
- **Outcomes** (logged `tilt retreat <outcome>: <reason>; retraced D m, tilt
  A° -> B°`):
  - **succeeded:** tilt at most 15° after at least 0.3 m of track, or the start
    of its forward-driven track reached below `tilt_limit_deg`. A retreat
    begun by rising tilt or a tilted 104, 105 or 106 also needs enough track
    retraced to stand beyond `no_go_reach_m` (2.2 m: the 1.5 m radius plus MGG's planning
    footprint) of its own zone's centre, and the robot's own position must be
    that far from it (it may track up to 0.25 m off its crumbs; short of that
    it keeps reversing within the same bounds), logged `…, clear of its own
    no-go zone`: at 11° the 0.3 m rule alone left run 13's Scout where MGG finds no
    admissible end. When the 2.0 m bound comes first, the outcome is
    **bounded**.
  - **bounded:** stopped at the 2.0 m bound, or at another zone's boundary,
    below `tilt_limit_deg`. The planner replans from there as after a success.
  - **aborted** (stop, zero velocity):
    - such a stop still at or above the limit;
    - the start of the track reached still past the limit;
    - worsening tilt;
    - no progress along the track for 3 s;
    - contact, where a bridge reports it (the simulation bridge does not);
    - a peer;
    - 20 s in all;
    - stale or jumping odometry, or an unavailable zone set;
    - more than 0.25 m off its recorded track;
    - the track coming to lie ahead of the robot.

    The robot is then left stopped, waiting in its no-go zone as before.
    `nav_failure_reason` gains `; tilt retreat aborted: <reason>`, which
    re-raises the navigation alert.
  - **terminal:** a tilt at or beyond the terminal limit. This is the existing
    terminal failure (`tilt N° exceeds the M° terminal limit during the tilt
    retreat`), set before the outcome is visible to a planner: exploration
    stops **EXPLORE BLOCKED**, and a navigate goal fails.
- **The trip.** The bridge records the terrain trip for every goal that fails
  on tilt (exploration, navigate, return home), once. It uses the pose
  captured at the failure, before the retreat moves the robot, so the planner
  avoids the spot. Exploration does not record it again; hardware bridges keep
  exploration's own record. Exploration and the objective planner share one
  TerrainExclusions.
- **Afterwards.** Exploration and navigate-goal recovery hold their
  replacement plan while the retreat runs, each check restarting the 15-second
  replacement window. Then they request a fresh plan from where the robot
  stopped, which counts as one movement attempt against the existing budget.
  A planner that ends first (exploration blocked or stopped, a navigate goal
  failed) stops the retreat with a zero Twist before reporting that outcome.
- **Zone escape** (drone-r3 robot_0). Exploration may be waiting in the bounded
  no-go windows with MGG still finding no path. When a window ends and the robot
  stands within reach of its own zone in force (its last trip zone, or one of its
  own wedge exclusions), the bridge backs it out along its track as above, with
  no zone exempt. It may only move away from its own zone's centre. It succeeds
  once clear of that zone's reach, otherwise it ends at the 2 m bound or the
  track's end. It is logged `zone escape: …`, or `no zone escape: <why>` with no
  motion. The per-spot cap of two retreats applies. MGG's next retry plans from
  where it stopped, and a path arriving meanwhile supersedes it.
- **Operator.** Any new command (stop, cancel, drive, a new goal) ends the
  retreat at once, logged as `tilt retreat stopped: superseded by a new
  command`, without an alert. The robot reports mode `recover` while backing
  out.
- **Scope.** Ground robots only; an aerial platform (a spec with `flight`)
  gets no breadcrumbs and never retreats. The ROS 1 and ROS 2 hardware bridges
  are not wired yet and keep the existing behaviour.

Timers are wall-clock (monotonic); at a low simulation
real-time factor the 20 s and 3 s bounds cover less simulated motion. The
timing figures above (0.55 s, 0.7 s, one 5 Hz tick) are nominal scheduling
bounds, not guarantees: the watchdog skips a busy lock; the motion tick waits
for it. A stalled executor or state loop delays both further.

### Planner-grid freshness

MGG now selects `<peer>/planning/mola` through the existing `map.mola.peer_root`
parameter, for simulation and hardware. That product is independent of the
archival metric map under `<peer>/mola`: its own immutable SDMGRID1 artifacts,
source and atomic index are published while pose-correction re-carves run in the
background. The bridge advertises the fast product's exact revision and source
stamp, at a 0.25 s authority cadence. See `mola-runtime.md` for retention, epoch
fencing, resource bounds and coupled deployment requirements. A cold start still
needs its first complete carve; the latency improvement applies once an
accumulator exists.

Fleet terrain reports are retained before mapping authority arrives, with expiry
fixed at receipt. A brief authority gap holds the last valid projected discs
until their original TTL; an authoritative mission/participant/frame change
revalidates them. Trips without a finite altitude are not recorded.
