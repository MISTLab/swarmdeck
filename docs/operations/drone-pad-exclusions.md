# Drone-pad no-go zones

`fleet.drone.pad_exclusion_enabled` defaults to `true`. Ground robots get
every drone's pad as an MGG no-go zone. A drone gets every *other* drone's pad,
never its own, for its landing sites only (return-persist, review r0 #2): it
never lands on another robot's pad, its owner there or not. The drone's
adapter keeps those zones out of MGG (`no_go_discs` stays empty, so its
overflight and exploration are unchanged) and refuses any landing site within
them (`DroneBridge._on_another_robots_pad`), for a landing away from home, a
critical landing, a home site and an operator Land; a site taken during a
landing stops its descent (`landing_site_taken`). A drone's reach is the other
drone's take-off clearance plus its own footprint radius
(`drone_pads.landing_reach`: 1.755 + 0.354 = 2.109 m for two SubT drones). A
lone drone gets nothing. Set the switch to `false` to withdraw every zone,
landing ones included. `configs/5robot_subt_drone.yaml` enables it
explicitly.

The fleet server owns pad placement. In simulation, configured drone start
poses are known pads immediately, even before the drone connects or maps merge.
On hardware, the drone's live Home is used only after its component and optimizer
match the ground robot's. Different solution clocks from the same optimizer are
accepted, as for live replica frames; this avoids losing protection while one
product lags. A different component, optimizer or mission withdraws the zone.
A transform update reprojects the pad through the component frame without an
empty replacement. The last linked Home remains protected when the drone or
ground authority is stale or disconnected. Epoch/mission/component/optimizer
changes and explicit resets invalidate the old link; new linked authority can
establish a new one.

An operator may instead mark a pad in a named ground robot's navigation frame:

```yaml
fleet:
  drone:
    pad_exclusion_enabled: true
map:
  drone_pads:
    - drone_id: robot_4
      robot_id: robot_0
      frame: robot_0/odom
      center: [-3.5, -4.0, 0.0] # metres in that navigation frame, NOT UI/world
```

The drone must be configured or registered with a known drone platform. The
mark takes precedence over its automatic Home for that robot. Other ground
robots receive the mark after their components/optimizers link to the marking
robot's. There is no UI marker editor in this change. Treat marks as surveyed
navigation-frame coordinates, not coordinates to reuse after changing the
physical meaning of that frame. Explicit reset suspends marks in that robot's
frame and raises a re-mark alert; edit the entry or reload config to restore it.
Simulation start pads do not depend on mapping resets.

## Geometry

Numbers are derived from `spawn_fleet.RobotSpec`, `FlightSpec`,
`MGG_SIZE_EXTENSION_M`, and `landing_ground.takeoff_clearance_radius`.
Session `takeoff_height_m` overrides are respected.

The SubT drone's clearance is `1.2 + 0.5 - (0.125 - 0.080) + 0.1 = 1.755 m`.
Ground planning dimensions include MGG's 0.05 m size extension on each full
length/width, then the half-diagonal is added to the clearance:

| Ground platform | Planning length × width (m) | Half-diagonal (m) | Pad reach (m) |
| --- | --- | --- | --- |
| Bunker | 1.073 × 0.828 | 0.677664 | 2.432664 |
| Scout Mini | 0.662 × 0.630 | 0.456931 | 2.211931 |
| Spot | 1.150 × 0.550 | 0.637377 | 2.392377 |

The amber no-go circles in both maps show each ground platform's centre-line
reach. Different platforms can therefore show concentric circles around one
pad. Circles are reprojected using the same raster/live frame as the robot.

## Transport and planning

Only capable adapters receive pads: ROS 2 adapters advertise `pad_exclusions`
after constructing their terrain/pad publisher. Normal delivery requires the
switch enabled and a configured/registered drone. A previously protected
capable adapter still receives one empty withdrawal when disabled or removed.
Every capable adapter also receives one current set on hello (empty when no pad
applies), because it may retain protection unknown to this server process.
Failed delivery is retried until successful; subsequent ticks do not repeat it.
Retry alerts are cleared for robots excluded from pad service.
Unexpected pad messages cannot tear down legacy ROS 1 sessions.

The server sends a whole-set `pad_exclusions` websocket message with `frame`,
`authority`, and `zones` (`drone_id`, XYZ `center`, `radius_m`). An empty set
withdraws all pads. Hardware-derived projections carry the recipient's exact
mission/component/optimizer/epoch and the original navigation transform.
Adapters reproject the original component-space placement with their current
matrix, even while exploration is inactive. Staleness and matrix/clock-only
changes never withdraw protection; real identity/epoch changes or resets do. Known simulation and
explicit local marks can be applied without mapping authority.

The adapter publishes reliable, transient-local `geometry_msgs/PoseArray`
(depth 1) on `/<robot>/mgg/no_go_discs`:

- `header.frame_id`: exact MGG planning frame;
- `pose.position.x/y`: disc centre in metres;
- **`pose.position.z`: already body-inflated centre-line reach, NOT altitude**;
- orientation: unused.

MGG adds no further body inflation to this topic. Each message replaces only
its own complete set. The existing `no_go_zones` topic, its 1.5 m global radius,
terrain TTL, body inflation and retry policy are unchanged. This requires the
companion MGG `pad-nogo` change; update the MGG pin only after review.

One disc represents each pad. Multiple small discs arranged around a pad are
unsafe: requiring outward motion from every containing disc can trap a robot
at their centre. A robot already inside the single pad disc may plan or retreat
monotonically outward; outside robots cannot plan into it. Tilt retreat uses
the pad's individual reach and never exempts it as the trip's own terrain zone.
Static collision/tilt/peer safety checks are unchanged.

If MGG still has no path while a robot is inside a pad, the normal bounded
no-go retry window batch is followed by an actual PCI stop and a 10/20/40/60 s
pause (capped at 60 s), then a new start after the stop is acknowledged. The
server raises “robot_N is inside the drone pad zone and has no way out yet;
retrying” after the first exhausted batch, and clears it on exit or Stop.
Operator Stop/cancel or a new goal always retires these retries. A missing or
failed service acknowledgement remains a normal control-link failure, not
permission to resume. Outside pads, terrain-only waits still end at their
existing terminal retry cap.

This prevents an exclusion-induced permanent retry deadlock, not physical
immobility: walls, blocked tracks or several independent overlapping hazards
can still leave no admissible outward route. Those waits remain visible and
cancellable; a safety constraint is never dropped to manufacture an exit.
