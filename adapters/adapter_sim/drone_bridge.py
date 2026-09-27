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

    def __init__(
        self, node, robot_id, http_url, platform=None, *, fleet_cfg=None, **kwargs
    ):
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
