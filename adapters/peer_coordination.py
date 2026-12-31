"""Optional ROS peer exploration reservations over verified map authorities."""

from dataclasses import asdict
import json
import math
import time

import numpy as np

from autonomy.contracts import KeyframeId
from autonomy.coordination import (
    CompletionTracker,
    ExplorationReport,
    Intention,
    LeaseArbiter,
)
from adapters.cbf_avoidance import PeerKinematics
from adapters.mapping_authority import (
    accepts_authority_update,
    authority_for_frame,
    get_mapping_authority,
    planning_frame,
    shared_subscription,
    transform_change_squared,
)
from adapters.mesh_transport import PeerTransport


def deployment_transform(pose):
    """Deployment-from-map transform of a surveyed start pose, or None."""
    if not isinstance(pose, dict):
        return None
    try:
        x, y = float(pose["x"]), float(pose["y"])
        yaw = float(pose.get("yaw", 0.0))
    except (KeyError, TypeError, ValueError):
        return None
    if not all(math.isfinite(v) for v in (x, y, yaw)):
        return None
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array(
        [[c, -s, 0.0, x], [s, c, 0.0, y], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]]
    )


def deployment_z(pose):
    """A surveyed start pose's height, 0 without one: the deployment frame
    is placed in x, y and yaw only, so heights are carried with it."""
    try:
        z = float(pose.get("z", 0.0)) if isinstance(pose, dict) else 0.0
    except (TypeError, ValueError):
        return 0.0
    return z if math.isfinite(z) else 0.0


DEFAULT_RESERVATION_SETTLE_S = 0.5


def reservation_settle_s(value):
    """The configured settle interval, within LeaseArbiter's 0 to 5 s."""
    try:
        parsed = float(value)
    except (TypeError, ValueError, OverflowError):
        return DEFAULT_RESERVATION_SETTLE_S
    if not math.isfinite(parsed):
        return DEFAULT_RESERVATION_SETTLE_S
    return min(5.0, max(0.0, parsed))


class PeerCoordinator:
    """Nonblocking reservation API used by MggExploration's command arbiter.

    reserve(plan, generation) -> granted/pending/rejected
    release(generation) and tick() are idempotent. Missing/stale authority rejects
    spatial assignment; independent MGG remains available with this feature off.
    """

    def __init__(self, bridge, config):
        from std_msgs.msg import String
        from geometry_msgs.msg import Pose, PoseArray

        self.bridge, self.msg_type = bridge, String
        self.mapping_authority = get_mapping_authority(bridge)
        self.frame = planning_frame(bridge)
        configured_frame = str(config.get("frame") or "").lstrip("/")
        if configured_frame and configured_frame != self.frame:
            raise ValueError(
                "peer coordination frame must match the configured MGG planning frame"
            )
        self.pose_type, self.exclusions_type = Pose, PoseArray
        self.clock = time.monotonic
        self.authority, self.raw_authority, self.received_at = None, None, 0.0
        self.arbiter = None
        self.token, self.generation, self.invalid_token = None, -1, None
        self.invalid_token_reason = None
        self.last_decision_reason = "unassigned"
        self.decisions = {"granted": 0, "conflict": 0, "pending": 0}
        self.reservation_transform = None
        self.reservation_signature = None
        # What the reservation was granted on, kept only to log what a
        # material map correction moved (_log_material_correction).
        self.reservation_route = None
        self.last_publish = 0.0
        self.radius = float(config.get("reservation_radius_m", 2.0))
        # How long a new claim waits to hear conflicting peer claims before it
        # is granted. It must cover intention delivery between the robots; a
        # claim that arrives later still revokes the grant, but only after the
        # robot has started to move.
        self.settle_s = reservation_settle_s(config.get("reservation_settle_s"))
        # Leases are arbitrated inside one verified map component, so a fleet
        # whose robots each hold their own component (inter-robot closures off)
        # assigns no frontiers at all. A deployment that surveyed where every
        # robot starts can arbitrate in that shared frame instead. It is used
        # for reservations only, whose radius absorbs metres of drift; no map
        # geometry ever passes through it.
        self.deployment_from_map = deployment_transform(
            config.get("deployment_start_pose")
        )
        self.run_id, self.completion = None, None
        self.exhaustion_signature = None
        self.report_sequence, self.reported_at = 0, 0.0
        self.report_heads, self.report_components = {}, {}
        # Peer channels go through the fleet's transport: shared topics, or
        # the simulated mesh in the v2 architecture (adapters/mesh_transport.py).
        transport = getattr(bridge, "peer_transport", None)
        if not isinstance(transport, PeerTransport):
            transport = PeerTransport(bridge.node, bridge.id)
        self.report_publisher = transport.create_publisher(
            String, "exploration_reports", 20
        )
        self.report_subscription = transport.create_subscription(
            String, "exploration_reports", self.receive_report, 20
        )
        self.exclusions_publisher = bridge.node.create_publisher(
            PoseArray, f"/{bridge.id}/mgg/coordination_exclusions", 5
        )
        # The other robots' positions for MGG's local map, which keeps the
        # returns inside one's body while it stands there and forgets them
        # once it has moved on (LocalPlanningCore::setPeerBodies).
        self.peer_positions_publisher = bridge.node.create_publisher(
            PoseArray, f"/{bridge.id}/mgg/local_planner/peer_positions", 5
        )
        self.exclusions_at = 0.0
        self.publisher = transport.create_publisher(String, "intentions", 20)
        self.subscription = transport.create_subscription(
            String, "intentions", self.receive, 20
        )
        self.authority_subscription = shared_subscription(
            bridge.node, String, f"/{bridge.id}/map_authority", self.on_authority, 5
        )
        # Peer poses serve the separation monitor, CBF-QP, tilt retreat and landing safety.
        self.peer_positions = {}
        # Each peer's base_link height in the deployment frame, lifted by
        # its start pose's z (deployment_transform has none), when reported.
        self.peer_heights = {}
        # Full kinematics stored in the received frame (deployment or component):
        # robot_id -> dict(x, y, z, vx, vy, vz, yaw, radius_m, is_aerial,
        #                  cooperative, seen, frame, component_id)
        self.peer_kinematics_raw = {}
        self.peer_component_positions = {}
        self.deployment_z = deployment_z(config.get("deployment_start_pose"))
        self.peer_pose_at = 0.0
        # Always subscribe/publish peer_poses: uses deployment frame when a
        # surveyed deployment_start_pose exists (sim), else shared C-SLAM
        # component frame once map authority is available (real hardware).
        self.peer_pose_publisher = transport.create_publisher(String, "peer_poses", 20)
        self.peer_pose_subscription = transport.create_subscription(
            String, "peer_poses", self.receive_peer_pose, 20
        )
        # Local-odom-frame 3D peer kinematics stream (10 Hz JSON) for
        # out-of-process motion followers such as drone_path_follower.py.
        self.peer_kinematics_publisher = bridge.node.create_publisher(
            String, f"/{bridge.id}/mgg/peer_kinematics", 10
        )
        # Keep peer kinematics streaming at 10 Hz regardless of exploration timer cadence.
        create_timer = getattr(bridge.node, "create_timer", None)
        self._peer_kinematics_timer = (
            create_timer(0.1, self._kinematics_timer_tick)
            if callable(create_timer)
            else None
        )

    def publish(self, intention):
        if intention is not None:
            self.publisher.publish(
                self.msg_type(data=json.dumps(asdict(intention), allow_nan=False))
            )
            self.last_publish = self.clock()

    def on_authority(self, msg):
        try:
            if len(msg.data) > 32_768:
                return
            value = json.loads(msg.data)
            if value["robot_id"] != self.bridge.id:
                return
            frame = str(value["navigation_frame"]).lstrip("/")
            if frame != self.bridge.navigation_frame.lstrip("/"):
                return
            if not accepts_authority_update(
                value, self.raw_authority, self.mapping_authority.expected_mission
            ):
                return
            selected = authority_for_frame(value, self.frame)
            transform = selected["T_component_navigation"]
            if "solution_order" not in value:
                return
            component = value["component_id"]
            # What revokes a granted reservation is a correction of the robot's
            # own map, judged on the component transform. The deployment
            # transform also carries map-from-odometry drift, which moves a
            # target by centimetres and is no reason to stop a path (Spot lost
            # its reservation every 30 s to it, 2026-09-17).
            guard = transform
            if self.deployment_from_map is not None:
                map_from_planning = np.linalg.solve(
                    np.asarray(value["T_component_navigation"], dtype=float),
                    np.asarray(transform, dtype=float),
                )
                transform = (self.deployment_from_map @ map_from_planning).tolist()
                component = f"deployment:{value['mission_id']}"
            signature = (value["mission_id"], component)
            if self.authority:
                reservation_changed = (
                    self.token is not None
                    and self.reservation_transform is not None
                    and transform_change_squared(guard, self.reservation_transform)
                    > 0.01
                )
                component_changed = (
                    self.token is not None
                    and self.reservation_signature is not None
                    and signature != self.reservation_signature
                )
                if component_changed or reservation_changed:
                    self.invalid_token = self.token
                    self.invalid_token_reason = (
                        "map component changed"
                        if component_changed
                        else "material map correction"
                    )
                    if not component_changed:
                        self._log_material_correction(guard, transform, value)
                    self.release(self.generation)
            if self.arbiter is None or self.arbiter.session_id != value["mission_id"]:
                self.arbiter = LeaseArbiter(
                    self.bridge.id,
                    value["mission_id"],
                    set(value["participants"]),
                    clock=self.clock,
                    settle_s=self.settle_s,
                )
            self.arbiter.set_component(component)
            self.raw_authority = value
            self.authority = {
                **selected,
                "signature": signature,
                "T_component_navigation": transform,
                "reservation_guard": guard,
            }
            self.received_at = self.clock()
        except (ValueError, KeyError, TypeError):
            return

    def _log_material_correction(self, guard, transform, value):
        """Log what a material map correction moved; never alters the decision.

        The before/after guard transforms, how far the reserved target and
        the rest of the route (from the pose nearest the robot) moved in the
        reservation's own frame, the map revisions and the token. Run 12 lost
        12 reservations this way without a record of what moved.
        """
        try:
            route = self.reservation_route
            before = np.asarray(self.reservation_transform, dtype=float)
            after = np.asarray(guard, dtype=float)
            points = np.array(
                [[x, y, z, 1.0] for x, y, z in route["points"]], dtype=float
            )
            moved = np.linalg.norm(
                (np.asarray(transform, dtype=float) @ points.T)[:3]
                - (np.asarray(route["transform"], dtype=float) @ points.T)[:3],
                axis=0,
            )
            read = getattr(self.bridge, "_route_progress_pose", None)
            pose = read(route["frame"]) if callable(read) else None
            start = 0
            if pose is not None:
                here = np.array([float(pose["x"]), float(pose["y"])])
                start = int(np.argmin(np.linalg.norm(points[:, :2] - here, axis=1)))

            def revision(key):
                old, new = (
                    "n/a" if revision is None else revision
                    for revision in (route.get(key), value.get(key))
                )
                return f"{old} -> {new}"

            def matrix(values):
                return str((np.round(values, 4) + 0.0).tolist())  # no -0.0

            frame = (
                "deployment" if self.deployment_from_map is not None else "component"
            )
            change = transform_change_squared(after.tolist(), before.tolist())
            self.bridge.node.get_logger().info(
                f"[{self.bridge.id}] reservation invalidated by material map "
                f"correction: token {self.token}; "
                f"correction revision {revision('correction_revision')}, "
                f"mapping graph revision {revision('mapping_graph_revision')}; "
                f"guard change {change:.4f} > 0.01; "
                f"target moved {moved[-1]:.3f} m, remaining route moved up to "
                f"{moved[start:].max():.3f} m, in the {frame} frame; "
                f"guard before {matrix(before)}, guard after {matrix(after)}"
            )
        except Exception:
            # Diagnostics only: a missing logger or pose never changes the
            # invalidation that follows.
            return

    def receive(self, msg):
        if self.arbiter is None or len(msg.data) > 4096:
            return
        try:
            self.arbiter.receive(Intention(**json.loads(msg.data)))
        except (ValueError, KeyError, TypeError):
            return

    def reserve(self, plan, generation):
        token = (generation, plan.revision_ns)
        if token == self.invalid_token:
            self.last_decision_reason = f"reservation invalidated by {self.invalid_token_reason or 'map correction'}"
            return "rejected"
        if generation < self.generation:
            self.last_decision_reason = "stale exploration generation"
            return "rejected"
        if self.authority is None or self.clock() - self.received_at > 3.0:
            self.last_decision_reason = "map authority unavailable or stale"
            preserve = generation == self.generation and token == self.token
            self._release_lease(generation, preserve_binding=preserve)
            return "pending"
        if (
            plan.frame_id.lstrip("/") != self.authority["navigation_frame"].lstrip("/")
            or not plan.poses
        ):
            self.last_decision_reason = "path does not match verified map authority"
            return "rejected"
        if token != self.token or self.arbiter.local is None:
            self.release(generation)
            self.generation, self.token = generation, token
            final = plan.poses[-1]
            T = np.asarray(self.authority["T_component_navigation"])
            self.reservation_transform = self.authority["reservation_guard"]
            self.reservation_signature = self.authority["signature"]
            self.reservation_route = {
                "frame": plan.frame_id,
                "points": [(p.x, p.y, p.z) for p in plan.poses],
                "transform": self.authority["T_component_navigation"],
                "mapping_graph_revision": self.authority.get("mapping_graph_revision"),
                "correction_revision": self.authority.get("correction_revision"),
            }
            target = (T @ np.array([final.x, final.y, final.z, 1.0]))[:3]
            cost = sum(
                math.dist((a.x, a.y, a.z), (b.x, b.y, b.z))
                for a, b in zip(plan.poses, plan.poses[1:])
            )
            self.publish(self.arbiter.propose(target, radius_m=self.radius, cost=cost))
        self.tick()
        decision, winner = self.arbiter.decision_with_winner()
        result = {
            "granted": "granted",
            "pending": "pending",
            "conflict": "rejected",
            "expired": "pending",
            "unassigned": "pending",
        }[decision]
        self.decisions[decision if decision in self.decisions else "pending"] += 1
        if decision == "conflict":
            self.last_decision_reason = f"conflict won by {winner}"
        else:
            self.last_decision_reason = {
                "granted": "reservation granted",
                "pending": "reservation settling",
                "expired": "local reservation lease expired",
                "unassigned": "local reservation is unassigned",
            }[decision]
        return result

    def settle_remaining_s(self):
        """Seconds until the local claim may be granted, or None if not settling."""
        arbiter = self.arbiter
        if arbiter is None or arbiter.local is None:
            return None
        remaining = arbiter.proposed_at + arbiter.settle_s - self.clock()
        return remaining if remaining > 0.0 else None

    def publish_exclusions(self):
        message = self.exclusions_type()
        message.header.frame_id = self.frame
        if self.authority and self.arbiter and self.clock() - self.received_at <= 3.0:
            inverse = np.linalg.inv(self.authority["T_component_navigation"])
            local = self.arbiter.local
            for robot, (claim, expires) in self.arbiter.leases.items():
                if robot == self.bridge.id or expires <= self.clock():
                    continue
                if local and (claim.cost, robot) >= (local.cost, self.bridge.id):
                    continue
                xyz = inverse @ np.array([*claim.target, 1.0])
                pose = self.pose_type()
                pose.position.x, pose.position.y, pose.position.z = map(float, xyz[:3])
                pose.orientation.w = 1.0
                message.poses.append(pose)
        self.exclusions_publisher.publish(message)
        self.exclusions_at = self.clock()

    def receive_peer_pose(self, msg):
        try:
            if len(msg.data) > 1024:
                return
            value = json.loads(msg.data)
            robot, x, y = str(value["robot_id"]), float(value["x"]), float(value["y"])
            if (
                robot == self.bridge.id
                or not self.raw_authority
                or value["session_id"] != self.raw_authority["mission_id"]
                or robot not in self.raw_authority["participants"]
                or not (math.isfinite(x) and math.isfinite(y))
            ):
                return
            now = self.clock()
            frame_kind = str(value.get("frame") or "deployment")
            comp_id = value.get("component_id")
            z_raw = value.get("z")
            z_val = (
                float(z_raw)
                if isinstance(z_raw, (int, float)) and math.isfinite(z_raw)
                else None
            )
            if frame_kind == "component":
                if not comp_id or comp_id != self.raw_authority.get("component_id"):
                    return
                if not hasattr(self, "peer_component_positions"):
                    self.peer_component_positions = {}
                self.peer_component_positions[robot] = (
                    x,
                    y,
                    0.0 if z_val is None else z_val,
                    now,
                    str(comp_id),
                )
            else:
                self.peer_positions[robot] = (x, y, now)
                if z_val is not None:
                    self.peer_heights[robot] = z_val
                else:
                    self.peer_heights.pop(robot, None)

            if not hasattr(self, "peer_kinematics_raw"):
                self.peer_kinematics_raw = {}
            prev = self.peer_kinematics_raw.get(robot)

            def _opt_float(key, default=0.0):
                v = value.get(key)
                if isinstance(v, (int, float)) and math.isfinite(v):
                    return float(v)
                return default

            has_vel = (
                isinstance(value.get("vx"), (int, float))
                and isinstance(value.get("vy"), (int, float))
                and math.isfinite(value["vx"])
                and math.isfinite(value["vy"])
            )
            if has_vel:
                vx = float(value["vx"])
                vy = float(value["vy"])
                vz = _opt_float("vz", 0.0)
            elif (
                prev is not None
                and prev.get("frame") == frame_kind
                and 0.05 <= (now - prev["seen"]) <= 1.0
            ):
                dt = now - prev["seen"]
                vx = (x - prev["x"]) / dt
                vy = (y - prev["y"]) / dt
                vz = (
                    ((z_val - prev["z"]) / dt)
                    if (z_val is not None and prev.get("z") is not None)
                    else 0.0
                )
            else:
                vx, vy, vz = 0.0, 0.0, 0.0

            radius = _opt_float("radius", 0.48)
            if radius <= 0.05 or radius > 3.0:
                radius = 0.48
            self.peer_kinematics_raw[robot] = {
                "x": x,
                "y": y,
                "z": z_val,
                "vx": vx,
                "vy": vy,
                "vz": vz,
                "yaw": _opt_float("yaw", 0.0),
                "radius_m": radius,
                "is_aerial": bool(value.get("is_aerial", False)),
                "cooperative": bool(value.get("cooperative", False)),
                "seen": now,
                "frame": frame_kind,
                "component_id": str(comp_id) if comp_id else "",
            }
        except (ValueError, KeyError, TypeError):
            return

    def _component_from_map(self):
        raw = getattr(self, "raw_authority", None)
        if not raw or self.clock() - getattr(self, "received_at", 0.0) > 3.0:
            return None, None
        mat = raw.get("T_component_navigation")
        comp = raw.get("component_id")
        if mat is None or not comp:
            return None, None
        try:
            arr = np.asarray(mat, dtype=float)
            if arr.shape != (4, 4) or not np.all(np.isfinite(arr)):
                return None, None
            return arr, str(comp)
        except (TypeError, ValueError):
            return None, None

    def peer_positions_in_map(self):
        """Fresh peer positions in this robot's ``map_pose`` frame, as (x, y).

        The tilt retreat (adapters/tilt_retreat.py) stops for a peer near its
        track. Empty without a surveyed deployment transform or shared C-SLAM
        component.
        """
        return [(x, y) for x, y, _seen in self.peer_poses_in_map().values()]

    def peer_poses_in_map(self):
        """Fresh peer positions in this robot's ``map_pose`` frame, by robot.

        Each value is (x, y, received_at) on this coordinator's monotonic
        clock; the peer separation monitor (adapters/peer_separation.py)
        stops a route for them. Uses the surveyed deployment transform when
        present, otherwise falls back to the shared C-SLAM component frame.
        """
        now = self.clock()
        peers = {}
        if self.deployment_from_map is not None:
            map_from_deployment = np.linalg.inv(self.deployment_from_map)
            for robot, (x, y, seen) in list(self.peer_positions.items()):
                if now - seen > 3.0:
                    continue
                here = map_from_deployment @ np.array([x, y, 0.0, 1.0])
                peers[robot] = (float(here[0]), float(here[1]), float(seen))
            return peers

        comp_positions = getattr(self, "peer_component_positions", None)
        if not comp_positions:
            return peers
        t_comp_map, my_comp = self._component_from_map()
        if t_comp_map is None:
            return peers
        map_from_comp = np.linalg.inv(t_comp_map)
        for robot, (x, y, z, seen, comp_id) in list(comp_positions.items()):
            if now - seen > 3.0 or comp_id != my_comp:
                continue
            here = map_from_comp @ np.array([x, y, z, 1.0])
            peers[robot] = (float(here[0]), float(here[1]), float(seen))
        return peers

    def peer_kinematics_in_map(self) -> dict[str, PeerKinematics]:
        """Fresh 3D peer kinematics in ego's ``map_pose``/``odom`` frame.

        Positions are forward-propagated by ``clamp(now - seen, 0, 0.5 s)``
        using each peer's transformed velocity vector for zero-lag CBF-QP.
        """
        now = self.clock()
        raw_map = getattr(self, "peer_kinematics_raw", None)
        result: dict[str, PeerKinematics] = {}

        map_from_dep = (
            np.linalg.inv(self.deployment_from_map)
            if self.deployment_from_map is not None
            else None
        )
        t_comp_map, my_comp = self._component_from_map()
        map_from_comp = np.linalg.inv(t_comp_map) if t_comp_map is not None else None
        dep_z = float(getattr(self, "deployment_z", 0.0))

        if raw_map:
            for robot, item in list(raw_map.items()):
                age = now - float(item["seen"])
                if age > 3.0 or age < -0.5:
                    continue
                frame_kind = item.get("frame", "deployment")
                if frame_kind == "deployment":
                    if map_from_dep is None:
                        continue
                    tf_mat = map_from_dep
                    z_src = 0.0 if item["z"] is None else float(item["z"]) - dep_z
                    p_local = tf_mat @ np.array([item["x"], item["y"], 0.0, 1.0])
                    z_local = z_src
                elif frame_kind == "component":
                    if map_from_comp is None or item.get("component_id") != my_comp:
                        continue
                    tf_mat = map_from_comp
                    z_src = 0.0 if item["z"] is None else float(item["z"])
                    p_local = tf_mat @ np.array([item["x"], item["y"], z_src, 1.0])
                    z_local = float(p_local[2])
                else:
                    continue
                rot = tf_mat[:3, :3]
                v_local = rot @ np.array(
                    [item["vx"], item["vy"], item["vz"]], dtype=float
                )
                yaw_off = math.atan2(float(rot[1, 0]), float(rot[0, 0]))
                yaw_local = math.atan2(
                    math.sin(float(item["yaw"]) + yaw_off),
                    math.cos(float(item["yaw"]) + yaw_off),
                )
                lead = max(0.0, min(0.5, age))
                result[robot] = PeerKinematics(
                    robot_id=robot,
                    x=float(p_local[0]) + float(v_local[0]) * lead,
                    y=float(p_local[1]) + float(v_local[1]) * lead,
                    z=z_local + float(v_local[2]) * lead,
                    vx=float(v_local[0]),
                    vy=float(v_local[1]),
                    vz=float(v_local[2]),
                    yaw=yaw_local,
                    radius_m=float(item["radius_m"]),
                    is_aerial=bool(item["is_aerial"]),
                    cooperative=bool(item["cooperative"]),
                    stamp_s=float(item["seen"]),
                )
        else:
            # Fallback if a unit test directly populated coordinator.peer_positions.
            heights = getattr(self, "peer_heights", {})
            for robot, (x, y, seen) in self.peer_poses_in_map().items():
                z_val = heights.get(robot)
                result[robot] = PeerKinematics(
                    robot_id=robot,
                    x=x,
                    y=y,
                    z=(float(z_val) - dep_z) if z_val is not None else 0.0,
                    stamp_s=seen,
                )
        return result

    def _ego_kinematics_metadata(self, pose):
        """Return ``(vx, vy, vz, yaw, radius_m, is_aerial, cooperative)`` in ego map frame."""
        yaw = float(pose.get("yaw", 0.0)) if isinstance(pose, dict) else 0.0
        if not math.isfinite(yaw):
            yaw = 0.0
        vx = vy = vz = 0.0
        vel_fn = getattr(self.bridge, "linear_velocity", None)
        if callable(vel_fn):
            try:
                vel = vel_fn()
                if vel is not None and len(vel) >= 2:
                    vx, vy = float(vel[0]), float(vel[1])
                    vz = float(vel[2]) if len(vel) >= 3 else 0.0
            except Exception:
                vx = vy = vz = 0.0
        if not (math.isfinite(vx) and math.isfinite(vy) and math.isfinite(vz)):
            vx = vy = vz = 0.0

        radius = getattr(self.bridge, "cbf_radius_m", None)
        if not (
            isinstance(radius, (int, float)) and math.isfinite(radius) and radius > 0.05
        ):
            cfg_r = (getattr(self.bridge, "cfg", None) or {}).get("footprint_radius")
            if (
                isinstance(cfg_r, (int, float))
                and math.isfinite(cfg_r)
                and cfg_r > 0.05
            ):
                radius = float(cfg_r)
            else:
                radius = 0.48
        else:
            radius = float(radius)

        rtype = str(
            getattr(self.bridge, "robot_type", None)
            or (getattr(self.bridge, "cfg", None) or {}).get("robot_type")
            or ""
        ).lower()
        is_aerial = bool(getattr(self.bridge, "is_aerial", False)) or (
            rtype in {"drone", "quadrotor", "uav", "aerial"}
        )
        coop_fn = getattr(self.bridge, "is_cooperative_autonomy", None)
        if callable(coop_fn):
            cooperative = bool(coop_fn())
        else:
            cooperative = getattr(self.bridge, "nav_status", None) == "active"
        return vx, vy, vz, yaw, radius, is_aerial, cooperative

    def publish_peer_pose(self):
        """Broadcast this robot's position & velocity for the fleet's safety consumers."""
        self.peer_pose_at = self.clock()
        if self.peer_pose_publisher is None or not self.raw_authority:
            return
        fresh = self.clock() - self.received_at <= 3.0
        pose = getattr(self.bridge, "map_pose", None)
        try:
            pose = pose() if callable(pose) else None
            if not (fresh and pose is not None):
                return
            vx, vy, vz, yaw, radius, is_aerial, cooperative = (
                self._ego_kinematics_metadata(pose)
            )
            z_raw = pose.get("z")
            has_z = isinstance(z_raw, (int, float)) and math.isfinite(z_raw)
            z_local = float(z_raw) if has_z else 0.0

            if self.deployment_from_map is not None:
                tf_mat = self.deployment_from_map
                here = tf_mat @ np.array([float(pose["x"]), float(pose["y"]), 0.0, 1.0])
                if not np.all(np.isfinite(here)):
                    return
                rot = tf_mat[:3, :3]
                v_pub = rot @ np.array([vx, vy, vz], dtype=float)
                yaw_off = math.atan2(float(rot[1, 0]), float(rot[0, 0]))
                report = {
                    "robot_id": self.bridge.id,
                    "session_id": self.raw_authority["mission_id"],
                    "frame": "deployment",
                    "x": round(float(here[0]), 4),
                    "y": round(float(here[1]), 4),
                    "vx": round(float(v_pub[0]), 3),
                    "vy": round(float(v_pub[1]), 3),
                    "vz": round(float(v_pub[2]), 3),
                    "yaw": round(
                        math.atan2(math.sin(yaw + yaw_off), math.cos(yaw + yaw_off)), 4
                    ),
                    "radius": round(radius, 3),
                    "is_aerial": is_aerial,
                    "cooperative": cooperative,
                }
                if has_z:
                    report["z"] = round(z_local + self.deployment_z, 4)
            else:
                t_comp_map, comp_id = self._component_from_map()
                if t_comp_map is None:
                    return
                here = t_comp_map @ np.array(
                    [float(pose["x"]), float(pose["y"]), z_local, 1.0]
                )
                if not np.all(np.isfinite(here)):
                    return
                rot = t_comp_map[:3, :3]
                v_pub = rot @ np.array([vx, vy, vz], dtype=float)
                yaw_off = math.atan2(float(rot[1, 0]), float(rot[0, 0]))
                report = {
                    "robot_id": self.bridge.id,
                    "session_id": self.raw_authority["mission_id"],
                    "frame": "component",
                    "component_id": comp_id,
                    "x": round(float(here[0]), 4),
                    "y": round(float(here[1]), 4),
                    "z": round(float(here[2]), 4),
                    "vx": round(float(v_pub[0]), 3),
                    "vy": round(float(v_pub[1]), 3),
                    "vz": round(float(v_pub[2]), 3),
                    "yaw": round(
                        math.atan2(math.sin(yaw + yaw_off), math.cos(yaw + yaw_off)), 4
                    ),
                    "radius": round(radius, 3),
                    "is_aerial": is_aerial,
                    "cooperative": cooperative,
                }
            self.peer_pose_publisher.publish(
                self.msg_type(data=json.dumps(report, separators=(",", ":")))
            )
        except (KeyError, TypeError, ValueError):
            pass

    def publish_peer_positions(self):
        """Publish other robots' fresh positions for MGG's local map AND local 3D
        kinematics for out-of-process CBF-QP followers (e.g. drone_path_follower)."""
        message = self.exclusions_type()
        message.header.frame_id = f"{self.bridge.id}/odom"
        kin_peers = self.peer_kinematics_in_map()
        if kin_peers:
            for peer in kin_peers.values():
                pose = self.pose_type()
                pose.position.x, pose.position.y, pose.position.z = (
                    peer.x,
                    peer.y,
                    peer.z,
                )
                pose.orientation.w = 1.0
                message.poses.append(pose)
        else:
            for robot, (x, y, _seen) in self.peer_poses_in_map().items():
                z = self.peer_heights.get(robot)
                if z is None:
                    continue
                pose = self.pose_type()
                pose.position.x, pose.position.y = x, y
                pose.position.z = z - self.deployment_z
                pose.orientation.w = 1.0
                message.poses.append(pose)
        self.peer_positions_publisher.publish(message)

        kin_pub = getattr(self, "peer_kinematics_publisher", None)
        if kin_pub is not None:
            payload = {
                "frame_id": self.frame,
                "peers": [
                    {
                        "robot_id": p.robot_id,
                        "x": round(p.x, 4),
                        "y": round(p.y, 4),
                        "z": round(p.z, 4),
                        "vx": round(p.vx, 3),
                        "vy": round(p.vy, 3),
                        "vz": round(p.vz, 3),
                        "yaw": round(p.yaw, 4),
                        "radius": round(p.radius_m, 3),
                        "is_aerial": p.is_aerial,
                        "cooperative": p.cooperative,
                    }
                    for p in kin_peers.values()
                ],
            }
            kin_pub.publish(
                self.msg_type(data=json.dumps(payload, separators=(",", ":")))
            )

    def _kinematics_timer_tick(self):
        if self.clock() - self.peer_pose_at >= 0.095:
            self.publish_peer_pose()
            self.publish_peer_positions()

    def tick(self):
        if self.clock() - self.reported_at >= 1.0:
            self.report_progress()
        # 10 Hz peer kinematics stream for reciprocal CBF-QP and local map ghost clearing.
        if self.clock() - self.peer_pose_at >= 0.1:
            self.publish_peer_pose()
            self.publish_peer_positions()
        if self.clock() - self.exclusions_at >= 0.5:
            self.publish_exclusions()
        if self.arbiter is None or self.arbiter.local is None:
            return
        if self.clock() - self.received_at > 3.0:
            self._release_lease(self.generation, preserve_binding=True)
            return
        if self.clock() - self.last_publish >= 1.0:
            claim = self.arbiter.local
            self.publish(
                self.arbiter.propose(
                    claim.target, radius_m=claim.radius_m, cost=claim.cost
                )
            )

    def release(self, generation):
        self._release_lease(generation, preserve_binding=False)

    def _release_lease(self, generation, *, preserve_binding):
        if generation < self.generation:
            return
        if self.arbiter:
            self.publish(self.arbiter.release())
        if not preserve_binding:
            self.token = None
            self.reservation_transform = None
            self.reservation_signature = None
            self.reservation_route = None
        self.generation = max(self.generation, generation)

    def begin_run(self, run_id, participants):
        """Bind completion to one operator command, not the estimator lifetime."""
        self.run_id, self.completion = None, None
        self.exhaustion_signature = None
        self.report_heads, self.report_components = {}, {}
        if run_id is None:  # Legacy command: no evidence for fleet completion.
            return
        KeyframeId(self.bridge.id, run_id, 0)
        if (
            not isinstance(participants, list)
            or not participants
            or len(participants) > 256
        ):
            raise ValueError("Exploration participants must be a bounded robot list")
        for robot in participants:
            KeyframeId(robot, run_id, 0)
        if self.bridge.id not in participants or len(set(participants)) != len(
            participants
        ):
            raise ValueError(
                "Exploration participants must include this robot exactly once"
            )
        self.run_id = run_id
        self.completion = CompletionTracker(
            set(participants), clock=lambda: self.clock()
        )
        self.report_sequence = 0

    def receive_report(self, message):
        if (
            self.completion is None
            or self.authority is None
            or len(message.data) > 8192
        ):
            return
        try:
            value = json.loads(message.data)
            if (
                value["run_id"] != self.run_id
                or value["mission_id"] != self.authority["mission_id"]
                or set(value["participants"]) != self.completion.participants
            ):
                return
            robot, sequence = value["robot_id"], value["sequence"]
            if (
                type(sequence) is not int
                or sequence < 0
                or sequence <= self.report_heads.get(robot, -1)
            ):
                return
            if not isinstance(value["component_id"], str) or not value["component_id"]:
                return
            if (
                type(value["coverage_met"]) is not bool
                or type(value["active_assignments"]) is not int
            ):
                return
            report = ExplorationReport(
                robot,
                value["state"],
                value["active_assignments"],
                value["coverage_met"],
            )
            if self.completion.receive(report):
                self.report_heads[robot] = sequence
                self.report_components[robot] = value["component_id"]
        except (ValueError, TypeError, KeyError):
            return

    def report_progress(self):
        self.reported_at = self.clock()
        if self.completion is None or self.authority is None:
            return
        explorer = getattr(self.bridge, "exploration", None)
        status = getattr(explorer, "status", "idle")
        fresh = self.clock() - self.received_at <= 3.0
        signature = (
            self.authority["mission_id"],
            self.authority["component_id"],
            self.authority.get("correction_revision", 0),
        )
        if status != "locally_exhausted":
            self.exhaustion_signature = None
        elif self.exhaustion_signature is None:
            self.exhaustion_signature = signature
        exhausted = (
            status == "locally_exhausted" and self.exhaustion_signature == signature
        )
        state = (
            "locally_exhausted"
            if exhausted and fresh
            else (
                "exploring"
                if getattr(explorer, "active", False) and fresh
                else "waiting_for_map" if not fresh else "blocked"
            )
        )
        assignments = int(
            bool(
                getattr(explorer, "pending_plan", None)
                or getattr(explorer, "executing_plan", None)
                or (self.arbiter and self.arbiter.local)
            )
        )
        self.report_sequence += 1
        message = self.msg_type(
            data=json.dumps(
                {
                    "run_id": self.run_id,
                    "mission_id": self.authority["mission_id"],
                    "participants": sorted(self.completion.participants),
                    "robot_id": self.bridge.id,
                    "component_id": self.authority["component_id"],
                    "sequence": self.report_sequence,
                    "state": state,
                    "active_assignments": assignments,
                    "coverage_met": state == "locally_exhausted",
                }
            )
        )
        self.receive_report(message)
        self.report_publisher.publish(message)

    @property
    def completion_state(self):
        if (
            self.completion is None
            or self.authority is None
            or self.clock() - self.received_at > 3.0
        ):
            return "unknown"
        state = self.completion.state()
        if state == "complete":
            signature = (
                self.authority["mission_id"],
                self.authority["component_id"],
                self.authority.get("correction_revision", 0),
            )
            if self.exhaustion_signature != signature or set(
                self.report_components.values()
            ) != {self.authority["component_id"]}:
                return "incomplete"
        return state

    def summary(self):
        """What the operator can act on: the frame arbitration runs in, who is
        heard, the local claim and how it fared, and the peers' progress."""
        now = self.clock()
        arbiter = self.arbiter
        authority_fresh = self.authority is not None and now - self.received_at <= 3.0
        local = None
        if arbiter is not None and arbiter.local is not None:
            decision, winner = arbiter.decision_with_winner()
            local = {
                "target": [round(float(v), 2) for v in arbiter.local.target],
                "radius_m": arbiter.local.radius_m,
                "decision": decision,
                "winner": winner,
            }
        leases = {}
        if arbiter is not None:
            for robot, (claim, expires_at) in arbiter.leases.items():
                if robot != self.bridge.id and expires_at > now:
                    leases[robot] = [round(float(v), 2) for v in claim.target]
        return {
            "frame": (
                None
                if not authority_fresh
                else (
                    "deployment"
                    if self.deployment_from_map is not None
                    else "component"
                )
            ),
            "component_id": arbiter.component_id if arbiter is not None else None,
            "peers_heard": sorted(arbiter.heads) if arbiter is not None else [],
            "peer_leases": leases,
            "peer_bodies": sorted(
                robot
                for robot, (_x, _y, at) in self.peer_positions.items()
                if now - at <= 3.0
            ),
            "local": local,
            "last_decision": self.last_decision_reason,
            "decisions": dict(self.decisions),
            "reports": (
                {
                    robot: report.state
                    for robot, (report, _at) in self.completion.reports.items()
                }
                if self.completion is not None
                else {}
            ),
            "completion": self.completion_state,
        }
