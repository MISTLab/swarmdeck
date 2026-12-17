"""Simulated mesh delivery of robot-to-robot traffic (spec §9.2).

The ARGoS mesh medium publishes route snapshots on
``/swarmdeck/mesh_connectivity`` (``swarmdeck_argos_bridge``). Every
simulated robot publishes its peer channels on its own ``tx`` topic and hears
each source on a directional ``rx`` topic; the central relay
(``swarmdeck_mesh_relay``) copies a message onto a recipient's ``rx`` topic
only when :class:`MeshGate` allows it. Hardware robots use the shared
``/swarmdeck/<channel>`` topics. Operator traffic is never gated here.
"""

from __future__ import annotations

import math

# The robot-to-robot channels carried by std_msgs/String. coverage_link is an
# opaque phase-3 payload: nothing on the delivery path decodes it.
MESH_CHANNELS = ("peer_poses", "intentions", "exploration_reports", "coverage_link")
DROP_REASONS = ("disconnected", "stale", "budget", "oversize")
CONNECTIVITY_TOPIC = "/swarmdeck/mesh_connectivity"
COMMS_MODE_TOPIC = "/swarmdeck/mesh/comms_mode"
REPLICATION_STATUS_TOPIC_TEMPLATE = "/{robot_id}/replication_status"
BASE_STATION_ID = "base_station"
# A snapshot is usable for this long past its tick, in either clock.
SIM_STALE_S = 1.0
WALL_STALE_S = 2.0
# 1 Mbit/s for one second, in bytes. A pair's credit is capped at one second
# of its current route rate.
BYTES_PER_MBPS_S = 125_000


def shared_topic(channel: str) -> str:
    return f"/swarmdeck/{_channel(channel)}"


def mesh_rx_topic(self_id: str, source: str, channel: str) -> str:
    """Where ``self_id`` hears ``source`` on ``channel`` on the mesh."""
    return f"/swarmdeck/mesh/rx/{self_id}/{source}/{_channel(channel)}"


def mesh_topics(
    self_id: str, robot_ids: list[str], channel: str
) -> tuple[str, list[str]]:
    """``self_id``'s mesh transmit topic and its receive topics, one per source
    in ``robot_ids`` order. ``self_id`` is one of the sources: its own
    messages come back through the relay, uncharged, as they do on a shared
    topic."""
    ids = _robot_ids(robot_ids)
    if self_id not in ids:
        raise ValueError(f"{self_id!r} is not in the mesh fleet")
    tx = f"/swarmdeck/mesh/tx/{self_id}/{_channel(channel)}"
    return tx, [mesh_rx_topic(self_id, source, channel) for source in ids]


def fresh_route(
    snapshot: dict | None,
    source: str,
    destination: str,
    sim_s: float,
    wall_s: float,
    received_wall_s: float,
) -> dict | None:
    """The ``source`` → ``destination`` route of a snapshot that is still
    current, or None when the snapshot or the route is missing or stale.

    Stale means more than :data:`SIM_STALE_S` between ``sim_s`` and the
    snapshot's tick, either way (the relay's clock and the snapshot arrive on
    different topics, and a clock far behind the snapshot is a rewind), or
    more than :data:`WALL_STALE_S` of wall time since it was received.
    """
    if not _is_current(snapshot, sim_s, wall_s, received_wall_s):
        return None
    for route in snapshot["routes"]:
        if route.get("source") == source and route.get("destination") == destination:
            return route
    return None


class MeshGate:
    """Per directional pair byte budgets shared by every channel.

    A pair's credit starts at 0 and accrues ``rate_mbps * 125000`` bytes per
    simulated second between consecutive fresh snapshots of one epoch,
    capped at one second of the current rate. A new epoch, a disconnect or
    stale connectivity clears it: after a stale interval (a delivery refused
    as ``stale``, or snapshots more than :data:`SIM_STALE_S` simulated or
    :data:`WALL_STALE_S` wall seconds apart) the first fresh snapshot starts
    every pair at 0 again.
    A message is delivered whole or dropped with one of
    :data:`DROP_REASONS`; nothing is queued. Unknown robot IDs are rejected
    and not counted. Self delivery is always allowed, uncharged and
    uncounted. Only a snapshot that is both ``unlimited`` and not
    ``cap_bandwidth`` bypasses the budget, and never the staleness check.
    """

    def __init__(self, robot_ids: list[str]) -> None:
        self.robot_ids = tuple(_robot_ids(robot_ids))
        self._known = frozenset(self.robot_ids)
        self.snapshot: dict | None = None
        self.received_wall_s: float | None = None
        self._credit: dict[tuple[str, str], float] = {}
        # Set when connectivity went stale: the next snapshot is no accrual
        # baseline for the one before it.
        self._stale = False
        self.perfect_override: bool = False
        self._counters: dict = {}

    def update(self, snapshot: dict, wall_s: float) -> None:
        """Adopt a bridge snapshot. An older epoch, or a tick that does not
        advance within the current epoch, is ignored: it adds no credit and
        does not refresh the wall-clock age. A malformed one raises
        ``ValueError`` and changes nothing."""
        if not validate_new_snapshot(snapshot, self.snapshot):
            return
        epoch, sim_s = snapshot["epoch"], float(snapshot["sim_s"])
        current = self.snapshot
        restart = (
            current is None
            or epoch != current["epoch"]
            or self._stale
            or sim_s - float(current["sim_s"]) > SIM_STALE_S
            or not 0.0 <= float(wall_s) - self.received_wall_s <= WALL_STALE_S
        )
        routes = _route_table(snapshot)
        previous = {} if restart else _route_table(current)
        credit = {}
        for source in self.robot_ids:
            for destination in self.robot_ids:
                pair = (source, destination)
                route = routes.get(pair)
                if source == destination or route is None or not route["reachable"]:
                    continue
                rate = float(route["rate_mbps"])
                before = previous.get(pair)
                if before is None or not before["reachable"]:
                    value = 0.0
                else:
                    elapsed = sim_s - float(current["sim_s"])
                    accrual_rate = min(rate, float(before["rate_mbps"]))
                    value = self._credit.get(pair, 0.0) + (
                        accrual_rate * BYTES_PER_MBPS_S * elapsed
                    )
                credit[pair] = min(value, rate * BYTES_PER_MBPS_S)
        self._credit = credit
        self._stale = False
        self.snapshot = snapshot
        self.received_wall_s = float(wall_s)

    def allow(
        self,
        source: str,
        destination: str,
        nbytes: int,
        channel: str,
        sim_s: float,
        wall_s: float,
    ) -> bool:
        if type(nbytes) is not int or nbytes < 0:
            raise ValueError("nbytes must be a non-negative integer")
        if source not in self._known or destination not in self._known:
            return False
        if source == destination:
            return True
        stats = self._stats(source, destination, channel)
        stats["offered_bytes"] += nbytes
        stats["offered_msgs"] += 1
        if self.perfect_override:
            stats["delivered_bytes"] += nbytes
            stats["delivered_msgs"] += 1
            return True
        reason = self._drop_reason(source, destination, nbytes, sim_s, wall_s)
        if reason is not None:
            stats["drops"][reason] = stats["drops"].get(reason, 0) + 1
            return False
        stats["delivered_bytes"] += nbytes
        stats["delivered_msgs"] += 1
        return True

    def counters(self) -> dict:
        """``{src: {dst: {channel: {offered_bytes, delivered_bytes,
        offered_msgs, delivered_msgs, drops: {reason: n}}}}}``, a copy."""
        return {
            source: {
                destination: {
                    channel: {**stats, "drops": dict(stats["drops"])}
                    for channel, stats in channels.items()
                }
                for destination, channels in destinations.items()
            }
            for source, destinations in self._counters.items()
        }

    def _drop_reason(self, source, destination, nbytes, sim_s, wall_s):
        pair = (source, destination)
        if not _is_current(self.snapshot, sim_s, wall_s, self.received_wall_s):
            self._credit.clear()
            self._stale = True
            return "stale"
        route = fresh_route(
            self.snapshot, source, destination, sim_s, wall_s, self.received_wall_s
        )
        if route is None or not route["reachable"]:
            self._credit.pop(pair, None)
            return "disconnected"
        if self.snapshot["unlimited"] and not self.snapshot["cap_bandwidth"]:
            return None
        if nbytes > float(route["rate_mbps"]) * BYTES_PER_MBPS_S:
            return "oversize"
        credit = self._credit.get(pair, 0.0)
        if nbytes > credit:
            return "budget"
        self._credit[pair] = credit - nbytes
        return None

    def _stats(self, source, destination, channel):
        channels = self._counters.setdefault(source, {}).setdefault(destination, {})
        return channels.setdefault(
            channel,
            {
                "offered_bytes": 0,
                "delivered_bytes": 0,
                "offered_msgs": 0,
                "delivered_msgs": 0,
                "drops": {},
            },
        )


class PeerTransport:
    """Where one robot publishes and hears its peer channels.

    Without ``mesh`` it is the shared ``/swarmdeck/<channel>`` topic,
    subscribed once per node (``shared_subscription``): the hardware fleet's
    own network. With it (the simulator) the robot publishes on its ``tx``
    topic and subscribes to one ``rx`` topic per fleet member, which only
    the mesh relay publishes.
    """

    def __init__(
        self,
        node,
        self_id: str,
        robot_ids: list[str] | tuple[str, ...] = (),
        mesh: bool = False,
    ) -> None:
        self.node, self.self_id, self.mesh = node, self_id, mesh
        self.robot_ids = tuple(robot_ids)
        if mesh:
            mesh_topics(self_id, list(self.robot_ids), MESH_CHANNELS[0])

    def create_publisher(self, message_type, channel: str, depth: int):
        if not self.mesh:
            topic = shared_topic(channel)
        else:
            topic, _ = mesh_topics(self.self_id, list(self.robot_ids), channel)
        return self.node.create_publisher(message_type, topic, depth)

    def create_subscription(self, message_type, channel: str, callback, depth: int):
        if not self.mesh:
            from adapters.mapping_authority import shared_subscription

            return shared_subscription(
                self.node, message_type, shared_topic(channel), callback, depth
            )
        _, topics = mesh_topics(self.self_id, list(self.robot_ids), channel)
        return [
            self.node.create_subscription(message_type, topic, callback, depth)
            for topic in topics
        ]


def _channel(channel):
    if channel not in MESH_CHANNELS:
        raise ValueError(f"unknown mesh channel {channel!r}")
    return channel


def _robot_ids(robot_ids):
    ids = list(robot_ids)
    if (
        not ids
        or any(not isinstance(robot, str) or not robot for robot in ids)
        or len(set(ids)) != len(ids)
        or BASE_STATION_ID in ids
        or any("/" in robot for robot in ids)
    ):
        raise ValueError("mesh robot IDs must be distinct non-empty robot names")
    return ids


def _is_current(snapshot, sim_s, wall_s, received_wall_s):
    if snapshot is None or received_wall_s is None:
        return False
    try:
        sim_age = float(sim_s) - float(snapshot["sim_s"])
        wall_age = float(wall_s) - float(received_wall_s)
    except (KeyError, TypeError, ValueError):
        return False
    return abs(sim_age) <= SIM_STALE_S and 0.0 <= wall_age <= WALL_STALE_S


def reject_json_constant(name):
    raise ValueError(f"mesh snapshot contains {name}")


def validate_new_snapshot(snapshot: dict, current: dict | None) -> bool:
    """Validate a snapshot, then check its epoch/tick advances past current.

    Malformed snapshots raise ValueError; old or duplicate ones return False
    without refreshing the receive time in either the relay or heatmap.
    """
    epoch, tick, _ = _validated(snapshot)
    return current is None or (epoch, tick) > (current["epoch"], current["tick"])


def _validated(snapshot):
    """(epoch, tick, sim_s) of a well-formed version 1 snapshot."""
    if not isinstance(snapshot, dict) or snapshot.get("version") != 1:
        raise ValueError("unsupported mesh snapshot version")
    epoch, tick, sim_s = (snapshot.get(k) for k in ("epoch", "tick", "sim_s"))
    if type(epoch) is not int or type(tick) is not int or epoch < 0 or tick < 0:
        raise ValueError("mesh snapshot epoch and tick must be non-negative integers")
    if type(sim_s) not in (int, float) or not math.isfinite(sim_s) or sim_s < 0:
        raise ValueError("mesh snapshot sim_s must be finite")
    if type(snapshot.get("unlimited")) is not bool or (
        type(snapshot.get("cap_bandwidth")) is not bool
    ):
        raise ValueError("mesh snapshot unlimited and cap_bandwidth must be booleans")
    routes = snapshot.get("routes")
    if not isinstance(routes, list):
        raise ValueError("mesh snapshot routes must be a list")
    for route in routes:
        if not isinstance(route, dict) or type(route.get("reachable")) is not bool:
            raise ValueError("invalid mesh route")
        rate = route.get("rate_mbps")
        if type(rate) not in (int, float) or not math.isfinite(rate) or rate < 0:
            raise ValueError("invalid mesh route rate")
        if route["reachable"] and rate <= 0:
            raise ValueError("a reachable mesh route needs a positive rate")
    return epoch, tick, float(sim_s)


def _route_table(snapshot):
    return {
        (route.get("source"), route.get("destination")): route
        for route in snapshot["routes"]
    }
