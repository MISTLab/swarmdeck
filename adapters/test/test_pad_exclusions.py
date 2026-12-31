"""Pad topic encoding and adapter frame fencing, independently of terrain TTL."""

import asyncio

import numpy as np
import pytest

from adapters.test.test_terrain_exclusions import fleet  # noqa: F401
from adapters.session import dispatch_command


def message(frame="r0/odom", authority=None):
    return {
        "type": "pad_exclusions",
        "frame": frame,
        "authority": authority,
        "zones": [{"drone_id": "drone", "center": [1, 2, -4], "radius_m": 2.4}],
    }


def pads(sent):
    return [msg for topic, msg, qos in sent if topic.endswith("/no_go_discs")]


def test_session_publishes_pad_at_start_and_encoding_is_body_inflated_reach(fleet):
    _, (a, _) = fleet
    zones, sent, _, authority = a
    zones.bridge._terrain_exclusions = zones
    zones.authority.current = lambda: None

    async def receive():
        await dispatch_command(zones.bridge, message(), asyncio.get_running_loop())

    asyncio.run(receive())
    msg = pads(sent)[-1]
    assert msg.header.frame_id == "r0/odom"
    assert [(p.position.x, p.position.y, p.position.z) for p in msg.poses] == [
        (1, 2, 2.4)
    ]
    assert zones.robot_inside_pad() is True
    assert zones.robot_inside_zone() is True
    zones.bridge._route_progress_pose = lambda _: {"x": 4, "y": 2, "z": -4}
    assert zones.robot_inside_pad() is False
    assert zones.robot_inside_zone() is False


def test_link_projection_replaces_with_epoch_change_and_clears_on_unlink(fleet):
    _, (a, _) = fleet
    zones, sent, _, authority = a
    authority.update(robot_map_epoch=0, solution_order=[2, 0])
    authority["planning_frame"] = "r0/odom"
    authority["navigation_frame"] = "r0/map"
    authority["T_component_planning"] = np.eye(4).tolist()
    authority["T_component_navigation"][0][3] = 10
    token = {
        k: authority[k]
        for k in (
            "mission_id",
            "component_id",
            "solution_order",
            "robot_map_epoch",
            "navigation_frame",
            "T_component_navigation",
        )
    }
    zones.receive_pads(message("r0/map", token))
    assert pads(sent)[-1].poses[0].position.x == 11
    authority["T_component_planning"][0][3] = 3
    zones.tick()
    assert pads(sent)[-1].poses[0].position.x == 8
    authority["robot_map_epoch"] = 1
    zones.tick()
    assert pads(sent)[-1].poses == []
    token["robot_map_epoch"] = 1
    zones.receive_pads(message("r0/map", token))
    assert len(pads(sent)[-1].poses) == 1
    zones.receive_pads({**message(), "zones": []})
    assert pads(sent)[-1].poses == []


def test_pad_and_terrain_sets_do_not_replace_each_other(fleet):
    _, (a, _) = fleet
    zones, sent, _, _ = a
    zones.record_trip()
    terrain = zones.last_projection
    zones.receive_pads(message())
    assert zones.last_projection == terrain
    zones.receive_pads({**message(), "zones": []})
    assert zones.last_projection == terrain


def test_drone_adapter_defensively_refuses_pad_zones(fleet):
    _, (a, _) = fleet
    zones, sent, _, _ = a
    zones.bridge.robot_type = "iridia_drone"
    zones.receive_pads(message())
    assert pads(sent)[-1].poses == []


def test_a_drone_keeps_other_robots_pads_for_its_landing_sites_only(fleet):
    """Review r0 #2 (return-persist): the zones a drone receives (other
    robots' pads) qualify its landing sites, in its navigation frame; MGG
    still gets none, and the drone is never "inside a pad" (overflight and
    exploration unchanged)."""
    _, (a, _) = fleet
    zones, sent, _, _ = a
    zones.bridge.robot_type = "iridia_drone"
    zones.receive_pads(message())
    assert pads(sent)[-1].poses == []
    assert zones.pads.landing_projection == ((1.0, 2.0, -4.0, 2.4),)
    assert zones.robot_inside_pad() is False
    ground = message()
    zones.bridge.robot_type = "agilex_bunker"
    zones.receive_pads(ground)
    assert zones.pads.landing_projection == ()


def test_malformed_pad_does_not_remove_existing_set(fleet):
    _, (a, _) = fleet
    zones, sent, _, _ = a
    zones.receive_pads(message())
    bad = message()
    bad["zones"][0]["radius_m"] = float("nan")
    zones.receive_pads(bad)
    assert len(pads(sent)[-1].poses) == 1


def test_empty_authority_token_cannot_bypass_frame_fence(fleet):
    _, (a, _) = fleet
    zones, sent, _, _ = a
    zones.receive_pads(message(authority={}))
    assert not pads(sent)


def test_pad_frame_fence_refreshes_without_an_active_explorer(fleet):
    _, (a, _) = fleet
    zones, sent, _, authority = a
    ticks = []
    zones.bridge.node.create_timer = lambda period, callback: ticks.append(callback)
    authority.update(robot_map_epoch=0, solution_order=[2, 0])
    token = {
        k: authority[k]
        for k in (
            "mission_id",
            "component_id",
            "solution_order",
            "robot_map_epoch",
            "navigation_frame",
            "T_component_navigation",
        )
    }
    zones.receive_pads(message(authority=token))
    assert ticks
    authority["robot_map_epoch"] = 1
    ticks[0]()
    assert not pads(sent)[-1].poses


def test_clock_and_placement_changes_reproject_without_withdrawal(fleet):
    _, (a, _) = fleet
    zones, sent, _, authority = a
    authority.update(robot_map_epoch=0, solution_order=[2, 0])
    fields = (
        "mission_id",
        "component_id",
        "solution_order",
        "robot_map_epoch",
        "navigation_frame",
        "T_component_navigation",
    )
    zones.receive_pads(message(authority={k: authority[k] for k in fields}))
    authority["solution_order"] = [45, 0]
    zones.tick()
    assert len(pads(sent)[-1].poses) == 1
    authority["T_component_navigation"][0][3] = 10
    zones.tick()
    assert pads(sent)[-1].poses[0].position.x == -9
    assert all(msg.poses for msg in pads(sent))
    zones.receive_pads(message(authority={k: authority[k] for k in fields}))
    assert len(pads(sent)[-1].poses) == 1
    authority["solution_order"] = [46, 1]
    zones.tick()
    assert not pads(sent)[-1].poses


def test_legacy_bridge_without_rclpy_ignores_pad_message_and_keeps_session(monkeypatch):
    import asyncio
    import sys
    from adapters import session

    monkeypatch.setitem(sys.modules, "rclpy.qos", None)
    warnings, stops = [], []
    from types import SimpleNamespace

    bridge = SimpleNamespace(stop=lambda: stops.append(True))  # ROS 1: no node or rclpy
    monkeypatch.setattr(session, "_emit", lambda *args: warnings.append(args))

    async def receive():
        for _ in range(2):
            await session.dispatch_command(
                bridge, message(), asyncio.get_running_loop()
            )
        await session.dispatch_command(
            bridge, {"type": "stop"}, asyncio.get_running_loop()
        )

    asyncio.run(receive())
    warnings = [entry for entry in warnings if entry[1] in ("warn", "warning")]
    assert len(warnings) == 1
    assert stops == [True]


def test_stale_authority_keeps_pad_until_explicit_reset(fleet):
    _, (a, _) = fleet
    zones, sent, _, authority = a
    authority.update(robot_map_epoch=0, solution_order=[2, 0])
    fields = (
        "mission_id",
        "component_id",
        "solution_order",
        "robot_map_epoch",
        "navigation_frame",
        "T_component_navigation",
    )
    zones.receive_pads(message(authority={k: authority[k] for k in fields}))
    zones.authority.value = authority
    zones.authority.current = lambda: None
    zones.pads.tick()
    assert len(pads(sent)[-1].poses) == 1
    zones.authority.value = None  # explicit reset, not expiry
    zones.pads.tick()
    assert not pads(sent)[-1].poses
