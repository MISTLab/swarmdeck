"""Fleet pad policy: spec geometry, known sim frame, and linked hardware frames."""

import math
from types import SimpleNamespace as NS

import numpy as np
import pytest

from swarmdeck_server.fleet.registry import Robot


def policy(config, robots, target):
    from swarmdeck_server.fleet.drone_pads import pad_exclusions

    return pad_exclusions(config, robots, target)


def live(rid, component="linked", x=0.0, epoch=0):
    transform = np.eye(4)
    transform[0, 3] = x
    return {
        "robot_id": rid,
        "mission_id": "mission",
        "component_id": component,
        "solution_order": [2, 0],
        "robot_map_epoch": epoch,
        "navigation_frame": f"{rid}/odom",
        "T_component_navigation": transform.tolist(),
        "home": {"T_navigation_home": np.eye(4).tolist()},
    }


def robots():
    return {
        "ground": Robot(
            "ground", robot_type="agilex_bunker", capabilities=["pad_exclusions"]
        ),
        "drone": Robot("drone", robot_type="iridia_drone"),
    }


def test_pad_reach_derives_from_specs():
    from swarmdeck_server.fleet.drone_pads import pad_reach, platform_spec
    from swarmdeck_ros.src.swarmdeck_sim.scenario.spawn_fleet import (
        MGG_SIZE_EXTENSION_M,
    )

    drone = platform_spec("iridia_drone")
    for name in ("bunker", "scout_mini", "spot"):
        ground = platform_spec(name)
        half_diagonal = (
            math.hypot(
                ground.length + MGG_SIZE_EXTENSION_M,
                ground.width + MGG_SIZE_EXTENSION_M,
            )
            / 2
        )
        assert pad_reach(drone, ground) == pytest.approx(1.755 + half_diagonal)


def test_sim_published_from_start_before_any_mapping_or_drone_connection():
    fleet = robots()
    del fleet["drone"]
    cfg = {
        "fleet": {
            "robot_count": 2,
            "robot_prefix": "robot_",
            "robot_type": "bunker",
            "robot_types": {"robot_1": "drone"},
        },
        "map": {
            "start_poses": {
                "ground": {"x": 10, "y": 5, "yaw": math.pi / 2},
                "robot_1": {"x": 12, "y": 5, "z": 0.05},
            }
        },
    }
    message = policy(cfg, fleet, "ground")
    assert message["frame"] == "ground/odom"
    assert message["authority"] is None
    assert message["zones"][0]["center"] == pytest.approx([0, -2, 0.05])
    assert message["zones"][0]["radius_m"] > 2.4


def test_hardware_link_replace_epoch_and_unlink():
    fleet = robots()
    fleet["ground"].live_mapping = live("ground", "unlinked", 10)
    fleet["drone"].live_mapping = live("drone", "linked", 2)
    assert policy({}, fleet, "ground")["zones"] == []
    fleet["ground"].live_mapping["component_id"] = "linked"
    msg = policy({}, fleet, "ground")
    assert msg["zones"][0]["center"] == [-8, 0, 0]
    fleet["ground"].live_mapping = live("ground", x=20, epoch=1)
    msg = policy({}, fleet, "ground")
    assert msg["authority"]["robot_map_epoch"] == 1
    assert msg["zones"][0]["center"] == [-18, 0, 0]
    fleet["ground"].live_mapping["component_id"] = "split"
    assert policy({}, fleet, "ground")["zones"] == []


def test_drone_never_gets_any_pad_and_switch_removes_ground_zones():
    fleet = robots()
    for r in fleet.values():
        r.live_mapping = live(r.robot_id)
    assert policy({}, fleet, "drone")["zones"] == []
    assert len(policy({}, fleet, "ground")["zones"]) == 1
    cfg = {"fleet": {"drone": {"pad_exclusion_enabled": False}}}
    assert policy(cfg, fleet, "ground")["zones"] == []


def two_drones():
    fleet = robots()
    fleet["drone"].capabilities = ["pad_exclusions"]
    fleet["drone_2"] = Robot(
        "drone_2", robot_type="iridia_drone", capabilities=["pad_exclusions"]
    )
    fleet["ground"].live_mapping = live("ground")
    fleet["drone"].live_mapping = live("drone")
    fleet["drone_2"].live_mapping = live("drone_2", x=5.0)
    return fleet


def test_a_drone_gets_other_drones_pads_for_landing_but_never_its_own():
    """Review r0 #2 (return-persist): a drone never lands on another
    robot's pad, its owner there or not. Its zones are every other drone's
    pad, in its own navigation frame, out to that drone's take-off clearance
    plus this drone's footprint."""
    from swarmdeck_server.fleet.drone_pads import platform_spec

    fleet = two_drones()
    message = policy({}, fleet, "drone")
    assert [zone["drone_id"] for zone in message["zones"]] == ["drone_2"]
    assert message["zones"][0]["center"] == pytest.approx([5, 0, 0])
    footprint = platform_spec("iridia_drone").footprint_radius
    assert message["zones"][0]["radius_m"] == pytest.approx(1.755 + footprint)
    # Ground robots still get every drone's pad, at the ground reach.
    ground = policy({}, fleet, "ground")
    assert sorted(zone["drone_id"] for zone in ground["zones"]) == [
        "drone",
        "drone_2",
    ]
    assert ground["zones"][0]["radius_m"] > 2.4


def test_a_drone_gets_another_drones_pad_from_the_known_simulation_world():
    fleet = robots()
    del fleet["drone"]
    cfg = {
        "fleet": {
            "robot_count": 3,
            "robot_prefix": "robot_",
            "robot_type": "bunker",
            "robot_types": {"robot_1": "drone", "robot_2": "drone"},
        },
        "map": {
            "start_poses": {
                "robot_1": {"x": 10, "y": 5, "yaw": math.pi / 2},
                "robot_2": {"x": 12, "y": 5, "z": 0.05},
            }
        },
    }
    fleet["robot_1"] = Robot("robot_1", robot_type="iridia_drone")
    message = policy(cfg, fleet, "robot_1")
    assert [zone["drone_id"] for zone in message["zones"]] == ["robot_2"]
    assert message["zones"][0]["center"] == pytest.approx([0, -2, 0.05])


def test_the_state_loop_delivers_other_drones_pads_to_a_drone():
    import asyncio
    from unittest.mock import AsyncMock
    from swarmdeck_server.fleet.drone_pads import sync_pad_exclusions
    from swarmdeck_server.fleet.registry import Registry

    reg = Registry()
    reg.robots = two_drones()
    reg.send = AsyncMock(return_value=True)
    state = NS(registry=reg, CONFIG={}, _alerts={})
    asyncio.run(sync_pad_exclusions(state))
    sent = {call.args[0]: call.args[1] for call in reg.send.call_args_list}
    assert [zone["drone_id"] for zone in sent["drone"]["zones"]] == ["drone_2"]
    assert [zone["drone_id"] for zone in sent["drone_2"]["zones"]] == ["drone"]


def test_a_lone_drone_is_sent_nothing():
    import asyncio
    from unittest.mock import AsyncMock
    from swarmdeck_server.fleet.drone_pads import sync_pad_exclusions
    from swarmdeck_server.fleet.registry import Registry

    reg = Registry()
    reg.robots = robots()
    reg.robots["drone"].capabilities = ["pad_exclusions"]
    for robot in reg.robots.values():
        robot.live_mapping = live(robot.robot_id)
    reg.send = AsyncMock(return_value=True)
    state = NS(registry=reg, CONFIG={}, _alerts={})
    asyncio.run(sync_pad_exclusions(state))
    assert [call.args[0] for call in reg.send.call_args_list] == ["ground"]


def test_operator_mark_works_without_a_merge_in_named_navigation_frame():
    fleet = robots()
    cfg = {
        "map": {
            "drone_pads": [
                {
                    "drone_id": "drone",
                    "robot_id": "ground",
                    "frame": "ground/odom",
                    "center": [3, 4, 0],
                }
            ]
        }
    }
    assert policy(cfg, fleet, "ground")["zones"][0]["center"] == [3, 4, 0]


def test_different_solution_or_mission_does_not_link_pad():
    fleet = robots()
    for r in fleet.values():
        r.live_mapping = live(r.robot_id)
    for field, value in (("solution_order", [3, 1]), ("mission_id", "other")):
        fleet["drone"].live_mapping = {**live("drone"), field: value}
        assert not policy({}, fleet, "ground")["zones"]


def test_takeoff_height_override_changes_pad_reach():
    fleet = robots()
    for r in fleet.values():
        r.live_mapping = live(r.robot_id)
    first = policy({}, fleet, "ground")["zones"][0]["radius_m"]
    changed = policy({"fleet": {"drone": {"takeoff_height_m": 1.5}}}, fleet, "ground")
    assert changed["zones"][0]["radius_m"] == pytest.approx(first + 0.3)


def test_state_loop_transports_pad_without_ui_and_raises_then_clears_retry_alert(
    monkeypatch,
):
    import asyncio
    from swarmdeck_server.api import state
    from swarmdeck_server.fleet.registry import Registry

    reg = Registry()
    fleet = robots()
    sent, alerts, cleared = [], [], []

    async def send(msg):
        sent.append(msg)

    async def alert(*args):
        alerts.append(args)
        state._alerts[args[0]] = {}

    async def clear(aid):
        cleared.append(aid)

    for rid, robot in fleet.items():
        reg.robots[rid] = robot
        reg._sinks[rid] = NS(send_json=send)
        robot.live_mapping = live(rid)
    fleet["ground"].pose = {"x": 1.1, "y": 0, "yaw": 0}
    fleet["ground"].pad_retrying = True
    fleet["ground"].exploration_status = "waiting"
    monkeypatch.setattr(state, "registry", reg)
    monkeypatch.setattr(state, "CONFIG", {})
    monkeypatch.setattr(state, "raise_alert", alert)
    monkeypatch.setattr(state, "clear_alert", clear)
    monkeypatch.setattr(state, "_gui_clients", set())
    monkeypatch.setattr(state, "_alerts", {})
    asyncio.run(state.state_loop_tick())
    assert len(sent) == 1 and sent[0]["type"] == "pad_exclusions"
    assert len(sent[0]["zones"]) == 1
    assert any("inside the drone pad zone" in str(a) for a in alerts)
    fleet["ground"].pose["x"] = 4
    asyncio.run(state.state_loop_tick())
    assert "drone_pad_ground" in cleared
    fleet["ground"].live_mapping = None
    asyncio.run(state.state_loop_tick())
    assert sent[-1]["zones"]  # stale ground authority is not an unlink


def test_operator_mark_names_hardware_navigation_frame_before_authority():
    fleet = robots()
    cfg = {
        "map": {
            "drone_pads": [
                {
                    "drone_id": "drone",
                    "robot_id": "ground",
                    "frame": "ground/map",
                    "center": [3, 4, 0],
                }
            ]
        }
    }
    msg = policy(cfg, fleet, "ground")
    assert msg["frame"] == "ground/map"
    assert msg["zones"][0]["center"] == [3, 4, 0]


def test_reconnect_without_link_explicitly_clears_planners_old_pad(monkeypatch):
    import asyncio
    from swarmdeck_server.api import state
    from swarmdeck_server.fleet.registry import Registry

    reg = Registry()
    sent = []

    async def send(msg):
        sent.append(msg)

    reg.hello(
        {
            "robot_id": "ground",
            "robot_type": "agilex_bunker",
            "capabilities": ["pad_exclusions"],
        },
        NS(send_json=send),
    )
    reg.robots["drone"] = Robot("drone", robot_type="iridia_drone")
    monkeypatch.setattr(state, "registry", reg)
    monkeypatch.setattr(state, "CONFIG", {})
    monkeypatch.setattr(state, "_gui_clients", set())
    asyncio.run(state.state_loop_tick())
    assert sent[-1]["zones"] == []


def test_hardware_product_clock_lag_keeps_pad_linked():
    fleet = robots()
    for r in fleet.values():
        r.live_mapping = live(r.robot_id)
    fleet["drone"].live_mapping["solution_order"] = [45, 0]
    assert len(policy({}, fleet, "ground")["zones"]) == 1
    fleet["drone"].live_mapping["solution_order"] = [46, 1]
    assert not policy({}, fleet, "ground")["zones"]


@pytest.mark.parametrize(
    "capable,drone,enabled",
    [(False, True, True), (True, False, True), (True, True, False)],
)
def test_pad_delivery_requires_capability_enabled_and_drone(capable, drone, enabled):
    import asyncio
    from unittest.mock import AsyncMock
    from swarmdeck_server.fleet.drone_pads import sync_pad_exclusions
    from swarmdeck_server.fleet.registry import Registry

    reg = Registry()
    reg.robots = robots()
    reg.robots["ground"].capabilities = ["pad_exclusions"] if capable else []
    if not drone:
        del reg.robots["drone"]
    reg.send = AsyncMock(return_value=True)
    state = NS(
        registry=reg,
        CONFIG={"fleet": {"drone": {"pad_exclusion_enabled": enabled}}},
        _alerts={},
    )
    asyncio.run(sync_pad_exclusions(state))
    reg.send.assert_not_called()


def test_disabling_pads_sends_one_withdrawal_to_previously_protected_adapter():
    import asyncio
    from unittest.mock import AsyncMock
    from swarmdeck_server.fleet.drone_pads import sync_pad_exclusions
    from swarmdeck_server.fleet.registry import Registry

    reg = Registry()
    reg.robots = robots()
    for robot in reg.robots.values():
        robot.live_mapping = live(robot.robot_id)
    reg.send = AsyncMock(return_value=True)
    state = NS(registry=reg, CONFIG={}, _alerts={})
    asyncio.run(sync_pad_exclusions(state))
    assert reg.send.call_count == 1
    state.CONFIG = {"fleet": {"drone": {"pad_exclusion_enabled": False}}}
    asyncio.run(sync_pad_exclusions(state))
    asyncio.run(sync_pad_exclusions(state))
    assert reg.send.call_count == 2
    assert reg.send.call_args.args[1]["zones"] == []


@pytest.mark.parametrize(
    "mark",
    [
        {"center": [1, 2]},
        {"center": [1, 2, float("nan")]},
        {"center": [1, 2, "oops"]},
        {"center": None},
        {"frame": ""},
        {"robot_id": 1},
        {"drone_id": ""},
    ],
)
def test_config_load_rejects_invalid_pad_marks_with_clear_errors(tmp_path, mark):
    import yaml
    from swarmdeck_server.api.state import load_config

    value = {
        "drone_id": "drone",
        "robot_id": "ground",
        "frame": "ground/odom",
        "center": [1, 2, 0],
        **mark,
    }
    path = tmp_path / "pads.yaml"
    path.write_text(yaml.safe_dump({"map": {"drone_pads": [value]}}))
    with pytest.raises(ValueError, match=r"map.drone_pads\[0\]"):
        load_config(path)


def test_state_loop_survives_pad_failure_retaining_command_and_serving_other_robots(
    monkeypatch, caplog
):
    import asyncio
    from unittest.mock import AsyncMock
    from swarmdeck_server.api import state
    from swarmdeck_server.fleet import drone_pads
    from swarmdeck_server.fleet.registry import Registry

    reg = Registry()
    reg.robots = robots()
    for r in reg.robots.values():
        r.live_mapping = live(r.robot_id)
    reg.send = AsyncMock(return_value=True)
    monkeypatch.setattr(state, "registry", reg)
    monkeypatch.setattr(state, "CONFIG", {})
    monkeypatch.setattr(state, "_gui_clients", set())
    monkeypatch.setattr(state, "_alerts", {})
    asyncio.run(state.state_loop_tick())
    previous = reg.robots["ground"].pad_command
    reg.robots["other"] = Robot(
        "other", robot_type="spot", capabilities=["pad_exclusions"]
    )
    reg.robots["other"].live_mapping = live("other")
    original = drone_pads.pad_exclusions

    def fail_one(config, robots, rid):
        if rid == "ground":
            raise ValueError("invalid drone pad centre")
        return original(config, robots, rid)

    monkeypatch.setattr(drone_pads, "pad_exclusions", fail_one)
    for _ in range(2):
        asyncio.run(state.state_loop_tick())
    assert reg.robots["ground"].pad_command is previous
    assert reg.robots["other"].pad_command["zones"]
    assert (
        sum(
            "Cannot synchronize drone pads for ground" in r.message
            for r in caplog.records
        )
        == 1
    )
    assert "invalid drone pad centre" in caplog.text


@pytest.mark.parametrize(
    "marks",
    [
        None,
        {},
        [None],
        [{"drone_id": "drone", "robot_id": "ground", "frame": "ground/odom"}],
    ],
)
def test_config_load_rejects_missing_or_malformed_pad_list(tmp_path, marks):
    import yaml
    from swarmdeck_server.api.state import load_config

    path = tmp_path / "pads.yaml"
    path.write_text(yaml.safe_dump({"map": {"drone_pads": marks}}))
    with pytest.raises(ValueError, match="map.drone_pads"):
        load_config(path)


@pytest.mark.parametrize("disconnect", [False, True])
def test_stale_or_disconnected_drone_keeps_last_linked_home(disconnect):
    from swarmdeck_server.fleet.registry import Registry

    reg = Registry()
    reg.robots = fleet = robots()
    for r in fleet.values():
        r.live_mapping = live(r.robot_id)
    before = policy({}, fleet, "ground")
    if disconnect:
        reg.disconnect("drone")
    else:
        fleet["drone"].live_mapping = None
    assert policy({}, fleet, "ground")["zones"] == before["zones"]
    fleet["ground"].live_mapping["T_component_navigation"][0][3] = 10
    assert policy({}, fleet, "ground")["zones"][0]["center"] == [-10, 0, 0]
    fleet["ground"].live_mapping["solution_order"] = [3, 1]
    assert not policy({}, fleet, "ground")["zones"]


@pytest.mark.parametrize("restore", ["reload", "edit"])
def test_reset_suspends_operator_mark_until_config_reload_and_alerts(
    monkeypatch, tmp_path, restore
):
    import asyncio
    import yaml
    from unittest.mock import AsyncMock
    from swarmdeck_server.api import state, map_routes
    from swarmdeck_server.fleet.registry import Registry
    from swarmdeck_server.fleet.drone_pads import sync_pad_exclusions

    reg = Registry()
    reg.robots = robots()
    cfg = {
        "map": {
            "drone_pads": [
                {
                    "drone_id": "drone",
                    "robot_id": "ground",
                    "frame": "ground/odom",
                    "center": [3, 4, 0],
                }
            ]
        }
    }
    reg.send = AsyncMock(return_value=True)
    monkeypatch.setattr(state, "registry", reg)
    monkeypatch.setattr(map_routes, "registry", reg)
    monkeypatch.setattr(state, "CONFIG", cfg)
    monkeypatch.setattr(state, "broadcast", AsyncMock())
    monkeypatch.setattr(state, "raise_alert", AsyncMock())
    monkeypatch.setattr(state, "clear_alert", AsyncMock())
    monkeypatch.setattr(state, "_alerts", {})
    asyncio.run(sync_pad_exclusions(state))
    assert reg.robots["ground"].pad_command["zones"]
    asyncio.run(map_routes.retire_robot_epoch("ground", "mission", 1))
    asyncio.run(sync_pad_exclusions(state))
    assert not reg.robots["ground"].pad_command["zones"]
    assert any(
        "suspended after a map reset; re-mark the pad" in str(c)
        for c in state.raise_alert.call_args_list
    )
    aid = state.raise_alert.call_args.args[0]
    state._alerts[aid] = {}
    path = tmp_path / "pads.yaml"
    path.write_text(yaml.safe_dump(cfg))
    if restore == "reload":
        state.load_config(path)
    else:
        cfg["map"]["drone_pads"][0]["center"] = [5, 4, 0]
    asyncio.run(sync_pad_exclusions(state))
    assert reg.robots["ground"].pad_command["zones"]
    state.clear_alert.assert_any_call(aid)


def test_sim_pad_does_not_depend_on_retained_mapping_after_reset():
    fleet = robots()
    cfg = {
        "fleet": {"robot_count": 1, "robot_types": {"robot_0": "drone"}},
        "map": {"start_poses": {"ground": {"x": 0}, "robot_0": {"x": 5}}},
    }
    before = policy(cfg, fleet, "ground")
    fleet["ground"].live_mapping = None
    from swarmdeck_server.fleet.drone_pads import suspend_pad_marks

    suspend_pad_marks(cfg, fleet, "ground")
    assert policy(cfg, fleet, "ground")["zones"] == before["zones"]


def test_transient_missing_home_does_not_withdraw_last_linked_component_pad():
    fleet = robots()
    for robot in fleet.values():
        robot.live_mapping = live(robot.robot_id)
    assert policy({}, fleet, "ground")["zones"]
    fleet["drone"].live_mapping = live("drone", x=10)
    fleet["drone"].live_mapping["home"] = None
    assert policy({}, fleet, "ground")["zones"][0]["center"] == [0, 0, 0]
    fleet["drone"].live_mapping["robot_map_epoch"] = 1
    assert not policy({}, fleet, "ground")["zones"]


@pytest.mark.parametrize("change", ["disabled", "no_drone", "server_restart"])
@pytest.mark.parametrize("reconnect_type", ["agilex_bunker", "unknown", "iridia_drone"])
def test_reconnect_with_inactive_pads_delivers_one_empty_set(change, reconnect_type):
    import asyncio
    from swarmdeck_server.fleet.drone_pads import sync_pad_exclusions
    from swarmdeck_server.fleet.registry import Registry

    reg = Registry()
    sent, held = [], []

    async def receive(command):
        sent.append(command)
        held[:] = command["zones"]

    hello = {
        "robot_id": "ground",
        "robot_type": "agilex_bunker",
        "capabilities": ["pad_exclusions"],
    }
    reg.hello(hello, NS(send_json=receive))
    reg.robots["drone"] = Robot("drone", robot_type="iridia_drone")
    for robot in reg.robots.values():
        robot.live_mapping = live(robot.robot_id)
    state = NS(registry=reg, CONFIG={}, _alerts={})
    asyncio.run(sync_pad_exclusions(state))
    assert held
    reg.disconnect("ground")
    if change == "disabled":
        state.CONFIG = {"fleet": {"drone": {"pad_exclusion_enabled": False}}}
    elif change == "no_drone":
        reg.remove("drone")
    else:
        reg = state.registry = Registry()
    sent.clear()
    reg.hello({**hello, "robot_type": reconnect_type}, NS(send_json=receive))
    asyncio.run(sync_pad_exclusions(state))
    assert not held
    assert len(sent) == 1 and sent[0]["zones"] == []
    for _ in range(2):
        asyncio.run(sync_pad_exclusions(state))
    assert len(sent) == 1


@pytest.mark.parametrize(
    "reason", ["incapable", "disabled", "no_drone", "unknown_platform", "drone"]
)
def test_unserved_robot_clears_pad_retry_alert(reason):
    import asyncio
    from unittest.mock import AsyncMock
    from swarmdeck_server.fleet.drone_pads import sync_pad_exclusions
    from swarmdeck_server.fleet.registry import Registry

    reg = Registry()
    reg.robots = robots()
    ground = reg.robots["ground"]
    cfg = {}
    if reason == "incapable":
        ground.capabilities = []
    elif reason == "disabled":
        cfg = {"fleet": {"drone": {"pad_exclusion_enabled": False}}}
    elif reason == "no_drone":
        reg.remove("drone")
    else:
        ground.robot_type = (
            "unknown" if reason == "unknown_platform" else "iridia_drone"
        )
        if reason == "drone":
            # A lone drone: no other robot's pad to keep it off.
            reg.remove("drone")
    state = NS(registry=reg, CONFIG=cfg, _alerts={"drone_pad_ground": {}})
    cleared = []

    async def clear(aid):
        cleared.append(aid)
        state._alerts.pop(aid)

    state.clear_alert = clear
    reg.send = AsyncMock(return_value=True)
    for _ in range(2):
        asyncio.run(sync_pad_exclusions(state))
    assert cleared == ["drone_pad_ground"]
    reg.send.assert_not_called()


def test_hello_withdrawal_retries_failed_delivery_until_one_success():
    import asyncio
    from unittest.mock import AsyncMock
    from swarmdeck_server.fleet.drone_pads import sync_pad_exclusions
    from swarmdeck_server.fleet.registry import Registry

    reg = Registry()
    robot = reg.hello(
        {
            "robot_id": "ground",
            "robot_type": "agilex_bunker",
            "capabilities": ["pad_exclusions"],
        },
        NS(),
    )
    reg.send = AsyncMock(side_effect=[False, True])
    state = NS(registry=reg, CONFIG={}, _alerts={})
    asyncio.run(sync_pad_exclusions(state))
    assert robot.pad_hello_pending and robot.pad_command is None
    asyncio.run(sync_pad_exclusions(state))
    assert not robot.pad_hello_pending and robot.pad_command["zones"] == []
    asyncio.run(sync_pad_exclusions(state))
    assert reg.send.call_count == 2
