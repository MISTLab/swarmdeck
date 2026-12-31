from __future__ import annotations

import json

from swarmdeck_server.config.detection import (
    DETECTION_CLASS_FLOORS,
    DETECTION_CLASS_NAMES,
    floor_for,
)
from swarmdeck_server.config.settings import SettingsStore


def test_settings_round_trip_and_validation(tmp_path):
    path = tmp_path / "settings.json"
    store = SettingsStore(path)

    saved = store.save(
        {
            "unattended_threshold_s": 2,
            "alert_suppress_s": -5,
            "robot_count": 9,
            "detection_enabled": False,
            "detection_sensitivity": 1.5,
            "robots": [
                {
                    "id": "alpha",
                    "enabled": True,
                    "type": "ros2",
                    "endpoint": "ws://host/adapter",
                    "color": "#ff0000",
                },
                {
                    "id": "alpha",
                    "enabled": True,
                    "type": "ros2",
                    "endpoint": "duplicate",
                },
                {
                    "id": "beta",
                    "enabled": False,
                    "type": "spot",
                    "endpoint": "ws://spot/adapter",
                },
            ],
        }
    )

    assert saved["unattended_threshold_s"] == 10
    assert saved["alert_suppress_s"] == 0
    assert saved["robot_count"] == 2
    assert saved["detection_enabled"] is False
    assert saved["detection_sensitivity"] == 1.0
    assert [robot["id"] for robot in saved["robots"]] == ["alpha", "beta"]
    assert saved["robots"][0]["color"] == "#ff0000"
    assert saved["robots"][1]["color"] == "#8944ab"
    assert json.loads(path.read_text()) == saved
    assert SettingsStore(path).load() == saved


def test_drive_control_mode_defaults_to_arrows_and_rejects_unknown_modes(tmp_path):
    """The pad is the default because the dashboard is driven from a tablet.

    An unrecognised mode has to fall back rather than reach the dashboard: the
    panel renders one control per known mode, so an unknown one would leave the
    operator with no manual control at all.
    """
    store = SettingsStore(tmp_path / "settings.json")

    assert store.save({})["drive_control_mode"] == "arrows"
    assert (
        store.save({"drive_control_mode": "joystick"})["drive_control_mode"]
        == "joystick"
    )
    assert (
        store.save({"drive_control_mode": "gamepad"})["drive_control_mode"] == "arrows"
    )
    assert store.save({"drive_control_mode": None})["drive_control_mode"] == "arrows"


def test_invalid_settings_fall_back_without_throwing(tmp_path):
    path = tmp_path / "settings.json"
    path.write_text("not json")
    loaded = SettingsStore(path).load()
    assert loaded["robot_count"] == 4
    assert loaded["detection_enabled"] is True
    assert len(loaded["robots"]) == 4


def test_detection_classes_are_filtered_to_the_catalog(tmp_path):
    saved = SettingsStore(tmp_path / "settings.json").save(
        {
            "detection_classes": ["pool_noodle", "not_a_class", "rubber_duck"],
        }
    )

    # Catalog order, not the order they were sent in: the adapters and the
    # dashboard both render this list, and neither should reorder on a save.
    assert saved["detection_classes"] == ["rubber_duck", "pool_noodle"]


def test_an_empty_class_selection_means_every_class(tmp_path):
    """Detection is switched off with detection_enabled, not by emptying this.

    An empty list surviving to the adapters would be a second off switch that
    nothing in the dashboard displays.
    """
    store = SettingsStore(tmp_path / "settings.json")

    assert (
        store.save({"detection_classes": []})["detection_classes"]
        == DETECTION_CLASS_NAMES
    )
    assert (
        store.save({"detection_classes": "duck"})["detection_classes"]
        == DETECTION_CLASS_NAMES
    )
    assert store.save({})["detection_classes"] == DETECTION_CLASS_NAMES


def test_class_floors_default_to_the_catalog_and_clamp(tmp_path):
    store = SettingsStore(tmp_path / "settings.json")

    assert store.save({})["detection_class_floors"] == DETECTION_CLASS_FLOORS

    saved = store.save(
        {
            "detection_class_floors": {
                "rubber_duck": 0.40,
                "wooden_block": 1.5,
                "not_a_class": 0.90,
                "disc_cone": "nope",
            }
        }
    )
    floors = saved["detection_class_floors"]

    assert floors["rubber_duck"] == 0.40
    assert floors["wooden_block"] == 0.95
    assert floors["disc_cone"] == DETECTION_CLASS_FLOORS["disc_cone"]
    assert "not_a_class" not in floors
    assert set(floors) == set(DETECTION_CLASS_FLOORS)


def test_settings_accept_seven_robots_for_mixed_hardware_fleet(tmp_path):
    robots = [
        {"id": f"robot_{index}", "type": "sim", "endpoint": "ws://host/adapter"}
        for index in range(4)
    ] + [
        {"id": "tars_0", "type": "ros1", "endpoint": "ws://host/adapter"},
        {"id": "botman_0", "type": "ros2", "endpoint": "ws://host/adapter"},
        {"id": "aslan_0", "type": "ros2", "endpoint": "ws://host/adapter"},
    ]

    saved = SettingsStore(tmp_path / "settings.json").save(
        {
            "robot_count": 7,
            "robots": robots,
        }
    )

    assert saved["robot_count"] == 7
    assert [robot["id"] for robot in saved["robots"]] == [
        "robot_0",
        "robot_1",
        "robot_2",
        "robot_3",
        "tars_0",
        "botman_0",
        "aslan_0",
    ]
    assert saved["robots"][5]["color"] == "#007aff"
    assert saved["robots"][6]["color"] == "#e07000"


def test_named_hardware_robots_default_to_identity_colors(tmp_path):
    """No colour chosen: the named platforms get their stable identity hue."""
    saved = SettingsStore(tmp_path / "settings.json").save(
        {
            "robot_count": 3,
            "robots": [
                {"id": "spot_0", "type": "spot", "endpoint": "ws://host/adapter"},
                {"id": "botman_0", "type": "ros2", "endpoint": "ws://host/adapter"},
                {"id": "aslan_0", "type": "ros2", "endpoint": "ws://host/adapter"},
            ],
        }
    )

    assert [robot["color"] for robot in saved["robots"]] == [
        "#c9a000",
        "#007aff",
        "#e07000",
    ]


def test_a_chosen_colour_beats_the_identity_default(tmp_path):
    """The identity table is a default, not an override.

    Checking it first made the dialog's colour picker silently inert for
    exactly the three robots the real fleet is made of: the operator picked a
    colour, saved, and the swatch snapped back with nothing explaining why.
    """
    saved = SettingsStore(tmp_path / "settings.json").save(
        {
            "robot_count": 3,
            "robots": [
                {"id": "spot_0", "color": "#ff0000"},
                {"id": "aslan_0", "color": "#00ff00"},
                # Empty string is "unset", not a colour, and still falls back.
                {"id": "botman_0", "color": "  "},
            ],
        }
    )

    assert [robot["color"] for robot in saved["robots"]] == [
        "#ff0000",
        "#00ff00",
        "#007aff",
    ]


def test_named_robots_are_enabled_unless_explicitly_switched_off():
    from swarmdeck_server.config.settings import disabled_robot_ids, is_robot_enabled

    settings = {
        "robots": [
            {"id": "botman_0", "enabled": False},
            {"id": "aslan_0", "enabled": True},
        ]
    }
    assert is_robot_enabled(settings, "botman_0") is False
    assert is_robot_enabled(settings, "aslan_0") is True
    assert is_robot_enabled(settings, "spot_0") is True
    assert disabled_robot_ids(settings) == {"botman_0"}


def test_robot_floors_are_stored_sparsely(tmp_path):
    """Only what the operator actually moved, for robots that exist as keys."""
    saved = SettingsStore(tmp_path / "settings.json").save(
        {
            "detection_robot_floors": {
                "spot_0": {
                    "rubber_duck": 0.80,
                    "not_a_class": 0.50,
                    "disc_cone": "nope",
                },
                # A robot the operator opened and changed nothing on.
                "botman_0": {},
                "": {"rubber_duck": 0.40},
            }
        }
    )

    assert saved["detection_robot_floors"] == {"spot_0": {"rubber_duck": 0.80}}


def test_a_robot_without_an_override_keeps_following_the_fleet(tmp_path):
    """Sparseness is the whole point of the per-robot table.

    A dense copy would pin every robot to whatever the fleet read on the day
    its row was written, so a later fleet-wide change would reach nothing.
    """
    store = SettingsStore(tmp_path / "settings.json")
    saved = store.save(
        {
            "detection_class_floors": {"rubber_duck": 0.30},
            "detection_robot_floors": {"spot_0": {"wooden_block": 0.90}},
        }
    )

    assert floor_for(saved, "spot_0", "wooden_block") == 0.90
    assert floor_for(saved, "spot_0", "rubber_duck") == 0.30
    assert floor_for(saved, "aslan_0", "rubber_duck") == 0.30

    raised = store.save({**saved, "detection_class_floors": {"rubber_duck": 0.55}})

    assert floor_for(raised, "spot_0", "rubber_duck") == 0.55
    assert floor_for(raised, "spot_0", "wooden_block") == 0.90


def test_capture_floors_track_the_lowest_floor_anyone_asked_for(tmp_path):
    saved = SettingsStore(tmp_path / "settings.json").save(
        {
            "detection_class_floors": {"rubber_duck": 0.70},
            "detection_robot_floors": {"spot_0": {"rubber_duck": 0.10}},
        }
    )

    # One robot wants ducks at 0.10, so the whole fleet has to capture there --
    # a detector cannot be asked for evidence per consumer.
    assert saved["detection_capture_floors"]["rubber_duck"] == 0.10
    assert (
        saved["detection_capture_floors"]["wooden_block"]
        == DETECTION_CLASS_FLOORS["wooden_block"]
    )


def test_raising_every_floor_never_raises_what_is_captured(tmp_path):
    """The band between capture and display is what makes a raise reversible.

    If raising a display floor also raised the capture floor, lowering it again
    could only be answered by frames that no longer exist.
    """
    saved = SettingsStore(tmp_path / "settings.json").save(
        {
            "detection_class_floors": {name: 0.95 for name in DETECTION_CLASS_NAMES},
        }
    )

    assert saved["detection_capture_floors"] == DETECTION_CLASS_FLOORS


def test_single_detection_settings_defaults_and_validation(tmp_path):
    store = SettingsStore(tmp_path / "settings.json")
    default = store.load()
    assert default["detection_single_mode"] is False
    assert default["detection_single_name"] == "Target"
    assert default["detection_single_color"] == "#fbbf24"
    assert default["detection_cross_class_merge"] is True

    saved = store.save(
        {
            "detection_single_mode": True,
            "detection_single_name": "False positive target",
            "detection_single_color": "#ff0000",
            "detection_cross_class_merge": False,
        }
    )
    assert saved["detection_single_mode"] is True
    assert saved["detection_single_name"] == "False positive target"
    assert saved["detection_single_color"] == "#ff0000"
    assert saved["detection_cross_class_merge"] is False


def test_comms_settings_defaults_validation_and_payload(tmp_path):
    from swarmdeck_server.config.settings import comms_settings_payload

    store = SettingsStore(tmp_path / "settings.json")
    default = store.load()
    assert default["comms_perfect_debug"] is False
    assert default["comms_disconnect_explore_s"] == 30
    assert default["comms_reconnect_wait_s"] == 20

    saved = store.save(
        {
            "comms_perfect_debug": True,
            "comms_disconnect_explore_s": -5,
            "comms_reconnect_wait_s": 99999,
        }
    )
    assert saved["comms_perfect_debug"] is True
    assert saved["comms_disconnect_explore_s"] == 0
    assert saved["comms_reconnect_wait_s"] == 3600

    payload = comms_settings_payload(saved)
    assert payload == {
        "type": "comms_settings",
        "comms_perfect_debug": True,
        "comms_disconnect_explore_s": 0,
        "comms_reconnect_wait_s": 3600,
    }


def test_registry_broadcast_control_sends_to_connected_adapters():
    import asyncio
    from swarmdeck_server.fleet.registry import Registry

    class FakeSink:
        def __init__(self, fail: bool = False):
            self.fail = fail
            self.sent = []

        async def send_json(self, msg):
            if self.fail:
                raise RuntimeError("socket closed")
            self.sent.append(msg)

    reg = Registry()
    s0, s1 = FakeSink(), FakeSink(fail=True)
    reg.hello({"robot_id": "robot_0"}, s0)
    reg.hello({"robot_id": "robot_1"}, s1)
    msg = {"type": "comms_settings", "comms_perfect_debug": True}
    asyncio.run(reg.broadcast_control(msg))
    assert s0.sent == [msg]
