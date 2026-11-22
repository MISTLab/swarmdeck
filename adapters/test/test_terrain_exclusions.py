"""Fleet no-go centres are transformed, latched, and expire without a new trip."""

import json
import math
import sys
from types import SimpleNamespace as NS

import numpy as np
import pytest

from adapters.terrain_exclusions import TerrainExclusions


@pytest.fixture
def fleet(monkeypatch):
    monkeypatch.setitem(sys.modules, "std_msgs.msg", NS(String=lambda **kw: NS(**kw)))
    monkeypatch.setitem(
        sys.modules,
        "geometry_msgs.msg",
        NS(
            Pose=lambda: NS(position=NS(x=0.0, y=0.0, z=0.0), orientation=NS(w=1.0)),
            PoseArray=lambda: NS(header=NS(frame_id=""), poses=[]),
        ),
    )
    monkeypatch.setitem(
        sys.modules,
        "rclpy.qos",
        NS(QoSProfile=lambda **kw: NS(**kw), DurabilityPolicy=NS(TRANSIENT_LOCAL=7)),
    )
    monkeypatch.setenv("SWARMDECK_PLANNING_FRAME_TEMPLATE", "{robot}/odom")
    now = [1000.0]
    robots = []
    for i in range(2):
        sent, warnings = [], []
        node = NS(
            create_publisher=lambda ty, topic, qos, sent=sent: NS(
                publish=lambda msg: sent.append((topic, msg, qos))
            ),
            create_subscription=lambda *args: None,
            create_timer=lambda *args: NS(),
            get_logger=lambda warnings=warnings: NS(warning=warnings.append),
        )
        authority = {
            "mission_id": "mission",
            "participants": ["r0", "r1"],
            "component_id": "component:shared",
            "navigation_frame": f"r{i}/odom",
            "T_component_navigation": np.eye(4).tolist(),
        }
        authority["T_component_navigation"][0][3] = i * 10
        bridge = NS(
            id=f"r{i}",
            node=node,
            navigation_frame=f"r{i}/odom",
            _route_progress_pose=lambda frame: {"x": 1.0, "y": 2.0, "z": -4.0},
        )
        monkeypatch.setattr(
            "adapters.terrain_exclusions.get_mapping_authority",
            lambda bridge, authority=authority: NS(current=lambda: authority),
        )
        zones = TerrainExclusions(bridge, {})
        zones.now = lambda: now[0]
        robots.append((zones, sent, warnings, authority))
    return now, robots


def test_trip_reaches_both_robots_in_their_own_frames_and_retains_height(fleet):
    now, (a, b) = fleet
    a[0].record_trip()
    wire = next(
        msg for topic, msg, qos in a[1] if topic == "/swarmdeck/terrain_exclusions"
    )
    b[0].receive(wire)
    for robot, x in ((a, 1.0), (b, -9.0)):
        topic, msg, qos = robot[1][-1]
        assert topic.endswith("/mgg/no_go_zones")
        assert msg.header.frame_id == robot[0].frame
        assert qos.depth == 1 and qos.durability == 7
        assert [(p.position.x, p.position.y, p.position.z) for p in msg.poses] == [
            (x, 2.0, -4.0)
        ]
    now[0] += 600
    a[0].tick()
    b[0].tick()
    assert a[1][-1][1].poses == b[1][-1][1].poses == []


def test_a_zone_lasts_its_ttl_in_simulated_seconds_at_a_paced_clock(fleet, monkeypatch):
    """fleet6-integ7-r2 robot_1 (RTF 0.6): its trip zone, counted in wall
    seconds, lasted from sim 626 to 986, 360 simulated seconds."""
    from adapters import terrain_exclusions as te

    _, (a, _b) = fleet
    zones, sent = a[0], a[1]
    del zones.now  # the adapter's own clock: SeenClock on the node clock
    sim, wall = [500.0], [1000.0]
    zones.bridge.node.get_clock = lambda: NS(now=lambda: NS(nanoseconds=round(sim[0] * 1e9)))
    monkeypatch.setattr(te.time, "time", lambda: wall[0])
    monkeypatch.setattr(te.time, "monotonic", lambda: wall[0])

    def run(seconds):  # 0.2 s executor ticks, paced at 0.6
        for _ in range(round(seconds / 0.2)):
            sim[0] += 0.2
            wall[0] += 0.2 / 0.6
            zones.tick()

    def published():
        return next(m for t, m, _ in reversed(sent) if t.endswith("/mgg/no_go_zones")).poses

    zones.tick()
    assert zones.record_trip()
    run(te.TTL_S - 1.0)
    assert published(), "expired before its simulated TTL"
    assert zones.own_zone_expiries(1.0, 2.0) == [pytest.approx(1.0)]
    run(2.0)
    assert published() == []


def test_a_drone_gets_no_terrain_zone(fleet):
    """Where a ground robot tipped is no obstacle to flying over it."""
    _, (a, b) = fleet
    b[0].bridge.robot_type = "iridia_drone"
    a[0].record_trip()
    wire = next(
        msg for topic, msg, qos in a[1] if topic == "/swarmdeck/terrain_exclusions"
    )
    b[0].receive(wire)
    assert len(a[1][-1][1].poses) == 1
    sent = [msg for topic, msg, qos in b[1] if topic.endswith("/mgg/no_go_zones")]
    assert sent and all(msg.poses == [] for msg in sent)
    assert b[0].robot_inside_zone() is False


def test_a_robot_sent_home_gets_no_zone_laid_before_its_home_began(fleet):
    """fleet6-integ14-r2: robot_1's trip zone at (-1.9, -20.2) lay across the
    y = -20 tunnel, the only way home of robots 1 and 2, and robot_0's own at
    (341.1, -39.0) across its only way back; MGG refused every route home
    ("the route enters a no-go zone", from the first second) and each Home
    failed 19-93 s after the command ("no way on for 10 s: ... no_goal"). On
    the way home it crosses those, under the live tilt guard; a zone laid
    during its Home, its own or another robot's, keeps it off as before."""
    _, (a, b) = fleet
    home = [None]
    b[0].bridge.objective_planner = NS(home_generation=lambda: home[0])

    def trip(x, y):  # a tips at (x, y) in its frame; b hears of it
        a[0].bridge._route_progress_pose = lambda frame: {"x": x, "y": y, "z": -4.0}
        assert a[0].record_trip()
        b[0].receive(next(
            msg for topic, msg, _ in reversed(a[1])
            if topic == "/swarmdeck/terrain_exclusions"
        ))

    def projected():
        return sorted((p.position.x, p.position.y) for p in b[1][-1][1].poses)

    trip(1.0, 2.0)  # b's frame: (-9, 2)
    assert projected() == [(-9.0, 2.0)]
    home[0] = 7  # Return Home claimed
    b[0].tick()
    assert projected() == [], "laid before the Home: crossed on the way home"
    assert len(a[1][-1][1].poses) == 1, "the zone is still a's and the fleet's"
    trip(5.0, 2.0)  # another robot's tip during the Home: b's (-5, 2)
    assert projected() == [(-5.0, 2.0)]
    # b tips again at the zone it was crossing: that zone keeps it off now.
    b[0].bridge._route_progress_pose = lambda frame: {"x": -9.0, "y": 2.0, "z": -4.0}
    assert b[0].record_trip() is False  # absorbed by a's first zone
    assert projected() == [(-9.0, 2.0), (-5.0, 2.0)]
    home[0] = 8  # a new Return Home: every zone now was laid before it
    b[0].tick()
    assert projected() == []
    home[0] = None  # a new goal replaced the Home: every zone is back
    b[0].tick()
    assert projected() == [(-9.0, 2.0), (-5.0, 2.0)]


def test_incompatible_frame_skips_and_logs_then_recovers_with_authority(fleet):
    _, (a, b) = fleet
    a[0].record_trip()
    wire = next(
        msg for topic, msg, _ in a[1] if topic == "/swarmdeck/terrain_exclusions"
    )
    b[3]["component_id"] = "component:other"
    b[0].receive(wire)
    assert not b[1][-1][1].poses
    assert b[2]
    b[3]["component_id"] = "component:shared"
    b[0].tick()
    assert len(b[1][-1][1].poses) == 1


def test_wrong_mission_and_nonfinite_centres_cannot_create_discs(fleet):
    _, (a, b) = fleet
    a[0].record_trip()
    wire = next(
        msg for topic, msg, _ in a[1] if topic == "/swarmdeck/terrain_exclusions"
    )
    payload = json.loads(wire.data)
    payload["mission_id"] = "wrong"
    b[0].receive(NS(data=json.dumps(payload)))
    assert not b[0].sources
    payload["mission_id"] = "mission"
    payload["zones"][0]["center"][0] = float("nan")
    b[0].receive(NS(data=json.dumps(payload)))
    assert not b[0].sources


def test_surveyed_deployment_transforms_share_across_unmerged_components(fleet):
    now, (a, b) = fleet
    for robot, shift in ((a, 10.0), (b, 30.0)):
        robot[0].deployment_from_map = np.eye(4)
        robot[0].deployment_from_map[0, 3] = shift
    b[3]["component_id"] = "component:unmerged"
    a[0].record_trip()
    wire = next(
        msg for topic, msg, _ in a[1] if topic == "/swarmdeck/terrain_exclusions"
    )
    b[0].receive(wire)
    assert b[1][-1][1].poses[0].position.x == pytest.approx(-19)
    now[0] += 599
    b[0].receive(wire)  # replaying a retained report must not restart its TTL
    now[0] += 1
    b[0].tick()
    assert b[1][-1][1].poses == []


def test_trip_without_height_is_refused_and_logged(fleet):
    _, (a, _) = fleet
    a[0].bridge._route_progress_pose = lambda frame: {"x": 1.0, "y": 2.0}
    a[0].record_trip()
    assert not a[0].local and not a[1]
    assert any("altitude" in warning for warning in a[2])


def test_fleet_report_before_authority_is_projected_when_authority_arrives(fleet):
    _, (a, b) = fleet
    a[0].record_trip()
    wire = next(
        msg for topic, msg, _ in a[1] if topic == "/swarmdeck/terrain_exclusions"
    )
    b[0].authority.current = lambda: None
    b[0].receive(wire)
    assert b[0].sources
    b[0].authority.current = lambda: b[3]
    b[0].tick()
    assert b[1][-1][1].poses[0].position.x == -9.0


def test_authority_gap_holds_projection_but_never_past_receipt_ttl(fleet):
    now, (a, b) = fleet
    a[0].record_trip()
    wire = next(
        msg for topic, msg, _ in a[1] if topic == "/swarmdeck/terrain_exclusions"
    )
    b[0].receive(wire)
    before = b[1][-1][1]
    b[0].authority.current = lambda: None
    now[0] += 10
    b[0].tick()
    assert b[1][-1][1] is before
    now[0] += 590
    b[0].tick()
    assert b[1][-1][1].poses == []


def _poses(robot):
    return [(p.position.x, p.position.y) for p in robot[1][-1][1].poses]


def test_zone_centre_is_under_the_base(fleet):
    _, (a, b) = fleet
    a[0].bridge._route_progress_pose = lambda frame: {
        "x": 1.0,
        "y": 2.0,
        "z": -4.0,
        "yaw": math.pi / 2,
    }
    assert a[0].record_trip() is True
    ((x, y),) = _poses(a)
    assert (x, y) == pytest.approx((1.0, 2.0))
    wire = next(
        msg for topic, msg, _ in a[1] if topic == "/swarmdeck/terrain_exclusions"
    )
    b[0].receive(wire)
    ((x, y),) = _poses(b)
    assert (x, y) == pytest.approx((-9.0, 2.0))


def test_no_go_reach_comes_from_the_config(fleet, monkeypatch):
    _, (a, _) = fleet
    bridge = a[0].bridge
    monkeypatch.setattr(
        "adapters.terrain_exclusions.get_mapping_authority",
        lambda bridge: NS(current=lambda: a[3]),
    )
    assert TerrainExclusions(bridge, {"no_go_reach_m": 1.8}).no_go_reach_m == 1.8
    assert TerrainExclusions(bridge, {"no_go_reach_m": 0}).no_go_reach_m == 2.2


def test_trip_within_a_metre_of_an_active_zone_adds_none(fleet):
    now, (a, b) = fleet
    pose = {"x": 1.0, "y": 2.0, "z": -4.0, "yaw": 0.0}
    a[0].bridge._route_progress_pose = lambda frame: dict(pose)
    assert a[0].record_trip() is True
    sent = len(a[1])
    # Still tilted in place, and 0.9 m on: the same zone.
    assert a[0].record_trip() is False
    pose["x"] = 1.9
    assert a[0].record_trip() is False
    assert len(a[0].local) == 1 and len(a[1]) == sent
    # 1.2 m away is another place.
    pose["x"] = 2.2
    assert a[0].record_trip() is True
    assert len(a[0].local) == 2
    # A peer's active zone counts too, in the shared frame: b's odom origin is
    # at component x = 10, so b at x = -8.9 stands 0.1 m from a's first zone.
    for topic, msg, _ in a[1]:
        if topic == "/swarmdeck/terrain_exclusions":
            wire = msg
    b[0].receive(wire)
    b[0].bridge._route_progress_pose = lambda frame: {"x": -8.9, "y": 2.0, "z": -4.0}
    assert b[0].record_trip() is False
    assert not b[0].local
    # Once the zone has expired, the same place is recorded again.
    now[0] += 600
    a[0].tick()
    b[0].tick()
    assert b[0].record_trip() is True


def test_robot_inside_zone_uses_the_published_centres_and_reach(fleet):
    _, (a, _) = fleet
    zones = a[0]
    assert zones.no_go_reach_m == 2.2
    assert zones.robot_inside_zone() is False  # no zone yet
    zones.record_trip()  # at (1, 2)
    pose = {"x": 1.0, "y": 2.0, "z": 30.0}  # MGG's discs have no height
    zones.bridge._route_progress_pose = lambda frame: dict(pose)
    assert zones.robot_inside_zone() is True
    pose["x"] = 3.15
    assert zones.robot_inside_zone() is True
    pose["x"] = 3.3
    assert zones.robot_inside_zone() is False
    zones.no_go_reach_m = 2.5
    assert zones.robot_inside_zone() is True
    zones.bridge._route_progress_pose = lambda frame: None
    assert zones.robot_inside_zone() is False


def test_last_trip_zone_names_the_zone_added_or_the_nearest_that_absorbed_it(fleet):
    _, (a, b) = fleet
    zones = a[0]
    assert zones.record_trip() is True
    assert zones.last_trip_zone == pytest.approx((1.0, 2.0, -4.0))
    # A second trip 0.4 m away is absorbed by that zone, which stands for it.
    assert zones.record_trip(pose={"x": 1.4, "y": 2.0, "z": -4.0}) is False
    assert zones.last_trip_zone == pytest.approx((1.0, 2.0, -4.0))
    # Nothing to stand for a trip whose pose is unavailable.
    zones.record_trip(pose={"x": 1.4, "y": 2.0})
    assert zones.last_trip_zone is None
