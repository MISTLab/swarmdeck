"""Drone-only exploration topic contract, with an in-process subscriber."""

from adapters.test.test_terrain_exclusions import fleet  # noqa: F401
from adapters.test.test_pad_exclusions import message, pads


def subscriber(sent):
    return [msg for topic, msg, _ in sent if topic.endswith("/scouting_exclusions")]


def test_failed_sites_are_local_bounded_expiring_and_do_not_replace_pad(fleet):
    from adapters.scouting_exclusions import ScoutingExclusions

    now, (a, b) = fleet
    zones, sent, _, _ = a
    zones.receive_pads(message())
    pad = pads(sent)[-1]
    zones.bridge.robot_type = "iridia_drone"
    exclusions = ScoutingExclusions(zones.bridge)
    exclusions.clock = lambda: now[0]
    for i in range(20):
        assert exclusions.record_failed_site((10 + i, 2, 3), 0.75, "r0/odom", 60.0)
    output = subscriber(sent)[-1]
    assert output.header.frame_id == "r0/odom"
    assert len(output.poses) == 16
    assert output.poses[0].position.x == 14
    assert output.poses[0].position.z == 0.75
    assert pads(sent)[-1] is pad
    assert len(pad.poses) == 1
    assert not b[1]  # nothing was shared to the ground peer
    count = len(subscriber(sent))
    now[0] += 1
    exclusions.tick()
    assert len(subscriber(sent)) == count + 1  # periodic full-set heartbeat
    now[0] += 59
    exclusions.tick()
    assert not subscriber(sent)[-1].poses
    assert pads(sent)[-1] is pad


def test_heartbeat_stays_within_one_second_between_timer_ticks(fleet):
    from adapters.scouting_exclusions import ScoutingExclusions

    now, (a, _) = fleet
    zones, sent, _, _ = a
    exclusions = ScoutingExclusions(zones.bridge)
    zones.bridge.robot_type = "drone"
    periods = []
    zones.bridge.node.create_timer = (
        lambda period, callback: periods.append(period) or object()
    )
    exclusions.clock = lambda: now[0]
    exclusions.record_failed_site((1, 2, 3), 0.75, "r0/odom", 60.0)
    assert len(periods) == 1
    last = now[0]
    # Publication can occur between timer ticks; the first check is nearly
    # a full period later. Slight roundoff must not push it to 1.2 seconds.
    for _ in range(50):
        now[0] += periods[0] - 1e-9
        before = exclusions.publications
        exclusions.tick()
        assert now[0] - last <= 1.0
        if exclusions.publications > before:
            last = now[0]
    assert len(subscriber(sent)) >= 10


def test_ground_and_wrong_frame_cannot_publish_failed_sites(fleet):
    from adapters.scouting_exclusions import ScoutingExclusions

    _, (a, _) = fleet
    zones, sent, _, _ = a
    exclusions = ScoutingExclusions(zones.bridge)
    assert not exclusions.record_failed_site((1, 2, 3), 1.5, "r0/odom", 60.0)
    zones.bridge.robot_type = "drone"
    assert not exclusions.record_failed_site((1, 2, 3), 1.5, "other/odom", 60.0)
    assert not subscriber(sent)


def test_success_clears_failed_sites_but_not_pads(fleet):
    from adapters.scouting_exclusions import ScoutingExclusions

    _, (a, _) = fleet
    zones, sent, _, _ = a
    zones.receive_pads(message())
    pad = pads(sent)[-1]
    zones.bridge.robot_type = "drone"
    exclusions = ScoutingExclusions(zones.bridge)
    exclusions.record_failed_site((1, 2, 3), 1.5, "r0/odom", 60.0)
    exclusions.clear_failed_sites()
    assert not subscriber(sent)[-1].poses
    assert pads(sent)[-1] is pad
