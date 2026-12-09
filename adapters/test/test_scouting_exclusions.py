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


def test_a_wrong_frame_cannot_publish_failed_sites(fleet):
    from adapters.scouting_exclusions import ScoutingExclusions

    _, (a, _) = fleet
    zones, sent, _, _ = a
    exclusions = ScoutingExclusions(zones.bridge)
    assert not exclusions.record_failed_site((1, 2, 3), 1.5, "other/odom", 60.0)
    zones.bridge.robot_type = "drone"
    assert not exclusions.record_failed_site((1, 2, 3), 1.5, "other/odom", 60.0)
    assert not subscriber(sent)


def test_a_ground_robots_wedge_sites_are_its_own_bounded_and_expiring(fleet):
    """ground-escape D3: a ground robot's wedged sites go to its own MGG's
    exploration only, at most ``limit`` of them, each for its TTL; never to a
    peer, never on the pad or terrain topics, and no heartbeat before the
    first site."""
    from adapters.scouting_exclusions import ScoutingExclusions

    now, (a, b) = fleet
    zones, sent, _, _ = a
    zones.receive_pads(message())
    pad = pads(sent)[-1]
    zones.bridge.robot_type = "bunker"
    timers = []
    zones.bridge.node.create_timer = (
        lambda period, callback: timers.append(period) or object()
    )
    exclusions = ScoutingExclusions(zones.bridge)
    exclusions.clock = lambda: now[0]
    assert not timers and not subscriber(sent)
    for i in range(4):
        assert exclusions.record_failed_site(
            (10.0 + i, 2.0, 0.1), 1.0, "r0/odom", 300.0, limit=3
        )
        now[0] += 1.0
    assert len(timers) == 1
    output = subscriber(sent)[-1]
    assert output.header.frame_id == "r0/odom"
    assert [p.position.x for p in output.poses] == [11.0, 12.0, 13.0]
    assert all(p.position.z == 1.0 for p in output.poses)
    assert pads(sent)[-1] is pad
    assert not b[1]  # nothing was shared to the peer
    now[0] += 298.5
    exclusions.tick()
    assert [p.position.x for p in subscriber(sent)[-1].poses] == [13.0]
    now[0] += 1.0
    exclusions.tick()
    assert not subscriber(sent)[-1].poses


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


def test_two_expiring_discs_publish_a_replan_revision_and_bounded_grace(fleet):
    from adapters.scouting_exclusions import ScoutingExclusions

    now, (a, _) = fleet
    exclusions = ScoutingExclusions(a[0].bridge)
    exclusions.clock = lambda: now[0]
    exclusions.record_failed_site((1, 2, 3), 1.5, "r0/odom", 60)
    exclusions.record_failed_site((2, 2, 3), 1.5, "r0/odom", 60)
    revision, deadline = exclusions.replan_state()
    assert deadline == now[0] + 75
    now[0] += 60.2
    exclusions.tick()
    next_revision, deadline = exclusions.replan_state()
    assert next_revision > revision
    assert 14.9 <= deadline - now[0] <= 15.1
    assert not subscriber(a[1])[-1].poses
    now[0] += 1
    exclusions.tick()
    assert exclusions.replan_state() == (next_revision, deadline)


def test_refreshing_same_disc_moves_expiry_budget_without_replanning_geometry(fleet):
    from adapters.scouting_exclusions import ScoutingExclusions

    now, (a, _) = fleet
    exclusions = ScoutingExclusions(a[0].bridge)
    exclusions.clock = lambda: now[0]
    exclusions.record_failed_site((1, 2, 3), 1.5, "r0/odom", 60)
    revision, deadline = exclusions.replan_state()
    now[0] += 10
    exclusions.record_failed_site((1, 2, 3), 1.5, "r0/odom", 60)
    assert exclusions.replan_state() == (revision, deadline + 10)


def test_two_overlapping_discs_expire_and_request_a_plan_within_one_second(
    fleet, monkeypatch
):
    from adapters.scouting_exclusions import ScoutingExclusions
    from adapters.test.test_exploration import rig

    now, (a, _) = fleet
    exclusions = ScoutingExclusions(a[0].bridge)
    exclusions.clock = lambda: now[0]
    exclusions.record_failed_site((1, 2, 3), 1.5, "r0/odom", 60)
    exclusions.record_failed_site((2, 2, 3), 1.5, "r0/odom", 60)
    bridge, explorer = rig()
    bridge.robot_type = "drone"
    bridge._scouting_exclusions = exclusions
    explorer.active = True
    explorer._scouting_revision = exclusions.revision
    expires = now[0] + 60
    # Worst relative phase of the two 0.2 s timers: producer then explorer.
    now[0] = expires + 0.2
    exclusions.tick()
    now[0] += 0.2
    monkeypatch.setattr("adapters.exploration.time.monotonic", lambda: now[0])
    explorer.tick()
    explorer.replan_client.call_async.assert_called_once()
    assert now[0] - expires <= 1
