"""ROS-free Task 8 wire, splice and invalidation-lineage contracts."""

from dataclasses import FrozenInstanceError
from types import SimpleNamespace as NS

import pytest

from adapters.local_path import RETAINED_PATHS, LocalPathSplicer, local_path


def message(
    sequence=5,
    *,
    kind=0,
    parent=0,
    revision=11,
    epoch=1,
    session="session",
    points=range(9),
    prefix=3,
    commit=2.0,
):
    return NS(
        header=NS(frame_id="odom", stamp=NS(sec=2, nanosec=3)),
        session_id=session,
        request_id="request",
        epoch=epoch,
        sequence_id=sequence,
        extends_sequence_id=parent,
        map_revision=revision,
        guidance_sequence_id=7,
        kind=kind,
        prefix_length=prefix,
        commit_length_m=commit,
        poses=[
            NS(
                position=NS(x=float(x), y=0.0, z=0.0),
                orientation=NS(x=0.0, y=0.0, z=0.0, w=1.0),
            )
            for x in points
        ],
        reverse=[False for _ in points],
        reaches_goal=False,
    )


def path(sequence=5, **kwargs):
    return local_path(message(sequence, **kwargs), "odom")


def executing():
    splicer = LocalPathSplicer("session")
    initial = path()
    assert splicer.offer(initial, (0, 0)).accepted
    splicer.accept(initial)
    return splicer, initial


def test_invalidated_parent_rejects_delayed_child():
    splicer, _ = executing()
    splicer.note_invalidation("session", 1, 5, 12)
    decision = splicer.offer(path(6, kind=1, parent=5), (0, 0))
    assert not decision.accepted
    assert decision.reason == "stale map revision"
    assert splicer.executing_invalidated

    splicer, _ = executing()
    child = path(6, kind=1, parent=5)
    assert splicer.offer(child, (0, 0)).accepted
    splicer.accept(child)
    grandchild = path(7, kind=1, parent=6)
    assert splicer.offer(grandchild, (0, 0)).accepted
    splicer.accept(grandchild)
    splicer.note_invalidation("session", 1, 5, 12)
    assert splicer.executing_invalidated
    recertified = path(8, kind=1, parent=7, revision=12)
    assert splicer.offer(recertified, (0, 0)).accepted
    splicer.accept(recertified)
    assert not splicer.executing_invalidated


def test_start_replaces_only_an_invalidated_path():
    splicer, _ = executing()
    assert not splicer.offer(path(6), (0, 0)).accepted
    splicer.note_invalidation("session", 1, 5, 12)
    restart = path(7, revision=12)
    assert splicer.offer(restart, (0, 0)).accepted
    splicer.accept(restart)
    assert not splicer.executing_invalidated


def test_restart_and_session_fences():
    splicer, _ = executing()
    old_session = splicer.offer(path(99, epoch=100, session="old"), (0, 0))
    assert not old_session.accepted
    splicer.note_invalidation("old", 1, 5, 999)
    assert not splicer.executing_invalidated
    restart = path(1, epoch=2, revision=1)
    new_epoch_start = splicer.offer(restart, (0, 0))
    assert new_epoch_start.accepted
    splicer.accept(restart)
    old_epoch = splicer.offer(path(100), (0, 0))
    assert not old_epoch.accepted
    splicer.note_invalidation("session", 1, 5, 999)
    assert not splicer.executing_invalidated
    assert not splicer.offer(path(2, epoch=3, kind=1, parent=1), (0, 0)).accepted


def test_identity_geometry_and_passed_splice():
    splicer, initial = executing()
    duplicate = splicer.offer(initial, (0, 0))
    wrong_parent = splicer.offer(path(6, kind=1, parent=4), (0, 0))
    passed = splicer.offer(path(6, kind=1, parent=5), (2, 0))
    assert not duplicate.accepted
    assert not wrong_parent.accepted
    assert not passed.accepted
    # Monotone progress: rocking back cannot make the missed splice usable.
    assert not splicer.offer(path(6, kind=1, parent=5), (1, 0)).accepted
    bad = message()
    bad.header.frame_id = "map"
    with pytest.raises(ValueError):
        local_path(bad, "odom")
    bad = message()
    bad.reverse.pop()
    with pytest.raises(ValueError):
        local_path(bad, "odom")


@pytest.mark.parametrize("field", ["x", "z", "orientation", "reverse"])
def test_extend_preserves_exact_certified_prefix(field):
    splicer, _ = executing()
    msg = message(6, kind=1, parent=5, commit=3)
    if field == "reverse":
        msg.reverse[1] = True
    elif field == "orientation":
        msg.poses[1].orientation.w = 2.0  # same normalized yaw, not exact wire
    else:
        setattr(msg.poses[1].position, field, 0.001)
    assert not splicer.offer(local_path(msg, "odom"), (0, 0)).accepted


def test_remaining_prefix_and_progress_rebase_after_acknowledgement():
    splicer, _ = executing()
    assert splicer.observe((1.25, 0)) == pytest.approx(1.25)
    child = path(6, kind=1, parent=5, points=range(1, 10))
    assert splicer.offer(child, (1.25, 0)).accepted
    # Offer does not change the executing identity or progress origin.
    assert splicer.observe((1.5, 0)) == pytest.approx(1.5)
    splicer.accept(child)
    assert splicer.observe((1.5, 0)) == pytest.approx(0.5)
    assert not splicer.offer(path(7, kind=1, parent=5), (1.5, 0)).accepted


def test_prefix_cannot_skip_robot_or_shorten_existing_commitment():
    splicer, _ = executing()
    assert not splicer.offer(
        path(6, kind=1, parent=5, points=range(1, 10)), (0, 0)
    ).accepted
    assert not splicer.offer(path(6, kind=1, parent=5, prefix=2), (0, 0)).accepted


def test_break_names_current_and_start_requires_idle_or_new_epoch():
    splicer, _ = executing()
    assert not splicer.offer(path(6), (0, 0)).accepted
    assert not splicer.offer(path(6, kind=2, parent=4), (0, 0)).accepted
    replacement = path(6, kind=2, parent=5, points=range(2, 11))
    assert splicer.offer(replacement, (2, 0)).accepted
    splicer.accept(replacement)
    assert splicer.observe((2, 0)) == 0
    splicer.clear("finished")
    assert splicer.offer(path(7), (0, 0)).accepted
    assert not splicer.offer(path(5), (0, 0)).accepted


def test_invalidation_tombstones_and_watermark_survive_clear():
    splicer, _ = executing()
    splicer.note_invalidation("session", 1, 5, 15)
    splicer.note_invalidation("session", 1, 5, 12)
    splicer.clear("stop")
    assert not splicer.executing_invalidated
    assert splicer.offer(path(6, revision=14), (0, 0)).reason == "stale map revision"
    assert splicer.offer(path(6, revision=15), (0, 0)).accepted
    # An invalidation received before its path is also a tombstone.
    other = LocalPathSplicer("session")
    other.note_invalidation("session", 1, 5, 12)
    other.clear("idle")
    assert other.offer(path(), (0, 0)).reason == "stale map revision"


@pytest.mark.parametrize("intervening", ["clear", "invalidate", "progress"])
def test_accept_rechecks_offer_after_dispatch_races(intervening):
    splicer, _ = executing()
    child = path(6, kind=1, parent=5)
    assert splicer.offer(child, (0, 0)).accepted
    if intervening == "clear":
        splicer.clear("stop")
    elif intervening == "invalidate":
        splicer.note_invalidation("session", 1, 5, 12)
    else:
        splicer.observe((2, 0))
    with pytest.raises(ValueError):
        splicer.accept(child)


def test_accept_requires_successful_offer():
    splicer = LocalPathSplicer("session")
    with pytest.raises(ValueError):
        splicer.accept(path())


@pytest.mark.parametrize(
    "field,value",
    [
        ("kind", 3),
        ("sequence_id", 0),
        ("epoch", -1),
        ("map_revision", -1),
        ("session_id", ""),
        ("request_id", ""),
        ("prefix_length", 10),
        ("prefix_length", 0),
        ("commit_length_m", float("nan")),
        ("commit_length_m", -1),
        ("commit_length_m", 99),
        ("extends_sequence_id", 5),
        ("speed_cap_mps", float("nan")),
        ("speed_cap_mps", -0.5),
        ("speed_cap_from_m", float("nan")),
        ("speed_cap_from_m", -0.5),
    ],
)
def test_malformed_wire_is_rejected(field, value):
    msg = message()
    setattr(msg, field, value)
    with pytest.raises(ValueError):
        local_path(msg, "odom")


def test_conversion_is_frozen_and_copies_wire_geometry():
    msg = message()
    result = local_path(msg, "/odom")
    assert result.session_id == "session" and result.request_id == "request"
    assert result.plan.frame_id == "odom" and result.plan.revision_ns == 2_000_000_003
    assert result.guidance_sequence_id == 7
    msg.poses[0].position.x = 99
    msg.reverse[0] = True
    assert result.poses[0].x == 0 and result.reverse[0] is False
    with pytest.raises(FrozenInstanceError):
        result.sequence_id = 99


def test_speed_cap_and_its_start_are_read_and_a_wire_without_them_has_none():
    """MGG's cap over a crest and where it starts; an older MGG's LocalPath
    has no such fields."""
    msg = message()
    path = local_path(msg, "odom")
    assert (path.speed_cap_mps, path.speed_cap_from_m) == (0.0, 0.0)
    msg.speed_cap_mps = 0.4
    msg.speed_cap_from_m = 1.3
    path = local_path(msg, "odom")
    assert (path.speed_cap_mps, path.speed_cap_from_m) == (0.4, 1.3)


def test_stationary_terminal_start():
    splicer = LocalPathSplicer("session")
    msg = message(points=[0], prefix=1, commit=0)
    msg.reaches_goal = True
    terminal = local_path(msg, "odom")
    assert splicer.offer(terminal, (0, 0)).accepted
    splicer.accept(terminal)
    assert splicer.observe((0, 0)) == 0


def test_future_tombstone_does_not_invalidate_unrelated_current_path():
    splicer = LocalPathSplicer("session")
    splicer.note_invalidation("session", 1, 9, 20)
    initial = path()
    assert splicer.offer(initial, (0, 0)).accepted
    splicer.accept(initial)
    assert not splicer.executing_invalidated
    assert (
        splicer.offer(path(9, kind=1, parent=5), (0, 0)).reason == "stale map revision"
    )


def test_late_invalidation_of_pruned_ancestor_uses_watermark():
    splicer, _ = executing()
    splicer.clear("finished")
    new_root = path(6)
    assert splicer.offer(new_root, (0, 0)).accepted
    splicer.accept(new_root)
    splicer.note_invalidation("session", 1, 5, 12)
    assert splicer.executing_invalidated


def test_foreign_session_cannot_advance_progress_or_replace_pending_offer():
    splicer, _ = executing()
    child = path(6, kind=1, parent=5)
    assert splicer.offer(child, (0, 0)).accepted
    assert not splicer.offer(path(99, session="foreign"), (8, 0)).accepted
    splicer.accept(child)
    assert splicer.observe((0, 0)) == 0


@pytest.mark.parametrize("bad", [float("nan"), float("inf")])
def test_nonfinite_geometry_and_robot_pose_rejected(bad):
    msg = message()
    msg.poses[0].position.z = bad
    with pytest.raises(ValueError):
        local_path(msg, "odom")
    splicer, _ = executing()
    assert not splicer.offer(path(6, kind=1, parent=5), (bad, 0)).accepted


def test_spatial_commitment_on_sloped_path():
    msg = message()
    for pose in msg.poses:
        pose.position.z = pose.position.x * 0.5
    initial = local_path(msg, "odom")
    splicer = LocalPathSplicer("session")
    assert splicer.offer(initial, (0, 0)).accepted
    splicer.accept(initial)
    assert splicer.observe((1, 0)) == pytest.approx(1.25**0.5)


@pytest.mark.parametrize("rejected", [path(), path(7, kind=1, parent=4)])
def test_rejected_offer_preserves_pending_dispatch_ack(rejected):
    splicer, _ = executing()
    pending = path(6, kind=1, parent=5)
    assert splicer.offer(pending, (0, 0)).accepted
    assert not splicer.offer(rejected, (0, 0)).accepted
    splicer.accept(pending)
    assert splicer.offer(path(7, kind=1, parent=6), (0, 0)).accepted


def test_oldest_invalidation_after_ten_path_chain_is_retired():
    splicer = LocalPathSplicer("session")
    for sequence in range(1, 11):
        candidate = path(sequence, kind=0 if sequence == 1 else 1, parent=sequence - 1)
        assert splicer.offer(candidate, (0, 0)).accepted
        splicer.accept(candidate)
    splicer.note_invalidation("session", 1, 1, 12)
    assert not splicer.executing_invalidated
    # The retention-boundary ancestor still propagates genuine map events.
    splicer.note_invalidation("session", 1, 10 - RETAINED_PATHS, 12)
    assert splicer.executing_invalidated


def test_long_splice_chain_has_bounded_ancestor_metadata():
    splicer = LocalPathSplicer("session")
    for sequence in range(1, 101):
        candidate = path(sequence, kind=0 if sequence == 1 else 1, parent=sequence - 1)
        assert splicer.offer(candidate, (0, 0)).accepted
        splicer.accept(candidate)
    assert len(splicer._parents) == RETAINED_PATHS + 1
    assert min(sequence for _, sequence in splicer._parents) == 100 - RETAINED_PATHS


def test_retention_bound_counts_sequences_not_only_accepted_paths():
    splicer = LocalPathSplicer("session")
    initial = path(1)
    assert splicer.offer(initial, (0, 0)).accepted
    splicer.accept(initial)
    latest = path(RETAINED_PATHS + 2, kind=1, parent=1)
    assert splicer.offer(latest, (0, 0)).accepted
    splicer.accept(latest)
    assert len(splicer._parents) == 1
    splicer.note_invalidation("session", 1, 1, 12)
    assert not splicer.executing_invalidated
    # A never-accepted retired path must not poison the session watermark.
    newest = path(RETAINED_PATHS + 3, kind=1, parent=latest.sequence_id)
    assert splicer.offer(newest, (0, 0)).accepted
    splicer.accept(newest)
    splicer.note_invalidation("session", 1, 2, 12)
    assert not splicer.executing_invalidated


@pytest.mark.parametrize("reverse", [False, True])
def test_follow_path_preserves_body_heading_for_forward_and_reverse(
    monkeypatch, reverse
):
    import math
    import sys
    from adapters.exploration import follow_path_goal

    # A recorded body heading remains unchanged when retracing the breadcrumb
    # backwards. FollowPath has no reverse flag: its quaternion must carry this
    # distinction to MPPI's feasible-path-orientation mode.
    msg = message(points=(0, 1, 2))
    heading = 0.7
    direction = -1 if reverse else 1
    msg.reverse = [reverse] * len(msg.poses)
    for index, pose in enumerate(msg.poses):
        pose.position.x = direction * index * math.cos(heading)
        pose.position.y = direction * index * math.sin(heading)
        pose.orientation.z = math.sin(heading / 2)
        pose.orientation.w = math.cos(heading / 2)
    parsed = local_path(msg, "odom")
    monkeypatch.setitem(
        sys.modules,
        "geometry_msgs.msg",
        NS(
            PoseStamped=lambda: NS(
                header=None, pose=NS(position=NS(), orientation=NS())
            )
        ),
    )
    monkeypatch.setitem(
        sys.modules,
        "nav_msgs.msg",
        NS(Path=lambda: NS(header=NS(stamp=NS()), poses=[])),
    )
    monkeypatch.setitem(sys.modules, "nav2_msgs.action", NS(FollowPath=NS(Goal=NS)))
    goal = follow_path_goal(parsed.plan)
    assert goal.path.header.frame_id == "odom"
    assert parsed.reverse == tuple(msg.reverse)
    for source, sent in zip(msg.poses, goal.path.poses):
        assert vars(sent.pose.position) == vars(source.position)
        assert vars(sent.pose.orientation) == vars(source.orientation)
    travel = math.atan2(msg.poses[1].position.y, msg.poses[1].position.x)
    # Body heading is tangent on forward paths and opposite on reverse paths.
    assert (math.cos(travel - heading) < 0) is reverse
