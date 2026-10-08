from dataclasses import replace
from types import SimpleNamespace as NS
import math
import pytest
from adapters.local_motion_fence import LocalMotionFence
from adapters.local_path import EXTEND, local_path
from adapters.test.test_local_motion_fence import QUALIFIED, local_path_for


@pytest.fixture(autouse=True)
def validate_wire_paths(monkeypatch):
    """Every fence input in these controls must also pass the real wire parser."""
    arm = LocalMotionFence.arm

    def checked_arm(fence, session, path):
        names = (
            "session_id",
            "request_id",
            "epoch",
            "sequence_id",
            "extends_sequence_id",
            "map_revision",
            "guidance_sequence_id",
            "kind",
            "prefix_length",
            "commit_length_m",
            "reverse",
            "reaches_goal",
        )
        message = NS(
            **{name: getattr(path, name) for name in names},
            header=NS(frame_id=path.plan.frame_id, stamp=NS(sec=1, nanosec=0)),
            poses=[
                NS(
                    position=NS(x=p.x, y=p.y, z=p.z),
                    orientation=NS(x=p.qx, y=p.qy, z=p.qz, w=p.qw),
                )
                for p in path.poses
            ],
        )
        arm(fence, session, local_path(message, path.plan.frame_id))

    monkeypatch.setattr(LocalMotionFence, "arm", checked_arm)


def paths():
    old = local_path_for([(0, 0), (1, 0), (2, 0), (3, 0)], commit_m=2)
    new = local_path_for(
        [(0, 0), (1, 0), (2, 0), (4, 0), (4, 2), (0.5, 0.1)],
        commit_m=3,
        kind=EXTEND,
        parent=1,
        sequence=2,
        prefix_length=3,
    )
    return old, new


def test_exact_parent_extension_keeps_branch_instead_of_joining_far_loop():
    old, new = paths()
    fence = LocalMotionFence(QUALIFIED)
    fence.arm("s1", old)
    assert fence.observe((0.5, 0.1)) == pytest.approx(0.5)
    fence.arm("s1", new)
    assert fence.observe((0.5, 0.1)) == pytest.approx(0.5)
    # Genuine forward motion after handoff is still counted.
    assert fence.observe((1.5, 0)) == pytest.approx(1.5)


@pytest.mark.parametrize("change", [dict(parent=99), dict(epoch=2), dict(reverse=True)])
def test_missing_exact_parent_proof_retains_conservative_join(change):
    old, new = paths()
    if "parent" in change:
        new = replace(new, extends_sequence_id=change["parent"], sequence_id=100)
    elif "epoch" in change:
        new = replace(new, epoch=change["epoch"])
    else:
        new = replace(new, reverse=(True,) * len(new.poses))
    fence = LocalMotionFence(QUALIFIED)
    fence.arm("s1", old)
    fence.observe((0.5, 0.1))
    fence.arm("s1", new)
    assert fence.observe((0.5, 0.1)) > 6


def test_delayed_acceptance_transfers_current_parent_progress_not_dispatch_pose():
    old, new = paths()
    fence = LocalMotionFence(QUALIFIED)
    fence.arm("s1", old)
    fence.observe((0.5, 0.1))
    # The controller has not accepted the extension yet.
    fence.observe((1.2, 0))
    fence.arm("s1", new)
    assert fence.observe((1.2, 0)) == pytest.approx(1.2)


def test_trimmed_reverse_three_dimensional_prefix_preserves_distance():
    old, new = paths()
    old = replace(
        old,
        poses=tuple(replace(p, z=p.x) for p in old.poses),
        reverse=(True,) * len(old.poses),
    )
    new = replace(
        new,
        poses=tuple(replace(p, z=p.x) for p in new.poses),
        reverse=(True,) * len(new.poses),
    )
    new = replace(new, poses=new.poses[1:], reverse=new.reverse[1:], prefix_length=2)
    fence = LocalMotionFence(QUALIFIED)
    fence.arm("s1", old)
    fence.observe((1.5, 0))
    fence.arm("s1", new)
    assert fence.observe((1.5, 0)) == pytest.approx(0.5 * math.sqrt(2))


def test_new_request_in_same_session_may_extend_exact_parent():
    # LocalPlanningCore::setMode preserves session lineage on continuation;
    # request_id fences replies, not the geometric parent relationship.
    old, new = paths()
    new = replace(new, request_id="next-mode-request")
    fence = LocalMotionFence(QUALIFIED)
    fence.arm("s1", old)
    fence.observe((0.5, 0.1))
    fence.arm("s1", new)
    assert fence.observe((0.5, 0.1)) == pytest.approx(0.5)


@pytest.mark.parametrize("kind", [0, 2])
def test_start_and_break_never_transfer_parent_progress(kind):
    old, new = paths()
    new = replace(
        new,
        kind=kind,
        extends_sequence_id=0 if kind == 0 else 1,
        epoch=2 if kind == 0 else 1,
    )
    fence = LocalMotionFence(QUALIFIED)
    fence.arm("s1", old)
    fence.observe((0.5, 0.1))
    fence.arm("s1", new)
    assert fence.observe((0.5, 0.1)) > 6


def test_invalidated_parent_never_supplies_progress():
    old, new = paths()
    fence = LocalMotionFence(QUALIFIED)
    fence.arm("s1", old)
    fence.observe((0.5, 0.1))
    fence.invalidate()
    fence.arm("s1", new)
    assert fence.observe((0.5, 0.1)) > 6


def test_progress_beyond_retained_prefix_does_not_transfer():
    old, new = paths()
    new = replace(new, poses=new.poses[:-1] + (replace(new.poses[-1], x=2.5),))
    fence = LocalMotionFence(QUALIFIED)
    fence.arm("s1", old)
    fence.observe((2.5, 0.1))
    # Delay before controller acceptance exhausted the retained prefix.
    fence.arm("s1", new)
    assert fence.observe((2.5, 0.1)) > 6


def test_overlapping_repeated_prefix_matches_do_not_choose_an_origin():
    old = local_path_for([(0, 0), (1, 0), (0, 0), (1, 0), (0, 0), (1, 0)], commit_m=3)
    new = local_path_for(
        [(0, 0), (1, 0), (0, 0), (1, 0), (4, 2), (0.5, 0.1)],
        commit_m=4,
        kind=EXTEND,
        parent=1,
        sequence=2,
        prefix_length=4,
    )
    fence = LocalMotionFence(QUALIFIED)
    fence.arm("s1", old)
    for xy in [(0, 0), (1, 0), (0, 0), (0.5, 0.1)]:
        fence.observe(xy)
    assert fence._progress.index == 2
    assert fence._progress.distance_m == pytest.approx(2.5)
    # Prefix matches starts 0 and 2 and both contain current segment 2.
    fence.arm("s1", new)
    assert fence._progress is None
    assert fence.observe((0.5, 0.1)) > 6
