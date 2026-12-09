import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "nodes"))
from drone_path_follower import PathFollower  # noqa: E402

BEND = [(0.0, 0.0, 1.5), (4.0, 0.0, 1.5), (4.0, 4.0, 2.5)]


def on_path(point, points=BEND):
    best = math.inf
    for a, b in zip(points, points[1:]):
        ab = [q - p for p, q in zip(a, b)]
        t = sum((point[k] - a[k]) * ab[k] for k in range(3)) / sum(c * c for c in ab)
        t = min(1.0, max(0.0, t))
        best = min(best, math.dist(point, [a[k] + t * ab[k] for k in range(3)]))
    return best < 1e-9


def test_the_carrot_follows_the_bend_and_never_passes_the_end():
    """Not along a tangent into the wall past the corner, nor past the end
    of the commitment it was handed."""
    follower = PathFollower(cruise_mps=1.5, accel_mps2=1.5, lead_s=1.0)
    pose = BEND[0]
    follower.start(BEND, pose)
    arrived = False
    for _ in range(600):
        carrot, _, arrived = follower.step(pose, 0.02)
        assert on_path(carrot)
        if arrived:
            break
        # A drone that flies a fifth of the way to its setpoint each tick.
        pose = tuple(p + 0.2 * (c - p) for p, c in zip(pose, carrot))
    assert arrived
    assert math.dist(pose, BEND[-1]) <= 0.2


def test_a_new_path_continues_from_the_drones_progress_at_speed():
    follower = PathFollower(cruise_mps=1.5, accel_mps2=1.5, lead_s=1.0)
    follower.start(BEND, (1.0, 0.0, 1.5))
    for _ in range(100):
        follower.step((1.0, 0.0, 1.5), 0.02)
    follower.start(BEND, (2.0, 0.1, 1.5))
    carrot, yaw, _ = follower.step((2.0, 0.1, 1.5), 0.02)
    assert carrot == (3.5, 0.0, 1.5)
    assert yaw == 0.0


def test_a_withdrawn_path_is_not_flown_on():
    """db-b1r: a map change withdrew the path at 1.37 m/s 0.45 m from a wall
    and the drone flew 0.4 m on along the old line, to 0.35 m of it. Withdrawn,
    the follower holds where the drone is and starts the next path from
    rest, not at the old speed along the old line."""
    follower = PathFollower(cruise_mps=1.5, accel_mps2=1.5, lead_s=1.0)
    line = [(0.0, 0.0, 1.5), (10.0, 0.0, 1.5)]
    follower.start(line, line[0])
    pose = line[0]
    for _ in range(150):  # 3 s: at cruise
        follower.step(pose, 0.02)
        pose = (pose[0] + 1.5 * 0.02, 0.0, 1.5)
    assert follower.speed == 1.5
    hold = follower.stop(pose)
    assert hold == pose
    # The next path (MGG's break) starts from rest: its first carrot is at the drone.
    follower.start([pose, (pose[0], 3.0, 1.5)], pose)
    carrot, _, _ = follower.step(pose, 0.02)
    assert math.dist(carrot, pose) < 0.05


def test_high_speed_carrot_does_not_cut_sharp_corner():
    follower = PathFollower(cruise_mps=3.0, accel_mps2=2.0, lead_s=1.0)
    follower.start(BEND, BEND[0])
    for _ in range(100):
        follower.step((0.5, 0.0, 1.5), 0.02)
    assert follower.speed == 3.0
    carrot, _, _ = follower.step((2.5, 0.0, 1.5), 0.02)
    assert carrot == BEND[1]
    pose = (2.5, 0.0, 1.5)
    arrived = False
    for _ in range(600):
        carrot, _, arrived = follower.step(pose, 0.02)
        assert on_path(carrot)
        if arrived:
            break
        pose = tuple(p + 0.2 * (c - p) for p, c in zip(pose, carrot))
    assert arrived
    assert math.dist(pose, BEND[-1]) <= 0.2
