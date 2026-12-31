"""A fleet-wide Explore releases parked robots one at a time, head first."""

import asyncio
import math

from swarmdeck_server.fleet.departure import (
    departure_order,
    displacement_m,
    release_in_turn,
)

SOUTH = -math.pi / 2
BISTRO = {
    "robot_0": {"x": -11.2, "y": 4.0, "yaw": SOUTH},
    "robot_1": {"x": -11.2, "y": 6.0, "yaw": SOUTH},
    "robot_2": {"x": -13.2, "y": 4.0, "yaw": SOUTH},
    "robot_3": {"x": -13.2, "y": 6.0, "yaw": SOUTH},
}


def test_the_front_row_leaves_before_the_back_row():
    # Everyone faces -y: the row at y = 4 stands in front of the row at y = 6.
    assert departure_order(BISTRO) == ["robot_0", "robot_2", "robot_1", "robot_3"]
    # Small spawn disturbances do not reshuffle a row.
    nudged = {**BISTRO, "robot_2": {"x": -13.2, "y": 4.004, "yaw": SOUTH - 0.1}}
    assert departure_order(nudged)[:2] == ["robot_0", "robot_2"]


def test_robots_without_a_pose_leave_last():
    poses = {**BISTRO, "robot_9": {}, "robot_8": {"x": float("nan"), "y": 0, "yaw": 0}}
    assert departure_order(poses)[-2:] == ["robot_8", "robot_9"]
    assert departure_order({}) == []


def test_displacement_tolerates_missing_poses():
    assert displacement_m(None, {"x": 1, "y": 1}) == 0.0
    assert displacement_m({"x": 0, "y": 0}, {"x": 3, "y": 4}) == 5.0


def run_release(
    order,
    moves,
    *,
    reached=lambda robot, now: True,
    timeout_s=30.0,
    interval_s=0.0,
    robot_clock=None,
):
    """Drive release_in_turn on a fake clock. `moves` is metres per second;
    `reached(robot, now)` says whether a release at server time `now` reaches
    the robot; `robot_clock(robot, now)` is the clock that robot reports at
    server time `now`, or None."""
    now = [0.0]
    released: list[tuple[str, float]] = []
    start: dict[str, float] = {}

    async def release(robot):
        if reached(robot, now[0]):
            released.append((robot, now[0]))
            start[robot] = now[0]
            return True
        return False

    def pose_of(robot):
        travelled = (
            (now[0] - start[robot]) * moves.get(robot, 0.0) if robot in start else 0.0
        )
        return {"x": travelled, "y": 0.0}

    async def sleep(seconds):
        now[0] += seconds

    undelivered = asyncio.run(
        release_in_turn(
            order,
            release,
            pose_of,
            clearance_m=5.0,
            timeout_s=timeout_s,
            interval_s=interval_s,
            poll_s=0.5,
            clock=lambda: now[0],
            sleep=sleep,
            **(
                {"robot_clock": lambda robot: robot_clock(robot, now[0])}
                if robot_clock
                else {}
            ),
        )
    )
    return released, undelivered


def test_the_next_robot_waits_until_the_previous_one_has_cleared():
    released, undelivered = run_release(["a", "b", "c"], {"a": 0.5, "b": 1.0, "c": 1.0})
    assert undelivered == []
    assert released == [("a", 0.0), ("b", 10.0), ("c", 15.0)]


def test_a_minimum_interval_staggers_robots_that_clear_quickly():
    # Run 11: the second robot left 12 s after the first, which was still at
    # the doorway. With an interval, clearing early does not release sooner.
    released, _ = run_release(
        ["a", "b", "c"], {"a": 2.0, "b": 2.0, "c": 2.0}, interval_s=30.0
    )
    assert released == [("a", 0.0), ("b", 30.0), ("c", 60.0)]


def test_the_interval_does_not_shorten_the_wait_for_clearance():
    released, _ = run_release(["a", "b"], {"a": 0.1}, timeout_s=60.0, interval_s=30.0)
    assert released == [("a", 0.0), ("b", 50.0)]


def test_a_robot_that_does_not_move_holds_the_rest_only_until_the_timeout():
    released, _ = run_release(["a", "b"], {"a": 0.0}, timeout_s=30.0)
    assert released == [("a", 0.0), ("b", 30.0)]


def test_the_interval_and_the_timeout_count_the_released_robots_own_clock():
    # A simulation at half real time: each robot reports simulated seconds,
    # which pass half as fast as the server's. Thirty seconds of interval or
    # timeout are thirty simulated seconds, so sixty of the server's.
    half = lambda robot, now: 1000.0 + 0.5 * now  # noqa: E731
    released, _ = run_release(
        ["a", "b", "c"], {"a": 2.0, "b": 2.0}, interval_s=30.0, robot_clock=half
    )
    assert released == [("a", 0.0), ("b", 60.0), ("c", 120.0)]
    released, _ = run_release(["a", "b"], {"a": 0.0}, timeout_s=30.0, robot_clock=half)
    assert released == [("a", 0.0), ("b", 60.0)]


def test_a_robot_that_reports_no_clock_is_timed_on_the_servers():
    # Robot a stops reporting 10 s after its release: the wait falls back to
    # the server's seconds since that release, and still ends.
    silent = lambda robot, now: 0.5 * now if now < 10.0 else None  # noqa: E731
    released, _ = run_release(
        ["a", "b"], {"a": 2.0}, interval_s=30.0, robot_clock=silent
    )
    assert released == [("a", 0.0), ("b", 30.0)]


def test_an_unreached_robot_is_reported_and_does_not_delay_the_next():
    released, undelivered = run_release(
        ["a", "b"], {"b": 1.0}, reached=lambda robot, now: robot != "a"
    )
    assert undelivered == ["a"]
    assert released == [("b", 0.0)]


def test_a_robot_that_refuses_its_release_is_asked_again_until_it_accepts():
    # fleet6-integ7-r1: two Bunkers reconnected a second before their turn and
    # refused it (mapping authority stale); they stood in the hangar for the
    # whole trial. Asked again, a robot leaves once it accepts, and the robot
    # after it is not held back meanwhile.
    released, undelivered = run_release(
        ["a", "b"],
        {"a": 1.0, "b": 1.0},
        reached=lambda robot, now: robot != "a" or now >= 4.0,
    )
    assert undelivered == []
    assert released == [("b", 0.0), ("a", 4.0)]


def test_cancelling_the_sequence_leaves_later_robots_parked():
    released: list[str] = []

    async def scenario():
        async def release(robot):
            released.append(robot)
            return True

        task = asyncio.create_task(
            release_in_turn(
                ["a", "b"],
                release,
                lambda robot: {"x": 0.0, "y": 0.0},
                clearance_m=5.0,
                timeout_s=30.0,
                poll_s=0.01,
            )
        )
        await asyncio.sleep(0.05)
        task.cancel()
        try:
            await task
        except asyncio.CancelledError:
            pass

    asyncio.run(scenario())
    assert released == ["a"]
