"""Release a fleet-wide Explore one robot at a time.

Robots parked together cannot plan around each other: a neighbour that has not
moved is in nobody's map, so every first route may run through it. The server
knows every pose, so it lets the robot at the head of the group leave first
and releases the next once the previous one has actually cleared the start,
rather than after a fixed time that says nothing about where it got to.
"""

from __future__ import annotations

import asyncio
import math
import time
from typing import Awaitable, Callable, Mapping

Pose = Mapping[str, float]


def departure_order(poses: Mapping[str, Pose]) -> list[str]:
    """Robots ranked from the head of the group to its tail.

    The head is whoever stands farthest along the group's mean heading: that
    robot has nobody in front of it. Robots without a usable pose leave last,
    in name order.
    """
    known = {
        robot: pose
        for robot, pose in poses.items()
        if all(
            isinstance(pose.get(key), (int, float)) and math.isfinite(pose[key])
            for key in ("x", "y", "yaw")
        )
    }
    ahead_x = sum(math.cos(pose["yaw"]) for pose in known.values())
    ahead_y = sum(math.sin(pose["yaw"]) for pose in known.values())
    norm = math.hypot(ahead_x, ahead_y)
    if norm < 1e-6:
        ahead_x, ahead_y, norm = 1.0, 0.0, 1.0
    ranked = sorted(
        known,
        key=lambda robot: (
            # Half-metre rows: spawn jitter must not reorder robots abreast.
            -round(
                2.0 * (known[robot]["x"] * ahead_x + known[robot]["y"] * ahead_y) / norm
            ),
            robot,
        ),
    )
    return ranked + sorted(robot for robot in poses if robot not in known)


def displacement_m(start: Pose | None, current: Pose | None) -> float:
    if not start or not current:
        return 0.0
    try:
        value = math.hypot(current["x"] - start["x"], current["y"] - start["y"])
    except (KeyError, TypeError):
        return 0.0
    return value if math.isfinite(value) else 0.0


async def release_in_turn(
    order: list[str],
    release: Callable[[str], Awaitable[bool]],
    pose_of: Callable[[str], Pose | None],
    *,
    clearance_m: float,
    timeout_s: float,
    interval_s: float = 0.0,
    poll_s: float = 0.25,
    clock: Callable[[], float] = time.monotonic,
    robot_clock: Callable[[str], float | None] = lambda robot: None,
    sleep: Callable[[float], Awaitable[None]] = asyncio.sleep,
) -> list[str]:
    """Release each robot once the one before it has cleared the start, and
    no sooner than `interval_s` after it.

    The interval and the timeout count seconds on the released robot's own
    clock (`robot_clock`: simulated seconds in a simulation, however fast it
    runs), and on the server's `clock` while that robot reports none.

    Returns the robots the release did not reach. A robot that refuses its
    release is asked again at every poll, during the sequence and after it,
    until it accepts or `timeout_s` has passed on the server's clock since its
    turn (a robot that has just reconnected refuses while its mapping
    authority is stale: two Bunkers stood in the hangar for a whole trial,
    fleet6-integ7-r1). A robot that was not reached, or that does not move,
    holds the next one back only until the timeout (or the interval, if
    longer). Cancelling the task stops the sequence: robots not yet released
    stay put.
    """
    refused: dict[str, float] = {}
    undelivered: list[str] = []

    async def ask_again() -> None:
        for robot, turn in list(refused.items()):
            if await release(robot):
                del refused[robot]
            elif clock() - turn >= timeout_s:
                del refused[robot]
                undelivered.append(robot)

    for index, robot in enumerate(order):
        origin = dict(pose_of(robot) or {})
        delivered = await release(robot)
        if not delivered:
            refused[robot] = clock()
        if index + 1 == len(order) or not delivered:
            continue
        released_at, robot_released_at = clock(), robot_clock(robot)

        def waited_s() -> float:
            now = robot_clock(robot)
            if now is None or robot_released_at is None:
                return clock() - released_at
            return now - robot_released_at

        while (waited := waited_s()) < max(timeout_s, interval_s):
            if (
                waited >= interval_s
                and displacement_m(origin, pose_of(robot)) >= clearance_m
            ):
                break
            await sleep(poll_s)
            await ask_again()
    while refused:
        await sleep(poll_s)
        await ask_again()
    return undelivered
