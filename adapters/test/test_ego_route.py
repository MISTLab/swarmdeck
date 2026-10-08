"""MGG's paths as EGO-Planner goals, and following EGO's progress."""

import math

import pytest

from adapters.ego_route import (
    ARRIVED,
    CONTINUE,
    EGO_NO_REPLAN_M,
    EGO_SETTLED_MPS,
    FAILED,
    NEXT,
    MAX_GOAL_RESENDS,
    EgoRoute,
    ego_waypoints,
    plan_length_m,
)
from adapters.exploration import PlannerPath, PlannerPose


def path(*points):
    return PlannerPath(
        "robot_4/odom",
        1,
        tuple(PlannerPose(x, y, z, 0.0, 0.0, 0.0, 1.0) for x, y, z in points),
    )


def test_waypoints_are_spaced_and_end_at_the_path_end():
    points = ego_waypoints(path((0, 0, 1), (10, 0, 1), (10, 10, 1)), spacing_m=4.0)
    assert points[-1] == (10.0, 10.0, 1.0)
    steps = [math.dist(a, b) for a, b in zip(((0.0, 0.0, 1.0),) + points, points)]
    assert all(step <= 4.0 + 1e-9 for step in steps)
    assert points[0] == pytest.approx((4.0, 0.0, 1.0))


def test_deep_descent_is_split_within_the_rolling_window():
    """EGO's window is 8 m high: a 10 m drop must arrive in reachable steps."""
    points = ego_waypoints(path((0, 0, 1.2), (0.5, 0, -8.8)), max_vertical_m=3.0)
    heights = [1.2] + [p[2] for p in points]
    assert all(abs(b - a) <= 3.0 + 1e-9 for a, b in zip(heights, heights[1:]))
    assert points[-1] == (0.5, 0.0, -8.8)


def test_a_single_pose_path_is_its_own_waypoint():
    assert ego_waypoints(path((2, 3, 1))) == ((2.0, 3.0, 1.0),)


def test_a_waypoint_right_before_the_end_is_dropped():
    points = ego_waypoints(path((0, 0, 1), (4.5, 0, 1)), spacing_m=4.0)
    assert points == ((4.5, 0.0, 1.0),)


def test_scouting_waypoints_keep_to_the_height_band_over_observed_ground():
    from adapters.ego_route import within_height_band

    def ground_at(x, y):
        return 0.0 if x < 8.0 else None

    points = ((0.0, 0.0, 0.2), (5.0, 0.0, 4.0), (9.0, 0.0, 6.0))
    assert within_height_band(points, ground_at, (0.8, 2.5)) == (
        (0.0, 0.0, 0.8),
        (5.0, 0.0, 2.5),
        (9.0, 0.0, 6.0),
    )


def test_plan_length_is_three_dimensional():
    assert plan_length_m(path((0, 0, 0), (3, 4, 0), (3, 4, 12))) == pytest.approx(17.0)


def route():
    return EgoRoute(((4.0, 0.0, 1.0), (8.0, 0.0, 1.0)), "robot_4/odom", 0.0)


def test_the_next_goal_is_handed_over_before_arrival():
    r = route()
    assert r.observe(1.0, (1.0, 0.0, 1.0), "EXEC_TRAJ") == CONTINUE
    assert r.observe(2.0, (2.8, 0.0, 1.0), "EXEC_TRAJ") == NEXT
    assert r.target() == (8.0, 0.0, 1.0) and r.is_final()


def test_the_end_is_reached_within_the_arrival_tolerance():
    r = route()
    r.observe(1.0, (3.0, 0.0, 1.0), "EXEC_TRAJ")
    assert r.observe(2.0, (7.3, 0.0, 1.0), "EXEC_TRAJ") == CONTINUE
    assert r.observe(3.0, (7.7, 0.1, 1.0), "WAIT_TARGET") == ARRIVED


def scouting_leg():
    """A scouting route: EGO waiting within its no-replan radius arrives."""
    return EgoRoute(
        ((1.5, 0.0, 1.0),), "robot_4/odom", 0.0, settled_arrival_m=EGO_NO_REPLAN_M
    )


def test_ego_stopped_short_within_its_no_replan_radius_arrives_once_settled():
    """diag-drone4 §1.2: EGO ended its trajectory 0.5-1.4 m short and sat in
    WAIT_TARGET; each re-send stopped short again. Within EGO's
    thresh_no_replan_meter it never replans, so that stop is final."""
    r = scouting_leg()
    assert r.observe(0.2, (0.0, 0.0, 1.0), "GEN_NEW_TRAJ", speed_mps=0.0) == CONTINUE
    assert r.observe(0.5, (0.4, 0.0, 1.0), "EXEC_TRAJ", speed_mps=1.5) == CONTINUE
    # Still moving where EGO's trajectory ended: not yet.
    assert r.observe(1.0, (0.6, 0.0, 1.0), "WAIT_TARGET", speed_mps=0.5) == CONTINUE
    assert (
        r.observe(1.3, (0.6, 0.0, 1.0), "WAIT_TARGET", speed_mps=EGO_SETTLED_MPS / 2)
        == ARRIVED
    )
    assert r.resends == 0


@pytest.mark.parametrize(
    "why, position, state, current, speed",
    [
        ("beyond the no-replan radius", (0.3, 0.0, 1.0), "WAIT_TARGET", True, 0.0),
        ("EGO's state is another goal's", (0.6, 0.0, 1.0), "WAIT_TARGET", False, 0.0),
        ("still executing", (0.6, 0.0, 1.0), "EXEC_TRAJ", True, 0.0),
        ("speed unknown", (0.6, 0.0, 1.0), "WAIT_TARGET", True, None),
    ],
)
def test_a_short_stop_is_arrival_only_when_final_for_this_goal(
    why, position, state, current, speed
):
    r = scouting_leg()
    assert r.observe(0.2, (0.0, 0.0, 1.0), "EXEC_TRAJ") == CONTINUE
    assert r.observe(1.0, position, state, current, speed) == CONTINUE, why


def test_a_goal_ego_has_not_taken_never_arrives_short():
    """WAIT_TARGET before EGO took the goal is EGO not having it yet."""
    r = scouting_leg()
    assert r.observe(0.5, (0.6, 0.0, 1.0), "WAIT_TARGET", speed_mps=0.0) == CONTINUE


def test_only_a_route_built_for_it_arrives_short():
    """Operator goals and the way home arrive within arrival_m only: they
    are judged against where they were asked for."""
    r = EgoRoute(((1.5, 0.0, 1.0),), "robot_4/odom", 0.0)
    assert r.observe(0.2, (0.0, 0.0, 1.0), "EXEC_TRAJ") == CONTINUE
    assert r.observe(1.0, (0.6, 0.0, 1.0), "WAIT_TARGET", speed_mps=0.0) == CONTINUE


def test_an_intermediate_goal_is_handed_over_not_arrived_at():
    r = EgoRoute(
        ((4.0, 0.0, 1.0), (8.0, 0.0, 1.0)),
        "robot_4/odom",
        0.0,
        settled_arrival_m=EGO_NO_REPLAN_M,
    )
    assert r.observe(0.2, (0.0, 0.0, 1.0), "EXEC_TRAJ") == CONTINUE
    assert r.observe(1.0, (2.0, 0.0, 1.0), "WAIT_TARGET", speed_mps=0.0) == CONTINUE
    assert r.observe(1.5, (3.2, 0.0, 1.0), "WAIT_TARGET", speed_mps=0.0) == NEXT


def test_the_time_ego_waits_short_of_the_goal_is_counted():
    """diag-drone4 §5 G3: about 4 min of hovering short of goals went
    uncounted. Only WAIT_TARGET after EGO took the goal counts: not the
    wait before it took it, not executing."""
    r = EgoRoute(((8.0, 0.0, 1.0),), "robot_4/odom", 0.0)
    r.observe(1.0, (0.0, 0.0, 1.0), "WAIT_TARGET")  # not taken yet
    r.observe(2.0, (0.0, 0.0, 1.0), "EXEC_TRAJ")
    r.observe(3.0, (6.0, 0.0, 1.0), "EXEC_TRAJ")
    assert r.short_of_goal_s == 0.0
    r.observe(3.5, (6.6, 0.0, 1.0), "WAIT_TARGET", speed_mps=0.0)
    r.observe(5.5, (6.6, 0.0, 1.0), "WAIT_TARGET", speed_mps=0.0)
    r.observe(6.0, (6.6, 0.0, 1.0), "WAIT_TARGET", current=False)
    assert r.short_of_goal_s == pytest.approx(2.0)


def test_ego_stuck_planning_is_a_trajectory_failure():
    r = route()
    assert r.observe(1.0, (0.0, 0.0, 1.0), "GEN_NEW_TRAJ") == CONTINUE
    assert r.observe(3.9, (0.0, 0.0, 1.0), "GEN_NEW_TRAJ") == CONTINUE
    assert r.observe(4.1, (0.0, 0.0, 1.0), "REPLAN_TRAJ") == FAILED
    assert r.failure_reason().startswith("trajectory failed")


def test_a_goal_ego_never_takes_is_resent_then_fails():
    """Resent every plan_timeout_s, at most MAX_GOAL_RESENDS times; then a
    goal EGO still has not taken fails 2 x plan_timeout_s after the last."""
    r = route()
    assert r.observe(2.9, (0.0, 0.0, 1.0), "WAIT_TARGET") == CONTINUE
    assert r.observe(3.0, (0.0, 0.0, 1.0), "WAIT_TARGET") == NEXT
    assert r.index == 0 and r.target() == (4.0, 0.0, 1.0)
    assert r.observe(6.0, (0.0, 0.0, 1.0), "WAIT_TARGET") == NEXT
    assert r.observe(9.0, (0.0, 0.0, 1.0), "WAIT_TARGET") == NEXT
    assert r.resends == MAX_GOAL_RESENDS == 3
    assert r.observe(14.9, (0.0, 0.0, 1.0), "WAIT_TARGET") == CONTINUE
    assert r.observe(15.1, (0.0, 0.0, 1.0), "WAIT_TARGET") == FAILED
    assert "did not take" in r.failure_reason()


def test_the_previous_goals_planning_is_never_charged_to_a_route():
    """diag-drone3 §1.2: route 3 failed 'no collision-free trajectory' on
    the GEN_NEW_TRAJ EGO was still grinding for route 2's goal. A state
    that is not this goal's (current=False) is not planning for it."""
    r = route()
    for now in (0.5, 1.5, 2.5):
        assert r.observe(now, (0.0, 0.0, 1.0), "GEN_NEW_TRAJ", current=False) == (
            CONTINUE
        )
    assert r.observe(3.0, (0.0, 0.0, 1.0), "GEN_NEW_TRAJ", current=False) == NEXT
    assert r.observe(4.5, (0.0, 0.0, 1.0), "GEN_NEW_TRAJ", current=False) == (CONTINUE)
    assert r.failure_reason() is None
    # EGO switches to this goal: from now on its planning is the route's.
    assert r.observe(5.0, (0.0, 0.0, 1.0), "GEN_NEW_TRAJ") == CONTINUE
    assert r.observe(8.1, (0.0, 0.0, 1.0), "GEN_NEW_TRAJ") == FAILED
    assert r.failure_reason().startswith("trajectory failed")


def test_a_goal_ego_dropped_is_resent_bounded():
    """diag-drone3 §1.2: a stale cancel left EGO in WAIT_TARGET with route
    4 active; the route waited out its 20 s stall instead of re-sending."""
    r = route()
    assert r.observe(0.5, (0.0, 0.0, 1.0), "GEN_NEW_TRAJ") == CONTINUE
    assert r.observe(1.0, (0.0, 0.0, 1.0), "WAIT_TARGET") == CONTINUE
    assert r.observe(3.9, (0.0, 0.0, 1.0), "WAIT_TARGET") == CONTINUE
    assert r.observe(4.0, (0.0, 0.0, 1.0), "WAIT_TARGET") == NEXT
    assert r.target() == (4.0, 0.0, 1.0) and r.resends == 1
    # Resent: EGO has to take it again before WAIT_TARGET counts as dropped.
    assert r.observe(4.5, (0.0, 0.0, 1.0), "EXEC_TRAJ") == CONTINUE
    assert r.observe(5.0, (0.3, 0.0, 1.0), "WAIT_TARGET") == CONTINUE
    assert r.observe(8.0, (0.3, 0.0, 1.0), "WAIT_TARGET") == NEXT
    assert r.observe(8.5, (0.3, 0.0, 1.0), "EXEC_TRAJ") == CONTINUE
    assert r.observe(9.0, (0.3, 0.0, 1.0), "WAIT_TARGET") == CONTINUE
    assert r.observe(12.0, (0.3, 0.0, 1.0), "WAIT_TARGET") == NEXT
    assert r.resends == MAX_GOAL_RESENDS
    assert r.observe(12.5, (0.3, 0.0, 1.0), "EXEC_TRAJ") == CONTINUE
    # Exhausted: no more resends; the stall window decides.
    for now in (13.0, 16.1, 19.0):
        assert r.observe(now, (0.3, 0.0, 1.0), "WAIT_TARGET") == CONTINUE
    assert r.observe(20.6, (0.3, 0.0, 1.0), "WAIT_TARGET") == FAILED
    assert "no progress" in r.failure_reason()


def test_a_handoff_resets_the_resends():
    r = route()
    assert r.observe(3.0, (1.0, 0.0, 1.0), "WAIT_TARGET") == NEXT
    assert r.resends == 1
    assert r.observe(3.5, (2.8, 0.0, 1.0), "EXEC_TRAJ") == NEXT
    assert r.is_final() and r.resends == 0


def test_planning_between_executions_is_fine():
    r = route()
    r.observe(1.0, (0.0, 0.0, 1.0), "EXEC_TRAJ")
    assert r.observe(2.0, (0.5, 0.0, 1.0), "REPLAN_TRAJ") == CONTINUE
    assert r.observe(2.5, (0.9, 0.0, 1.0), "EXEC_TRAJ") == CONTINUE
    assert r.observe(4.4, (1.2, 0.0, 1.0), "REPLAN_TRAJ") == CONTINUE


# Route spacing against EGO's 8 m rolling window (Task 10 review): every goal
# EGO is handed lies within 3.5 m of the drone's height when it is sent.


def heights_within(heights, limit):
    return all(abs(b - a) <= limit + 1e-9 for a, b in zip(heights, heights[1:]))


@pytest.mark.parametrize("drop", [3.2, 3.5, 6.5, 7.1, 10.0])
def test_no_vertical_step_exceeds_the_limit_near_the_end(drop):
    """Dropping the waypoint just before the end must not merge two vertical
    steps into one beyond the limit."""
    points = ego_waypoints(path((0, 0, 1.0), (0.2, 0, 1.0 - drop)))
    assert heights_within([1.0] + [p[2] for p in points], 3.0)
    assert points[-1] == pytest.approx((0.2, 0.0, 1.0 - drop))


def test_a_climb_along_a_multi_pose_path_stays_within_the_limit():
    plan = path((0, 0, 1), (1, 0, 3), (1.5, 0, 6.5), (1.6, 0, 11.0), (6, 0, 11.0))
    points = ego_waypoints(plan)
    assert heights_within([1.0] + [p[2] for p in points], 3.0)
    assert points[-1] == (6.0, 0.0, 11.0)


def test_the_route_splits_the_first_leg_from_the_drone():
    """MGG's path may start away from the drone: the leg from the drone's
    odometry to the first goal is split too."""
    r = EgoRoute(((0.0, 0.0, -6.0),), "robot_4/odom", 0.0, start=(0.0, 0.0, 1.0))
    heights = [1.0] + [p[2] for p in r.waypoints]
    assert heights_within(heights, 3.0)
    assert r.waypoints[-1] == (0.0, 0.0, -6.0)
    assert abs(r.target()[2] - 1.0) <= 3.5


def test_the_route_splits_steps_the_height_band_widened():
    """within_height_band can pull one goal down to the ground and leave the
    next where MGG put it; the route splits the step it leaves."""
    r = EgoRoute(((4.0, 0.0, 1.0), (8.0, 0.0, 9.0)), "robot_4/odom", 0.0)
    heights = [p[2] for p in r.waypoints]
    assert heights_within(heights, 3.0)
    assert r.waypoints[0] == (4.0, 0.0, 1.0)
    assert r.waypoints[-1] == (8.0, 0.0, 9.0)


def test_the_next_goal_waits_until_it_is_within_reach_of_the_drone_height():
    r = EgoRoute(((0.0, 0.0, -2.0), (0.0, 0.0, -5.0)), "robot_4/odom", 0.0)
    # 1.0 m above the current goal: close enough for a hand-off, but the next
    # goal would be 4 m below the drone.
    assert r.observe(1.0, (0.0, 0.0, -1.0), "EXEC_TRAJ") == CONTINUE
    assert r.index == 0
    assert r.observe(2.0, (0.0, 0.0, -1.6), "EXEC_TRAJ") == NEXT
    assert r.target() == (0.0, 0.0, -5.0)


def test_every_goal_sent_down_a_shaft_is_within_reach():
    """Fly a 10 m descent: each goal, when sent, is within 3.5 m of the
    drone's height."""
    plan = path((0, 0, 1.2), (0.5, 0, -8.8))
    r = EgoRoute(ego_waypoints(plan), "robot_4/odom", 0.0, start=(0.0, 0.0, 1.2))
    z = 1.2
    sent = [(z, r.target()[2])]
    now = 0.0
    outcome = CONTINUE
    while outcome != ARRIVED and now < 200.0:
        now += 0.1
        z = max(r.target()[2], z - 0.1)
        x = 0.5 * (1.2 - z) / 10.0
        outcome = r.observe(now, (x, 0.0, z), "EXEC_TRAJ")
        if outcome == NEXT:
            sent.append((z, r.target()[2]))
    assert outcome == ARRIVED
    assert len(sent) >= 4
    assert all(abs(goal - drone) <= 3.5 for drone, goal in sent)


# EGO's sequential start (Task 9): the first goal after launch waits in
# SEQUENTIAL_START until the startup handshake, up to 10 s. It has not
# started; the goal is re-sent meanwhile.


def test_sequential_start_is_not_a_planning_failure():
    r = route()
    for now in (0.5, 2.0, 3.5, 5.0, 6.5, 8.0, 9.5):
        assert r.observe(now, (0.0, 0.0, 1.0), "SEQUENTIAL_START") in (
            CONTINUE,
            NEXT,
        )
    assert r.observe(10.5, (0.0, 0.0, 1.0), "GEN_NEW_TRAJ") == CONTINUE
    assert r.observe(11.5, (0.0, 0.0, 1.0), "EXEC_TRAJ") == CONTINUE


def test_sequential_start_resends_the_same_goal():
    r = route()
    assert r.observe(1.0, (0.0, 0.0, 1.0), "SEQUENTIAL_START") == CONTINUE
    assert r.observe(3.9, (0.0, 0.0, 1.0), "SEQUENTIAL_START") == CONTINUE
    assert r.observe(4.1, (0.0, 0.0, 1.0), "SEQUENTIAL_START") == NEXT
    assert r.index == 0 and r.target() == (4.0, 0.0, 1.0)
    assert r.observe(5.0, (0.0, 0.0, 1.0), "SEQUENTIAL_START") == CONTINUE


def test_a_sequential_start_that_never_ends_fails():
    r = route()
    outcome = CONTINUE
    now = 0.0
    while outcome != FAILED and now < 30.0:
        now += 0.5
        outcome = r.observe(now, (0.0, 0.0, 1.0), "SEQUENTIAL_START")
    assert outcome == FAILED
    assert 13.0 <= now <= 14.0
    assert "did not take" in r.failure_reason()


# Physical progress (Task 13 review I1): whatever EGO's state, a goal the drone
# does not get at least 0.5 m closer to within the stall window fails, worded
# so that exploration and objective planning replan.


def test_a_drone_executing_without_moving_fails():
    from adapters.exploration import is_physical_no_progress_failure

    r = EgoRoute(((0.0, 0.0, 4.0),), "odom", 0.0, start=(0.0, 0.0, 1.0))
    assert r.observe(1.0, (0.0, 0.0, 1.0), "EXEC_TRAJ") == CONTINUE
    assert r.observe(20.9, (0.0, 0.0, 1.0), "EXEC_TRAJ") == CONTINUE
    assert r.observe(21.1, (0.0, 0.0, 1.0), "EXEC_TRAJ") == FAILED
    assert "no progress" in r.failure_reason()
    assert is_physical_no_progress_failure(r.failure_reason())


def test_a_drone_oscillating_without_getting_closer_fails():
    r = EgoRoute(((10.0, 0.0, 1.0),), "odom", 0.0, stall_s=20.0)
    outcome = CONTINUE
    now = 0.0
    while outcome == CONTINUE and now < 60.0:
        now += 0.5
        x = 0.4 * math.sin(now)  # back and forth, never 0.5 m closer
        outcome = r.observe(now, (x, 0.0, 1.0), "EXEC_TRAJ")
    assert outcome == FAILED and 20.0 < now <= 21.0
    assert "no progress" in r.failure_reason()


def test_an_accepted_goal_left_in_wait_target_fails():
    r = route()
    assert r.observe(1.0, (0.0, 0.0, 1.0), "EXEC_TRAJ") == CONTINUE
    assert r.observe(2.0, (0.6, 0.0, 1.0), "EXEC_TRAJ") == CONTINUE
    assert r.observe(10.0, (0.6, 0.0, 1.0), "WAIT_TARGET") == CONTINUE
    assert r.observe(22.1, (0.6, 0.0, 1.0), "WAIT_TARGET") == FAILED
    assert "no progress" in r.failure_reason()


def test_slow_real_progress_up_a_shaft_never_stalls():
    """0.05 m/s climbing, 0.5 m every 10 s: well within the stall window."""
    plan = path((0, 0, 1.0), (0, 0, 13.0))
    r = EgoRoute(ego_waypoints(plan), "odom", 0.0, start=(0.0, 0.0, 1.0))
    z, now, outcome = 1.0, 0.0, CONTINUE
    while outcome != ARRIVED and now < 400.0:
        now += 1.0
        z = min(13.0, z + 0.05)
        outcome = r.observe(now, (0.0, 0.0, z), "EXEC_TRAJ")
        assert outcome != FAILED, r.failure_reason()
    assert outcome == ARRIVED


def test_a_handoff_restarts_the_stall_window():
    r = route()
    assert r.observe(1.0, (1.0, 0.0, 1.0), "EXEC_TRAJ") == CONTINUE
    assert r.observe(19.0, (2.8, 0.0, 1.0), "EXEC_TRAJ") == NEXT
    # 5.2 m from the new goal: its window starts at the hand-off.
    assert r.observe(38.9, (2.8, 0.0, 1.0), "EXEC_TRAJ") == CONTINUE
    assert r.observe(39.1, (2.8, 0.0, 1.0), "EXEC_TRAJ") == FAILED


def test_the_startup_handshake_does_not_count_as_a_stall():
    r = route()
    for now in range(1, 13):
        assert r.observe(float(now), (0.0, 0.0, 1.0), "SEQUENTIAL_START") != FAILED
    assert r.observe(13.0, (0.0, 0.0, 1.0), "EXEC_TRAJ") == CONTINUE
    assert r.observe(32.9, (0.0, 0.0, 1.0), "EXEC_TRAJ") == CONTINUE
    assert r.observe(33.1, (0.0, 0.0, 1.0), "EXEC_TRAJ") == FAILED


def test_a_shaft_costs_its_climb_and_descent_time_at_cruise():
    """Task 15 carry 3: the return budget prices vertical legs at the drone's
    climb and descent speeds, as metres flown at cruise."""
    from adapters.ego_route import plan_cruise_equivalent_m

    cruise, climb, descent = 3.0, 0.8, 0.4
    down = path((0, 0, 1.3), (0, 0, -8.7))
    up = path((0, 0, -8.7), (0, 0, 1.3))
    assert plan_length_m(down) == pytest.approx(10.0)
    assert plan_cruise_equivalent_m(down, cruise, climb, descent) == pytest.approx(
        10.0 / descent * cruise
    )
    assert plan_cruise_equivalent_m(up, cruise, climb, descent) == pytest.approx(
        10.0 / climb * cruise
    )
    # Horizontal metres stay metres; a sloped leg pays both.
    level = path((0, 0, 1), (6, 8, 1))
    assert plan_cruise_equivalent_m(level, cruise, climb, descent) == pytest.approx(10)
    slope = path((0, 0, 1), (6, 8, 3))
    assert plan_cruise_equivalent_m(slope, cruise, climb, descent) == pytest.approx(
        10.0 + 2.0 / climb * cruise
    )


def test_short_goal_separates_settling_unknown_speed_and_stationary_waste():
    route = EgoRoute([(5, 0, 1)], "odom", 0)
    route.observe(0, (0, 0, 1), "EXEC_TRAJ", speed_mps=1.0)
    route.observe(1, (3, 0, 1), "WAIT_TARGET", speed_mps=0.4)
    route.observe(2, (3, 0, 1), "WAIT_TARGET", speed_mps=0.3)
    assert route.short_of_goal_s == 0
    assert route.settling_s == 1
    route.observe(3, (3, 0, 1), "WAIT_TARGET", speed_mps=0.01)
    route.observe(3.5, (3, 0, 1), "WAIT_TARGET", speed_mps=0.01)
    assert route.short_of_goal_s == 0.5
    route.observe(3.6, (3, 0, 1), "WAIT_TARGET", speed_mps=None)
    assert route.short_of_goal_s == 0.5


@pytest.mark.parametrize(
    "distance,speed,branch",
    [
        (0.3, 0.4, "arrival_0_5m"),
        (0.8, 0.01, "arrival_d2"),
        (1.4, 0.01, "intermediate"),
    ],
)
def test_arrival_branch_and_actual_target_are_observable(distance, speed, branch):
    points = [(5, 0, 1)] + ([(9, 0, 1)] if branch == "intermediate" else [])
    route = EgoRoute(points, "odom", 0, settled_arrival_m=1.0)
    route.observe(0, (0, 0, 1), "EXEC_TRAJ", speed_mps=1.0)
    route.observe(1, (5 - distance, 0, 1), "WAIT_TARGET", speed_mps=speed)
    assert route.last_event == {
        "branch": branch,
        "target": (5.0, 0.0, 1.0),
        "distance_m": pytest.approx(distance),
        "final": branch != "intermediate",
    }


# Lane drone-smooth: a scouting route is never braked at 0.5 m mid-trajectory
# (the adapter's hold was a hard stop, 44 of 92 such arrivals in the SubT
# session), and EGO stopped short within 2 m arrives without the 3 s re-send
# (34 re-sends at a median 1.2 m).


def scouting_route(*points, **kwargs):
    return EgoRoute(
        points or ((5.0, 0.0, 1.0),),
        "robot_4/odom",
        0.0,
        settled_arrival_m=EGO_NO_REPLAN_M,
        scouting=True,
        **kwargs,
    )


def test_a_scouting_route_lets_ego_finish_its_trajectory_within_half_a_metre():
    r = scouting_route()
    assert r.observe(0.2, (0.0, 0.0, 1.0), "EXEC_TRAJ", speed_mps=1.0) == CONTINUE
    # Within 0.5 m and still executing: EGO decelerates to its goal itself.
    assert r.observe(1.0, (4.7, 0.0, 1.0), "EXEC_TRAJ", speed_mps=0.8) == CONTINUE
    assert r.observe(1.2, (4.8, 0.0, 1.0), "REPLAN_TRAJ", speed_mps=0.6) == CONTINUE
    assert r.last_event is None
    # EGO's own completion is the arrival, whatever the drone's speed.
    assert r.observe(1.5, (4.9, 0.0, 1.0), "WAIT_TARGET", speed_mps=0.4) == ARRIVED
    assert r.last_event["branch"] == "arrival_0_5m"


def test_an_operator_route_still_arrives_at_half_a_metre_while_executing():
    r = EgoRoute(((5.0, 0.0, 1.0),), "robot_4/odom", 0.0)
    assert r.observe(0.2, (0.0, 0.0, 1.0), "EXEC_TRAJ") == CONTINUE
    assert r.observe(1.0, (4.7, 0.0, 1.0), "EXEC_TRAJ") == ARRIVED


def test_ego_stopped_short_within_two_metres_arrives_without_a_resend():
    r = scouting_route()
    assert r.observe(0.2, (0.0, 0.0, 1.0), "EXEC_TRAJ", speed_mps=1.0) == CONTINUE
    # EGO's trajectory ended 1.4 m short; the drone is still settling.
    assert r.observe(1.0, (3.6, 0.0, 1.0), "WAIT_TARGET", speed_mps=0.3) == CONTINUE
    # Settled, no progress: the window starts.
    assert r.observe(1.2, (3.6, 0.0, 1.0), "WAIT_TARGET", speed_mps=0.05) == CONTINUE
    assert r.observe(1.6, (3.61, 0.0, 1.0), "WAIT_TARGET", speed_mps=0.05) == (CONTINUE)
    assert r.observe(1.7, (3.61, 0.0, 1.0), "WAIT_TARGET", speed_mps=0.05) == ARRIVED
    assert r.last_event["branch"] == "arrival_stopped_short"
    assert r.last_event["distance_m"] == pytest.approx(1.39)
    assert r.resends == 0


def test_progress_restarts_the_stopped_short_window():
    r = scouting_route()
    r.observe(0.2, (0.0, 0.0, 1.0), "EXEC_TRAJ", speed_mps=1.0)
    assert r.observe(1.0, (3.2, 0.0, 1.0), "WAIT_TARGET", speed_mps=0.1) == CONTINUE
    # Creeping closer (0.1 m) restarts it.
    assert r.observe(1.4, (3.3, 0.0, 1.0), "WAIT_TARGET", speed_mps=0.1) == CONTINUE
    assert r.observe(1.8, (3.3, 0.0, 1.0), "WAIT_TARGET", speed_mps=0.1) == CONTINUE
    assert r.observe(1.9, (3.3, 0.0, 1.0), "WAIT_TARGET", speed_mps=0.1) == ARRIVED


@pytest.mark.parametrize(
    "why, position, state, current, speed",
    [
        ("beyond 2 m", (2.9, 0.0, 1.0), "WAIT_TARGET", True, 0.0),
        ("still executing", (3.6, 0.0, 1.0), "EXEC_TRAJ", True, 0.0),
        ("another goal's state", (3.6, 0.0, 1.0), "WAIT_TARGET", False, 0.0),
        ("speed unknown", (3.6, 0.0, 1.0), "WAIT_TARGET", True, None),
        ("still moving", (3.6, 0.0, 1.0), "WAIT_TARGET", True, 0.3),
    ],
)
def test_stopped_short_needs_ego_done_the_drone_settled_and_within_two_metres(
    why, position, state, current, speed
):
    r = scouting_route()
    r.observe(0.2, (0.0, 0.0, 1.0), "EXEC_TRAJ", speed_mps=1.0)
    for now in (1.0, 1.5, 2.0, 2.5):
        assert r.observe(now, position, state, current, speed) == CONTINUE, why


def test_a_scouting_goal_beyond_two_metres_is_still_resent():
    r = scouting_route()
    r.observe(0.2, (0.0, 0.0, 1.0), "EXEC_TRAJ", speed_mps=1.0)
    assert r.observe(1.0, (2.5, 0.0, 1.0), "WAIT_TARGET", speed_mps=0.0) == CONTINUE
    assert r.observe(4.0, (2.5, 0.0, 1.0), "WAIT_TARGET", speed_mps=0.0) == NEXT
    assert r.resends == 1


def test_an_operator_goal_stopped_short_is_resent_not_arrived():
    r = EgoRoute(((5.0, 0.0, 1.0),), "robot_4/odom", 0.0)
    r.observe(0.2, (0.0, 0.0, 1.0), "EXEC_TRAJ", speed_mps=1.0)
    assert r.observe(1.0, (3.6, 0.0, 1.0), "WAIT_TARGET", speed_mps=0.0) == CONTINUE
    assert r.observe(4.0, (3.6, 0.0, 1.0), "WAIT_TARGET", speed_mps=0.0) == NEXT


def test_stopped_short_applies_to_the_final_goal_only():
    r = scouting_route((5.0, 0.0, 1.0), (9.0, 0.0, 1.0))
    r.observe(0.2, (0.0, 0.0, 1.0), "EXEC_TRAJ", speed_mps=1.0)
    for now in (1.0, 1.5, 2.0):
        assert r.observe(now, (3.4, 0.0, 1.0), "WAIT_TARGET", speed_mps=0.0) == (
            CONTINUE
        )


def test_the_lookahead_covers_braking_and_the_next_plans_latency():
    """Lane drone-smooth: the next MGG route is asked for while the drone
    can still receive it before it has to brake: braking from the current
    speed at the platform's 3 m/s^2, plus the planning latency flown at that
    speed (MGG's replan p90 0.49 s, the reservation settle 0.15 s, EGO's
    replan and the ticks: 0.8 s), plus a margin."""
    from adapters.ego_route import (
        LOOKAHEAD_BRAKE_MPS2,
        LOOKAHEAD_LATENCY_S,
        LOOKAHEAD_MARGIN_M,
        lookahead_distance_m,
    )

    assert LOOKAHEAD_BRAKE_MPS2 == 3.0 and LOOKAHEAD_LATENCY_S == 0.8
    assert lookahead_distance_m(0.0) == pytest.approx(LOOKAHEAD_MARGIN_M)
    assert lookahead_distance_m(1.5) == pytest.approx(0.375 + 1.2 + 0.5)
    assert lookahead_distance_m(3.0) == pytest.approx(1.5 + 2.4 + 0.5)


def test_failed_planning_state_near_goal_never_credits_arrival_or_next():
    r = EgoRoute(((1.0, 0.0, 1.0),), "odom", 0.0)
    r.observe(1.0, (0.0, 0.0, 1.0), "GEN_NEW_TRAJ")
    assert r.observe(2.0, (1.0, 0.0, 1.0), "PLANNING_FAILED") == CONTINUE
    assert r.observe(100.0, (1.0, 0.0, 1.0), "PLANNING_FAILED") == CONTINUE
