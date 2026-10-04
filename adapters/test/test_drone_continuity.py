"""Lane drone-smooth: the drone's next exploration route is planned while the
current one is flown and handed to EGO before the drone has to brake.

The SubT session behind it (robot_4, 156 transitions between exploration
routes): the next EGO goal came a median 0.52 s after arrival (MGG's replan
0.35 s, the reservation settle 0.15 s) and EGO commanded zero speed for a
median 1.28 s per transition; 44 arrivals at 0.5 m cancelled EGO
mid-trajectory under the adapter's hold, and 34 goals were re-sent after EGO
stopped about 1.2 m short.

These tests drive the real drone bridge and the real MGG exploration with
a fake MGG (pci_replan futures, command_path messages) and a fake EGO
(ordered command states), on a fake clock.
"""

from concurrent.futures import Future
import json
import time
from types import SimpleNamespace

import pytest

from adapters.test.test_drone_bridge import (  # noqa: F401 (fixtures)
    EgoPausedExploration,
    drone_module,
    ego_rig,
    pose_at,
)
from adapters.ego_route import EgoRoute
from adapters.exploration import PlannerPath, PlannerPose


def level_plan(*xs, y=2.0, z=1.3, revision=1):
    return PlannerPath(
        "robot_4/odom",
        revision,
        tuple(PlannerPose(x, y, z, 0.0, 0.0, 0.0, 1.0) for x in xs),
    )


def continuity_rig(drone_module, sim_module, monkeypatch):
    """A drone bridge on the ordered link to EGO, every command to EGO
    recorded (goals and cancels), EGO's state set by `ego(sequence, state)`
    and the drone placed by `fly(x, speed)` with fresh odometry."""
    from itertools import count

    from adapters.ego_link import OrderedEgoLink

    clock, bridge = ego_rig(drone_module, sim_module, monkeypatch)
    monkeypatch.setattr(drone_module.time, "time", time.time, raising=False)
    bridge.exploration = EgoPausedExploration()
    sent = []
    command = type("Command", (), {"GOAL": 1, "CANCEL": 2})
    bridge.ego_link = OrderedEgoLink(
        sent.append, command, SimpleNamespace(take=count(10).__next__)
    )
    del bridge._send_ego_goal, bridge._publish_ego_cancel
    bridge._pose_msg = lambda x, y, z, yaw: (x, y, z)

    def ego(sequence, state):
        bridge._on_command_state(
            SimpleNamespace(
                command_sequence=sequence, goal_sequence=sequence, state=state
            )
        )

    def fly(x, speed=1.5, y=2.0, z=1.3):
        pose_at(bridge, x, y, z)
        bridge._velocity = (speed, 0.0, 0.0)
        bridge._odom_at = clock[0]

    def goals():
        return [(m.sequence, m.goal) for m in sent if m.command == command.GOAL]

    def cancels():
        return [m.sequence for m in sent if m.command == command.CANCEL]

    def held():
        """Any adapter hold: a setpoint of the adapter's, or the relay
        switched to the adapter (a zero-speed command)."""
        return bridge._publish_setpoint.called or "adapter" in [
            c.args[0] for c in bridge._publish_source.call_args_list
        ]

    return SimpleNamespace(
        clock=clock,
        bridge=bridge,
        ego=ego,
        fly=fly,
        goals=goals,
        cancels=cancels,
        held=held,
    )


# ------------------------------------------------- the bridge's lookahead


def test_the_next_route_is_due_on_the_final_leg_within_the_lookahead(
    drone_module, sim_module, monkeypatch
):
    rig = continuity_rig(drone_module, sim_module, monkeypatch)
    bridge = rig.bridge
    assert bridge.follow_path(level_plan(1.0, 5.0)) == 1
    route = bridge._goal_handle
    rig.ego(10, "EXEC_TRAJ")
    rig.fly(2.0)  # 3 m left at 1.5 m/s: beyond the 2.075 m lookahead
    assert bridge.lookahead_route() is None
    rig.fly(3.2)  # 1.8 m left
    assert bridge.lookahead_route() is route
    # Once per route.
    assert bridge.lookahead_route() is None
    assert bridge.flight_counters()["lookahead_requests"] == 1


@pytest.mark.parametrize(
    "why",
    [
        "operator goal",
        "legacy link",
        "settled",
        "speed unknown",
        "ego waiting",
        "another goal's state",
        "intermediate goal",
        "retreating",
    ],
)
def test_no_lookahead_outside_a_scouting_routes_final_leg_in_flight(
    drone_module, sim_module, monkeypatch, why
):
    rig = continuity_rig(drone_module, sim_module, monkeypatch)
    bridge = rig.bridge
    plan = level_plan(1.0, 5.0)
    if why == "operator goal":
        bridge._objectives[1] = "navigate"
        bridge._goal_generation = 1
        bridge.follow_path(plan, expected_generation=1)
    elif why == "intermediate goal":
        bridge.follow_path(level_plan(1.0, 11.0))
    else:
        bridge.follow_path(plan)
    if why == "legacy link":
        from adapters.ego_link import LegacyEgoLink

        bridge.ego_link = LegacyEgoLink(lambda pose: None, lambda: None)
        bridge._ego_state = "EXEC_TRAJ"
    else:
        rig.ego(10, "WAIT_TARGET" if why == "ego waiting" else "EXEC_TRAJ")
    if why == "another goal's state":
        rig.ego(9, "EXEC_TRAJ")
    x = 7.5 if why == "intermediate goal" else 3.8
    rig.fly(x, speed=0.1 if why == "settled" else 1.5)
    if why == "speed unknown":
        bridge._odom_at = rig.clock[0] - 10.0
    if why == "retreating":
        bridge._retreat.brake(rig.clock[0], (x, 2.0, 1.3), bridge._goal_generation)
    if why == "intermediate goal":
        assert not bridge._goal_handle.is_final()
    assert bridge.lookahead_route() is None


# ---------------------------------------------- the bridge's continuation


def test_a_continuation_takes_over_the_route_without_a_hold_or_a_cancel(
    drone_module, sim_module, monkeypatch
):
    rig = continuity_rig(drone_module, sim_module, monkeypatch)
    bridge = rig.bridge
    generation = bridge.follow_path(level_plan(1.0, 5.0))
    rig.ego(10, "EXEC_TRAJ")
    bridge._ego_tick()
    rig.fly(3.5)
    route = bridge.lookahead_route()
    accepted = bridge.follow_path(
        level_plan(3.5, 9.5, revision=2),
        expected_generation=generation,
        continues=route,
    )
    assert accepted == generation == bridge._goal_generation
    assert bridge.nav_status == "active"
    assert bridge._goal_handle is not route
    assert isinstance(bridge._goal_handle, EgoRoute)
    assert [goal for _seq, goal in rig.goals()] == [(5.0, 2.0, 1.3), (7.5, 2.0, 1.3)]
    assert rig.cancels() == [] and not rig.held()
    assert bridge.flight_counters()["continuations"] == 1
    assert bridge._publish_source.call_count == 1  # No post-goal freshness reset.
    # EGO takes the new goal from its trajectory: the route goes on.
    rig.ego(11, "REPLAN_TRAJ")
    rig.clock[0] += 0.1
    bridge._ego_tick()
    rig.ego(11, "EXEC_TRAJ")
    rig.fly(4.2)
    rig.clock[0] += 0.1
    bridge._ego_tick()
    assert bridge.nav_status == "active" and not rig.held()


def test_a_refused_continuation_leaves_the_current_route_to_end_normally(
    drone_module, sim_module, monkeypatch
):
    rig = continuity_rig(drone_module, sim_module, monkeypatch)
    bridge = rig.bridge
    generation = bridge.follow_path(level_plan(1.0, 5.0))
    route = bridge._goal_handle
    rig.ego(10, "EXEC_TRAJ")
    bridge._ego_tick()
    rig.fly(3.5)
    assert bridge.lookahead_route() is route
    # An occupied start a moment ago by the next route's end.
    bridge._occupied_start_ban = ((9.5, 2.0, 1.3), rig.clock[0] - 1.0)
    assert (
        bridge.follow_path(
            level_plan(3.5, 9.5, revision=2),
            expected_generation=generation,
            continues=route,
        )
        is False
    )
    assert bridge._goal_handle is route and bridge.nav_status == "active"
    assert bridge._nav_failure_reason is None
    assert len(rig.goals()) == 1 and rig.cancels() == [] and not rig.held()
    # EGO finishes its trajectory to the goal: a normal arrival.
    rig.fly(4.8, speed=0.3)
    rig.ego(10, "WAIT_TARGET")
    rig.clock[0] += 0.1
    bridge._ego_tick()
    assert bridge.nav_status == "succeeded"


@pytest.mark.parametrize("identified", [False, True])
def test_a_continuation_ending_where_the_route_ends_is_not_flown(
    drone_module, sim_module, monkeypatch, identified
):
    """MGG may pick the same viewpoint again while the drone is still on its
    way: nothing to continue to."""
    rig = continuity_rig(drone_module, sim_module, monkeypatch)
    bridge = rig.bridge
    bridge.exploration.identified = identified
    failed_sites = []
    monkeypatch.setattr(
        bridge, "_record_failed_site", lambda *args: failed_sites.append(args)
    )
    generation = bridge.follow_path(level_plan(1.0, 5.0))
    route = bridge._goal_handle
    rig.ego(10, "EXEC_TRAJ")
    bridge._ego_tick()
    rig.fly(3.5)
    bridge.lookahead_route()
    assert (
        bridge.follow_path(
            level_plan(3.5, 5.6, revision=2),
            expected_generation=generation,
            continues=route,
        )
        is False
    )
    assert bridge._goal_handle is route and len(rig.goals()) == 1
    assert bridge.flight_counters()["continuations_same_target"] == 1
    assert failed_sites == []


def test_a_continuation_of_a_route_that_has_ended_is_stale(
    drone_module, sim_module, monkeypatch
):
    rig = continuity_rig(drone_module, sim_module, monkeypatch)
    bridge = rig.bridge
    generation = bridge.follow_path(level_plan(1.0, 5.0))
    route = bridge._goal_handle
    rig.ego(10, "EXEC_TRAJ")
    bridge._ego_tick()
    rig.fly(3.5)
    bridge.lookahead_route()
    rig.fly(4.9, speed=0.1)
    rig.ego(10, "WAIT_TARGET")
    rig.clock[0] += 0.1
    bridge._ego_tick()
    assert bridge.nav_status == "succeeded"
    assert (
        bridge.follow_path(
            level_plan(3.5, 9.5, revision=2),
            expected_generation=generation,
            continues=route,
        )
        is None
    )
    assert len(rig.goals()) == 1 and bridge.nav_status == "succeeded"


# ---------------------------------- arrival without the adapter's brake


def test_a_scouting_arrival_waits_for_ego_to_finish_and_holds_nothing(
    drone_module, sim_module, monkeypatch
):
    """Supervisor ruling (a): within 0.5 m EGO is left to finish its
    trajectory, which decelerates to the goal; the arrival is EGO's own
    completion, and no hold or cancel follows a scouting success."""
    rig = continuity_rig(drone_module, sim_module, monkeypatch)
    bridge = rig.bridge
    bridge.follow_path(level_plan(1.0, 5.0))
    rig.ego(10, "EXEC_TRAJ")
    rig.fly(4.7, speed=0.9)
    rig.clock[0] += 0.1
    bridge._ego_tick()
    assert bridge.nav_status == "active" and not rig.held()
    rig.fly(4.9, speed=0.3)
    rig.ego(10, "WAIT_TARGET")
    rig.clock[0] += 0.1
    bridge._ego_tick()
    assert bridge.nav_status == "succeeded"
    assert bridge.flight_counters()["arrival_0_5m"] == 1
    assert rig.cancels() == [] and not rig.held()


def test_ego_stopped_short_of_a_scouting_goal_arrives_without_a_resend(
    drone_module, sim_module, monkeypatch
):
    """Supervisor ruling (b): EGO done 1.4 m short, the drone settled with
    no progress for 0.5 s: arrived, no 3 s re-send."""
    rig = continuity_rig(drone_module, sim_module, monkeypatch)
    bridge = rig.bridge
    bridge.follow_path(level_plan(1.0, 5.0))
    rig.ego(10, "EXEC_TRAJ")
    rig.fly(2.0)
    rig.clock[0] += 0.1
    bridge._ego_tick()
    rig.ego(10, "WAIT_TARGET")
    rig.fly(3.6, speed=0.05)
    for _ in range(6):
        rig.clock[0] += 0.1
        rig.ego(10, "WAIT_TARGET")
        bridge._odom_at = rig.clock[0]
        bridge._ego_tick()
    assert bridge.nav_status == "succeeded"
    counters = bridge.flight_counters()
    assert counters["arrival_stopped_short"] == 1 and counters["ego_resends"] == 0
    assert len(rig.goals()) == 1


def test_an_operator_goal_stopped_short_is_still_resent(
    drone_module, sim_module, monkeypatch
):
    rig = continuity_rig(drone_module, sim_module, monkeypatch)
    bridge = rig.bridge
    bridge._objectives[1] = "navigate"
    bridge._goal_generation = 1
    bridge.follow_path(level_plan(1.0, 5.0), expected_generation=1)
    rig.ego(10, "EXEC_TRAJ")
    rig.clock[0] += 0.1
    bridge._ego_tick()
    rig.fly(3.6, speed=0.0)
    for _ in range(32):
        rig.clock[0] += 0.1
        rig.ego(10, "WAIT_TARGET")
        bridge._odom_at = rig.clock[0]
        bridge._ego_tick()
    assert bridge.nav_status == "active"
    assert bridge.flight_counters()["ego_resends"] == 1
    assert len(rig.goals()) == 2


# ------------------------- the exploration with a fake MGG and a fake EGO


def mgg_path(stamp_s, *xs, frame="robot_4/odom", y=2.0, z=1.3):
    from adapters.test.test_exploration import path

    if not xs:
        return path(frame=frame, stamp=stamp_s, empty=True)
    return path(frame=frame, stamp=stamp_s, points=[(x, y, z) for x in xs])


def explore(rig, monkeypatch, coordinator=None):
    """The real MggExploration on the drone bridge and the rig's clock; its
    start answered by MGG at once, each pci_replan a future in `replans`."""
    import adapters.exploration as exploration_module
    from adapters.test.test_exploration import rig as exploration_rig

    monkeypatch.setattr(
        exploration_module,
        "time",
        SimpleNamespace(monotonic=lambda: rig.clock[0], sleep=time.sleep),
    )
    _mock, explorer = exploration_rig()
    explorer.bridge = rig.bridge
    rig.bridge.exploration = explorer
    explorer.frame = "robot_4/odom"
    explorer.planar_tolerance_m = 0.5
    explorer.coordinator = coordinator
    rig.bridge.node.get_clock().now().nanoseconds = 1_000_000_000

    def answered(_request):
        future = Future()
        future.set_result(SimpleNamespace(success=True, message=""))
        return future

    replans = []

    def replan(_request):
        future = Future()
        replans.append(future)
        return future

    explorer.start_client.call_async.side_effect = answered
    explorer.stop_client.call_async.side_effect = answered
    cancellation_fence(explorer)
    explorer.cancel_planning_client.call_async.side_effect = answered
    explorer.replan_client.call_async.side_effect = replan
    explorer.start()
    assert explorer.active
    return explorer, replans


def step(rig, explorer, x, speed=1.5, sequence=10, state="EXEC_TRAJ"):
    rig.clock[0] += 0.1
    rig.ego(sequence, state)
    rig.fly(x, speed)
    rig.bridge._ego_tick()
    explorer.tick()


def first_route(rig, explorer):
    """MGG's first route, 1 -> 5 m, flown to 3.4 m (1.6 m left)."""
    explorer.on_path(mgg_path(2, 1.0, 5.0))
    assert [goal for _seq, goal in rig.goals()] == [(5.0, 2.0, 1.3)]
    step(rig, explorer, 2.0)


def test_the_next_plan_is_asked_for_before_arrival_and_flown_without_stopping(
    drone_module, sim_module, monkeypatch
):
    rig = continuity_rig(drone_module, sim_module, monkeypatch)
    explorer, replans = explore(rig, monkeypatch)
    first_route(rig, explorer)
    assert replans == []
    step(rig, explorer, 3.4)
    # Asked for while the route is still flown, 1.6 m before its end.
    assert len(replans) == 1
    assert rig.bridge.nav_status == "active"
    assert explorer.executing_plan is not None
    # MGG answers from where the drone is now.
    explorer.on_path(mgg_path(3, 3.6, 9.6))
    replans[0].set_result(SimpleNamespace(success=True, message=""))
    assert [goal for _seq, goal in rig.goals()] == [
        (5.0, 2.0, 1.3),
        (7.6, 2.0, 1.3),
    ]
    assert explorer.executing_plan[0].revision_ns == 3_000_000_000
    assert explorer.executing_goal_generation == rig.bridge._goal_generation
    # No zero-speed command between the two segments: no hold, no cancel,
    # and the first route never ended.
    assert rig.cancels() == [] and not rig.held()
    assert explorer.completed_goal_generation is None
    counters = rig.bridge.flight_counters()
    assert counters["arrival_0_5m"] == counters["arrival_d2"] == 0
    step(rig, explorer, 4.4, sequence=11)
    assert rig.bridge.nav_status == "active" and explorer.active
    assert len(replans) == 1 and not rig.held()


@pytest.mark.parametrize("why", ["refused", "invalid", "failed reply"])
def test_a_refused_or_invalid_next_plan_ends_the_route_normally(
    drone_module, sim_module, monkeypatch, why
):
    rig = continuity_rig(drone_module, sim_module, monkeypatch)
    explorer, replans = explore(rig, monkeypatch)
    first_route(rig, explorer)
    step(rig, explorer, 3.4)
    assert len(replans) == 1
    if why == "refused":
        rig.bridge._occupied_start_ban = ((9.6, 2.0, 1.3), rig.clock[0] - 1.0)
        explorer.on_path(mgg_path(3, 3.6, 9.6))
        replans[0].set_result(SimpleNamespace(success=True, message=""))
    elif why == "invalid":
        explorer.on_path(mgg_path(3, 3.6, 9.6, frame="map"))
        replans[0].set_result(SimpleNamespace(success=True, message=""))
    else:
        replans[0].set_result(
            SimpleNamespace(
                success=False, message="a planning cycle is already running"
            )
        )
    assert explorer.active and rig.bridge.nav_status == "active"
    assert len(rig.goals()) == 1 and not rig.held()
    # The current route ends where it was going, as before the lane.
    step(rig, explorer, 4.6, speed=0.8)
    step(rig, explorer, 4.9, speed=0.2, state="WAIT_TARGET")
    assert rig.bridge.nav_status == "succeeded"
    assert explorer.active
    # A refused request first fences and drains uncertain DDS deliveries.
    if why == "failed reply":
        rig.clock[0] += 1.1
        explorer.tick()
    # And the next route is asked for as after any arrival.
    assert len(replans) == 2
    explorer.on_path(mgg_path(4, 4.9, 8.9))
    assert [goal for _seq, goal in rig.goals()][-1] == (8.9, 2.0, 1.3)


def test_a_next_plan_arriving_after_the_route_ended_is_stale_and_not_flown(
    drone_module, sim_module, monkeypatch
):
    rig = continuity_rig(drone_module, sim_module, monkeypatch)
    explorer, replans = explore(rig, monkeypatch)
    first_route(rig, explorer)
    step(rig, explorer, 3.4)
    assert len(replans) == 1
    step(rig, explorer, 4.9, speed=0.1, state="WAIT_TARGET")
    assert rig.bridge.nav_status == "succeeded"
    # The lookahead's answer comes after the arrival: stale, not flown.
    explorer.on_path(mgg_path(3, 3.4, 9.4))
    assert len(rig.goals()) == 1
    replans[0].set_result(SimpleNamespace(success=True, message=""))
    # A fresh plan is asked for from where the drone is.
    assert len(replans) == 2
    explorer.on_path(mgg_path(4, 4.9, 8.9))
    assert [goal for _seq, goal in rig.goals()][-1] == (8.9, 2.0, 1.3)
    assert explorer.active


def test_an_operator_cancel_during_the_lookahead_wins(
    drone_module, sim_module, monkeypatch
):
    rig = continuity_rig(drone_module, sim_module, monkeypatch)
    explorer, replans = explore(rig, monkeypatch)
    first_route(rig, explorer)
    step(rig, explorer, 3.4)
    assert len(replans) == 1
    rig.bridge.operator_cancel_goal()
    explorer.tick()
    assert not explorer.active
    explorer.on_path(mgg_path(3, 3.6, 9.6))
    replans[0].set_result(SimpleNamespace(success=True, message=""))
    assert len(rig.goals()) == 1
    assert rig.bridge._goal_handle is None


class SettlingCoordinator:
    """Peer reservations: the first route granted at once, the next one
    settling, then `verdict`."""

    def __init__(self):
        self.verdict = "pending"
        self.first = self.token = None
        self.released = []
        self.last_decision_reason = "reservation settling"

    def tick(self):
        pass

    def reserve(self, plan, _generation):
        """One claim at a time, as the real coordinator: the first route is
        granted; proposing another moves the claim, and the first one
        proposed again settles anew (a 'lost' reservation for a route
        under way)."""
        if self.first is None:
            self.first = self.token = plan
        if plan is self.first:
            granted = self.token is plan
            self.last_decision_reason = (
                "reservation granted" if granted else "reservation settling"
            )
            return "granted" if granted else "pending"
        self.token = plan
        self.last_decision_reason = {
            "pending": "reservation settling",
            "granted": "reservation granted",
            "rejected": "conflict won by robot_1",
        }[self.verdict]
        return self.verdict

    def release(self, generation):
        self.released.append(generation)

    def settle_remaining_s(self):
        return None


@pytest.mark.parametrize("verdict", ["granted", "rejected"])
def test_the_next_route_is_flown_only_once_its_reservation_is_granted(
    drone_module, sim_module, monkeypatch, verdict
):
    coordinator = SettlingCoordinator()
    rig = continuity_rig(drone_module, sim_module, monkeypatch)
    explorer, replans = explore(rig, monkeypatch, coordinator)
    first_route(rig, explorer)
    step(rig, explorer, 3.4)
    explorer.on_path(mgg_path(3, 3.6, 9.6))
    replans[0].set_result(SimpleNamespace(success=True, message=""))
    # Settling: not flown, and the current route is not stopped for it.
    step(rig, explorer, 3.7)
    assert len(rig.goals()) == 1
    assert rig.bridge.nav_status == "active" and explorer.executing_plan is not None
    coordinator.verdict = verdict
    step(rig, explorer, 3.9)
    if verdict == "granted":
        assert [goal for _seq, goal in rig.goals()][-1] == (7.6, 2.0, 1.3)
        assert rig.cancels() == [] and not rig.held()
        return
    # Rejected: the current route goes on to its normal end.
    assert len(rig.goals()) == 1 and not rig.held()
    for _ in range(5):
        step(rig, explorer, 4.2)
    assert rig.bridge.nav_status == "active" and explorer.active
    step(rig, explorer, 4.9, speed=0.2, state="WAIT_TARGET")
    assert rig.bridge.nav_status == "succeeded" and explorer.active
    assert len(replans) == 2


def test_mgg_ending_exploration_during_the_lookahead_ends_it_after_the_route(
    drone_module, sim_module, monkeypatch
):
    """MGG's empty path and terminal status answer the lookahead: the drone
    finishes its route, then the session ends as MGG said, not as a failed
    replan."""
    rig = continuity_rig(drone_module, sim_module, monkeypatch)
    explorer, replans = explore(rig, monkeypatch)
    first_route(rig, explorer)
    step(rig, explorer, 3.4)
    explorer.on_path(mgg_path(3))  # empty
    explorer.on_status(
        SimpleNamespace(
            data=json.dumps({"state": "complete", "stamp_ns": 3_000_000_000})
        )
    )
    replans[0].set_result(SimpleNamespace(success=True, message=""))
    assert explorer.active and rig.bridge.nav_status == "active"
    step(rig, explorer, 4.9, speed=0.2, state="WAIT_TARGET")
    # The route arrived, then the session ended (the drone hovers).
    assert rig.bridge.flight_counters()["arrival_0_5m"] == 1
    assert not explorer.active and explorer.status == "complete"
    assert explorer.end[0] == "complete"
    assert len(replans) == 1


@pytest.mark.parametrize("reply_first", [True, False])
def test_retired_lookahead_waits_for_both_deliveries(
    drone_module, sim_module, monkeypatch, reply_first
):
    rig = continuity_rig(drone_module, sim_module, monkeypatch)
    explorer, replans = explore(rig, monkeypatch)
    first_route(rig, explorer)
    step(rig, explorer, 3.4)
    step(rig, explorer, 4.9, speed=0.1, state="WAIT_TARGET")
    if reply_first:
        replans[0].set_result(SimpleNamespace(success=True, message=""))
        assert len(replans) == 1
    explorer.on_path(mgg_path(3, 3.4, 9.4))
    assert len(rig.goals()) == 1
    if not reply_first:
        replans[0].set_result(SimpleNamespace(success=True, message=""))
    assert len(replans) == 2
    explorer.on_path(mgg_path(4, 4.9, 8.9))
    assert len(rig.goals()) == 2


def test_refusal_revokes_path_during_reservation_settle(
    drone_module, sim_module, monkeypatch
):
    coordinator = SettlingCoordinator()
    rig = continuity_rig(drone_module, sim_module, monkeypatch)
    explorer, replans = explore(rig, monkeypatch, coordinator)
    first_route(rig, explorer)
    step(rig, explorer, 3.4)
    explorer.on_path(mgg_path(3, 3.6, 9.6))
    replans[0].set_result(SimpleNamespace(success=False, message="refused"))
    coordinator.verdict = "granted"
    step(rig, explorer, 3.7)
    assert explorer.continuation is None
    assert len(rig.goals()) == 1 and not rig.held()


def cancellation_fence(explorer):
    from unittest.mock import Mock

    future = Future()
    explorer.cancel_planning_client = Mock()
    explorer.cancel_planning_client.service_is_ready.return_value = True
    explorer.cancel_planning_client.call_async.return_value = future
    explorer.lookahead_drain_s = 1.0
    return future


def wait_for_planner(rig, explorer, seconds):
    # Keep EGO's independent heartbeat alive while MGG is unresponsive.
    for _ in range(round(seconds * 10)):
        rig.clock[0] += 0.1
        rig.ego(10, "EXEC_TRAJ")
        explorer.tick()


def test_timeout_drains_late_path_then_allows_fresh_at_arrival_plan(
    drone_module, sim_module, monkeypatch
):
    rig = continuity_rig(drone_module, sim_module, monkeypatch)
    explorer, replans = explore(rig, monkeypatch)
    cancel = cancellation_fence(explorer)
    first_route(rig, explorer)
    step(rig, explorer, 3.4)
    wait_for_planner(rig, explorer, 11)
    explorer.cancel_planning_client.call_async.assert_called_once()
    cancel.set_result(SimpleNamespace(success=True, message="cancelled"))
    step(rig, explorer, 4.9, speed=0.1, state="WAIT_TARGET")
    explorer.on_path(mgg_path(3, 3.4, 9.4))
    assert len(rig.goals()) == 1 and len(replans) == 1
    rig.clock[0] += 1.1
    explorer.tick()
    assert len(replans) == 2 and explorer.active
    explorer.on_path(mgg_path(4, 4.9, 8.9))
    assert len(rig.goals()) == 2


@pytest.mark.parametrize("failure", ["unavailable", "unanswered"])
def test_cancel_fence_failure_blocks_after_arrival_with_alert(
    drone_module, sim_module, monkeypatch, failure
):
    rig = continuity_rig(drone_module, sim_module, monkeypatch)
    explorer, replans = explore(rig, monkeypatch)
    cancellation_fence(explorer)
    if failure == "unavailable":
        explorer.cancel_planning_client.service_is_ready.return_value = False
    first_route(rig, explorer)
    step(rig, explorer, 3.4)
    wait_for_planner(rig, explorer, 11)
    if failure == "unanswered":
        wait_for_planner(rig, explorer, 11)
    explorer.on_path(mgg_path(3, 3.4, 9.4))
    assert len(rig.goals()) == 1 and rig.bridge.nav_status == "active"
    step(rig, explorer, 4.9, speed=0.1, state="WAIT_TARGET")
    assert not explorer.active and explorer.status == "blocked"
    assert "cancel_exploration_planning" in explorer.end[1]
    assert "planning_cancel_failed" in {
        alert.code for alert in rig.bridge.supervisor.alerts()
    }
    assert len(replans) == 1


def test_handover_checks_actual_connector_against_occupied_start_ban(
    drone_module, sim_module, monkeypatch
):
    rig = continuity_rig(drone_module, sim_module, monkeypatch)
    bridge = rig.bridge
    owner = bridge.follow_path(level_plan(1, 6, y=0))
    rig.ego(10, "EXEC_TRAJ")
    rig.fly(5, y=0)
    route = bridge._goal_handle
    bridge._occupied_start_ban = ((4.51, 2, 1.3), rig.clock[0])
    plan = PlannerPath(
        "robot_4/odom",
        2,
        tuple(PlannerPose(x, y, 1.3, 0, 0, 0, 1) for x, y in [(3, 0), (3, 4), (5, 4)]),
    )
    assert bridge.follow_path(plan, expected_generation=owner, continues=route) is False
    assert bridge._goal_handle is route and len(rig.goals()) == 1
    assert bridge._occupied_start_ban is not None


@pytest.mark.parametrize("during_publish", [False, True])
def test_occupied_start_is_processed_before_continuation(
    drone_module, sim_module, monkeypatch, during_publish
):
    rig = continuity_rig(drone_module, sim_module, monkeypatch)
    bridge = rig.bridge
    owner = bridge.follow_path(level_plan(1, 5))
    rig.ego(10, "EXEC_TRAJ")
    rig.fly(3.5)
    route = bridge._goal_handle
    if during_publish:
        prepare = bridge.ego_link.prepare_goal

        def receive_before_publish(pose):
            prepared = prepare(pose)
            rig.ego(10, "OCCUPIED_START")
            return prepared

        monkeypatch.setattr(bridge.ego_link, "prepare_goal", receive_before_publish)
    else:
        rig.ego(10, "OCCUPIED_START")
    assert (
        bridge.follow_path(
            level_plan(3.5, 9.5), expected_generation=owner, continues=route
        )
        is None
    )
    assert len(rig.goals()) == 1
    assert bridge._retreat.active or bridge.nav_status == "failed"
    assert bridge._occupied_start_ban is not None
    assert bridge.flight_counters()["failed_sites"] >= 1


@pytest.mark.parametrize("release", ["release", "deadman"])
@pytest.mark.parametrize("cancel", ["operator_cancel_goal", "stop"])
def test_cancel_replaces_soft_release_with_current_position_hold(
    drone_module, sim_module, monkeypatch, release, cancel
):
    rig = continuity_rig(drone_module, sim_module, monkeypatch)
    bridge = rig.bridge
    rig.fly(3.5, speed=1)
    bridge.drive(1, 0)
    if release == "release":
        bridge.drive(0, 0)
    else:
        rig.clock[0] += 0.5
        rig.fly(3.5, speed=1)
        bridge.drive_watchdog()
    assert bridge._publish_setpoint.call_args.args[0].x > 3.5
    getattr(bridge, cancel)()
    assert bridge._publish_setpoint.call_args.args[0].x == 3.5


@pytest.mark.parametrize("reply_first", [False, True])
def test_handover_requires_successful_reply_and_path(
    drone_module, sim_module, monkeypatch, reply_first
):
    rig = continuity_rig(drone_module, sim_module, monkeypatch)
    explorer, replans = explore(rig, monkeypatch)
    first_route(rig, explorer)
    step(rig, explorer, 3.4)
    if reply_first:
        replans[0].set_result(SimpleNamespace(success=True, message=""))
    else:
        explorer.on_path(mgg_path(3, 3.6, 9.6))
    assert len(rig.goals()) == 1
    if reply_first:
        explorer.on_path(mgg_path(3, 3.6, 9.6))
    else:
        replans[0].set_result(SimpleNamespace(success=True, message=""))
    assert len(rig.goals()) == 2 and not rig.held()


def test_retired_reply_cannot_revive_request_and_drain_requires_quiet(
    drone_module, sim_module, monkeypatch
):
    rig = continuity_rig(drone_module, sim_module, monkeypatch)
    explorer, replans = explore(rig, monkeypatch)
    cancel = cancellation_fence(explorer)
    first_route(rig, explorer)
    step(rig, explorer, 3.4)
    replans[0].set_running_or_notify_cancel()
    wait_for_planner(rig, explorer, 11)
    step(rig, explorer, 4.9, speed=0.1, state="WAIT_TARGET")
    cancel.set_result(SimpleNamespace(success=True, message=""))
    replans[0].set_result(SimpleNamespace(success=True, message=""))
    rig.clock[0] += 0.9
    explorer.on_path(mgg_path(3, 3.4, 9.4))
    rig.clock[0] += 0.2
    explorer.tick()
    assert len(replans) == len(rig.goals()) == 1
    rig.clock[0] += 0.9
    explorer.tick()
    assert len(replans) == 2 and len(rig.goals()) == 1


@pytest.mark.parametrize("leaves_wall", [False, True])
def test_handover_connector_obeys_departure_rule(
    drone_module, sim_module, monkeypatch, leaves_wall
):
    from adapters.test.test_drone_bridge import beside_a_pillar, scouting_route

    rig = continuity_rig(drone_module, sim_module, monkeypatch)
    bridge = rig.bridge
    owner = bridge.follow_path(level_plan(1, 6))
    rig.ego(10, "EXEC_TRAJ")
    route = bridge._goal_handle
    beside_a_pillar(bridge)
    # Both original plans are clear; only the live connector can violate
    # departure from the pillar's face at (0.5, 0.95).
    plan = (
        scouting_route((0.5, -1, 1.3), (0.5, -5, 1.3))
        if leaves_wall
        else scouting_route((5, -3, 1.3), (5, 3, 1.3))
    )
    result = bridge.follow_path(plan, expected_generation=owner, continues=route)
    if leaves_wall:
        assert result == owner and len(rig.goals()) == 2
    else:
        assert result is False and len(rig.goals()) == 1
        assert bridge._goal_handle is route


@pytest.mark.parametrize("leaves_wall", [False, True])
def test_ordinary_route_checks_live_connector(
    drone_module, sim_module, monkeypatch, leaves_wall
):
    from adapters.test.test_drone_bridge import beside_a_pillar, scouting_route

    rig = continuity_rig(drone_module, sim_module, monkeypatch)
    bridge = rig.bridge
    beside_a_pillar(bridge)
    plan = (
        scouting_route((0.5, -1, 1.3), (0.5, -5, 1.3))
        if leaves_wall
        else scouting_route((5, -3, 1.3), (5, 3, 1.3))
    )
    bridge.follow_path(plan)
    assert len(rig.goals()) == int(leaves_wall)
    assert bridge.nav_status == ("active" if leaves_wall else "failed")
    if not leaves_wall:
        assert bridge._nav_failure_reason.startswith("route refused before flight")


@pytest.mark.parametrize("state", ["complete", "blocked"])
@pytest.mark.parametrize("delivery", ["before_fence", "during_fence", "after_arrival"])
def test_terminal_answer_survives_lookahead_fence(
    drone_module, sim_module, monkeypatch, state, delivery
):
    rig = continuity_rig(drone_module, sim_module, monkeypatch)
    explorer, replans = explore(rig, monkeypatch)
    first_route(rig, explorer)
    step(rig, explorer, 3.4)
    message = SimpleNamespace(
        data=json.dumps(
            {"stamp_ns": 3_000_000_000, "state": state, "reason": "MGG answer"}
        )
    )
    if delivery == "before_fence":
        explorer.on_status(message)
    replans[0].set_result(SimpleNamespace(success=False, message="refused"))
    if delivery == "during_fence":
        explorer.on_path(mgg_path(3))
        explorer.on_status(message)
    assert explorer.active
    step(rig, explorer, 4.9, speed=0.1, state="WAIT_TARGET")
    if delivery == "after_arrival":
        explorer.on_status(message)
    rig.clock[0] += 1.1
    explorer.tick()
    assert not explorer.active and explorer.status == state
    assert explorer.end[:2] == (state, "MGG answer")
    assert len(replans) == 1


def test_teleop_pause_retires_lookahead_before_fresh_resume(
    drone_module, sim_module, monkeypatch
):
    rig = continuity_rig(drone_module, sim_module, monkeypatch)
    explorer, replans = explore(rig, monkeypatch)
    first_route(rig, explorer)
    step(rig, explorer, 3.4)
    explorer.pause_for_teleop()
    replans[0].set_result(SimpleNamespace(success=True, message=""))
    rig.clock[0] += 3.1
    explorer.tick()
    assert explorer.lookahead is None
    assert not explorer.teleop_paused
    assert explorer.start_client.call_async.call_count == 2
    explorer.on_path(mgg_path(4, 3.4, 7.4))
    assert len(rig.goals()) == 2


# ------------------- the selector's early handover (exploration v2, p1b)


def selector_status(explorer, stamp_s, reason="commitment_invalidated", session=None):
    """The viewpoint selector's C2a status (mgg_msgs/LocalPlannerStatus)."""
    return SimpleNamespace(
        status="moving",
        reason=reason,
        map_revision=7,
        session_id=explorer.session_id if session is None else session,
        request_id="1",
        stamp=SimpleNamespace(sec=int(stamp_s), nanosec=0),
    )


@pytest.mark.parametrize(
    "why",
    [
        "far from the end",
        "intermediate goal",
        "settled",
        "speed unknown",
        "ego waiting",
        "operator goal",
        "retreating",
    ],
)
def test_selector_early_lookahead_bypasses_only_the_triggers(
    drone_module, sim_module, monkeypatch, why
):
    """early=True skips the final-leg, minimum-speed and distance triggers,
    nothing else: unknown speed, EGO not executing, an operator goal or a
    retreat still refuse it."""
    rig = continuity_rig(drone_module, sim_module, monkeypatch)
    bridge = rig.bridge
    if why == "operator goal":
        bridge._objectives[1] = "navigate"
        bridge._goal_generation = 1
        bridge.follow_path(level_plan(1.0, 5.0), expected_generation=1)
    elif why == "intermediate goal":
        bridge.follow_path(level_plan(1.0, 11.0))
    else:
        bridge.follow_path(level_plan(1.0, 5.0))
    route = bridge._goal_handle
    rig.ego(10, "WAIT_TARGET" if why == "ego waiting" else "EXEC_TRAJ")
    rig.fly(2.0, speed=0.1 if why == "settled" else 1.5)
    if why == "speed unknown":
        bridge._odom_at = rig.clock[0] - 10.0
    if why == "retreating":
        bridge._retreat.brake(rig.clock[0], (2.0, 2.0, 1.3), bridge._goal_generation)
    assert bridge.lookahead_route() is None
    early = bridge.lookahead_route(early=True)
    if why in ("far from the end", "intermediate goal", "settled"):
        assert early is route
        assert bridge.lookahead_route(early=True) is None  # Once per route.
        assert bridge.flight_counters()["lookahead_requests"] == 1
    else:
        assert early is None and not route.lookahead_requested


def test_selector_retry_preserves_freshness(drone_module, sim_module, monkeypatch):
    """An invalidation is kept through stale odometry and a service outage,
    asked for once on recovery, and its heartbeat never asks again."""
    rig = continuity_rig(drone_module, sim_module, monkeypatch)
    explorer, replans = explore(rig, monkeypatch)
    first_route(rig, explorer)  # 3 m left: no ordinary lookahead
    route = rig.bridge._goal_handle
    rig.bridge._odom_at = rig.clock[0] - 10.0
    explorer.on_selector_status(selector_status(explorer, 5))
    rig.clock[0] += 0.1
    rig.ego(10, "EXEC_TRAJ")
    explorer.tick()
    stale_requests = len(replans)
    explorer.replan_client.service_is_ready.return_value = False
    step(rig, explorer, 2.2)
    unavailable_requests = len(replans) - stale_requests
    pending_invalidation = explorer.pending_invalidation
    assert stale_requests == unavailable_requests == 0
    assert pending_invalidation is not None
    assert not route.lookahead_requested  # Eligibility not consumed.
    explorer.replan_client.service_is_ready.return_value = True
    step(rig, explorer, 2.4)
    recovered_requests = len(replans)
    assert explorer.lookahead is not None and explorer.lookahead.route is route
    explorer.on_path(mgg_path(3, 2.4, 9.0))
    replans[0].set_result(SimpleNamespace(success=True, message=""))
    assert rig.bridge.flight_counters()["continuations"] == 1
    # The selector's heartbeat repeats the invalidation's original stamp.
    explorer.on_selector_status(selector_status(explorer, 5))
    step(rig, explorer, 2.6, sequence=11)
    repeated_status_requests = len(replans) - recovered_requests
    assert recovered_requests == 1 and repeated_status_requests == 0
    assert explorer.pending_invalidation is None


@pytest.mark.parametrize("outage", ["service exception", "ego not ready"])
def test_selector_retry_survives_an_outage(
    drone_module, sim_module, monkeypatch, outage
):
    rig = continuity_rig(drone_module, sim_module, monkeypatch)
    explorer, replans = explore(rig, monkeypatch)
    first_route(rig, explorer)
    route = rig.bridge._goal_handle
    if outage == "service exception":
        send = explorer.replan_client.call_async.side_effect

        def broken(request):
            explorer.replan_client.call_async.side_effect = send
            raise RuntimeError("client is shutting down")

        explorer.replan_client.call_async.side_effect = broken
        explorer.on_selector_status(selector_status(explorer, 5))
        # The call was made and failed: eligibility restored, kept pending.
        assert explorer.replan_client.call_async.call_count == 1
    else:
        rig.ego(10, "WAIT_TARGET")
        explorer.on_selector_status(selector_status(explorer, 5))
        rig.clock[0] += 0.1
        rig.ego(10, "WAIT_TARGET")
        explorer.tick()
    assert replans == [] and explorer.lookahead is None
    assert explorer.pending_invalidation is not None
    assert not route.lookahead_requested
    step(rig, explorer, 2.2)
    assert len(replans) == 1 and explorer.lookahead.route is route
    assert explorer.pending_invalidation is None


def test_selector_failed_reply_retries_after_the_fence(
    drone_module, sim_module, monkeypatch
):
    rig = continuity_rig(drone_module, sim_module, monkeypatch)
    explorer, replans = explore(rig, monkeypatch)
    first_route(rig, explorer)
    route = rig.bridge._goal_handle
    explorer.on_selector_status(selector_status(explorer, 5))
    assert len(replans) == 1
    replans[0].set_result(SimpleNamespace(success=False, message="no viewpoint"))
    assert explorer.continuity_drain_until is not None
    # Fenced: neither the tick nor the heartbeat asks while it drains.
    explorer.on_selector_status(selector_status(explorer, 5))
    step(rig, explorer, 2.2)
    step(rig, explorer, 2.4)
    assert len(replans) == 1
    rig.clock[0] += 1.0
    step(rig, explorer, 2.6)
    assert len(replans) == 2 and explorer.lookahead.route is route
    assert rig.bridge.nav_status == "active" and not rig.held()
    assert rig.cancels() == []


def test_selector_invalidation_is_superseded(drone_module, sim_module, monkeypatch):
    """Another session's status, an older stamp, or a later status of this
    session that is no longer invalidated (a request answered it) ask for
    nothing."""
    rig = continuity_rig(drone_module, sim_module, monkeypatch)
    explorer, replans = explore(rig, monkeypatch)
    first_route(rig, explorer)
    explorer.replan_client.service_is_ready.return_value = False
    explorer.on_selector_status(selector_status(explorer, 5, session="old"))
    assert explorer.pending_invalidation is None
    explorer.on_selector_status(selector_status(explorer, 5))
    assert explorer.pending_invalidation is not None
    explorer.on_selector_status(selector_status(explorer, 4))
    assert explorer.pending_invalidation[1] == 5_000_000_000
    explorer.on_selector_status(selector_status(explorer, 6, reason="moving"))
    assert explorer.pending_invalidation is None
    explorer.replan_client.service_is_ready.return_value = True
    step(rig, explorer, 2.2)
    assert replans == []


def test_selector_early_handover(drone_module, sim_module, monkeypatch):
    """The selector invalidated the goal 3 m before its end: the next route
    is asked for at once and continues the route, no hold and no cancel."""
    rig = continuity_rig(drone_module, sim_module, monkeypatch)
    explorer, replans = explore(rig, monkeypatch)
    first_route(rig, explorer)
    explorer.on_selector_status(selector_status(explorer, 5))
    assert len(replans) == 1
    explorer.on_path(mgg_path(3, 2.2, 8.5))
    replans[0].set_result(SimpleNamespace(success=True, message=""))
    continuations = rig.bridge.flight_counters()["continuations"]
    cancels, held = rig.cancels(), rig.held()
    assert continuations == 1 and cancels == [] and not held
    assert explorer.executing_plan[0].revision_ns == 3_000_000_000
    assert rig.bridge.nav_status == "active" and explorer.active


@pytest.mark.parametrize("architecture", ["v2", "legacy"])
def test_selector_status_is_subscribed_by_identified_drones_only(
    drone_module, sim_module, monkeypatch, architecture
):
    import sys

    from adapters.exploration import MggExploration

    rig = continuity_rig(drone_module, sim_module, monkeypatch)
    LocalPlannerStatus = type("LocalPlannerStatus", (), {})
    trigger = type("Trigger", (), {"Request": object})
    monkeypatch.setitem(sys.modules, "std_srvs.srv", SimpleNamespace(Trigger=trigger))
    monkeypatch.setitem(
        sys.modules, "mgg_msgs.srv", SimpleNamespace(PciIdentifiedTrigger=trigger)
    )
    monkeypatch.setitem(
        sys.modules,
        "mgg_msgs.msg",
        SimpleNamespace(IdentifiedPath=object, LocalPlannerStatus=LocalPlannerStatus),
    )
    subscriptions = {}

    def subscribe(kind, name, callback, qos):
        subscriptions[name] = (kind, callback)

    rig.bridge.node.create_subscription.side_effect = subscribe
    rig.bridge.cfg = {"exploration_architecture": architecture}
    explorer = MggExploration(rig.bridge, {})
    topic = "/robot_4/mgg/viewpoint_selector/status"
    if architecture == "v2":
        assert explorer.identified
        assert subscriptions[topic] == (
            LocalPlannerStatus,
            explorer.on_selector_status,
        )
    else:
        assert not explorer.identified and topic not in subscriptions
