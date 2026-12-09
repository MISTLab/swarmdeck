"""A ground robot parked by its own zone re-plans when that zone expires.

drone-r3 robot_1 (M:1962, sim 691): stopped by a 105 in the lower corridor,
2.1 m east of its own tilt-trip zone from sim 517 and facing it, its MGG grid
kept 3 vertices: 4000 cells rejected because their edge out of the start
failed (1022 occupied, 700 hanging, 315 steep, 2 ok). With 125 global
frontiers none reachable, the session ended ``locally_exhausted``. The zone
expired at 23:40:02 (M:3127), but nothing re-planned: the robot stayed parked
for the rest of the run. Supervisor ruling: when a session ends
locally_exhausted or blocked within reach of one of the robot's own zones in
force (a trip zone, or a wedge exclusion), re-plan when that zone expires.
"""

from __future__ import annotations

import json
import threading
import time
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest

from adapters.exploration import ZONE_EXPIRY_RESTART_MARGIN_S


def _rig(monkeypatch, now, robot_type="bunker", trip=(420.0,), wedge=()):
    from adapters.test.test_exploration import _start_with_path, rig

    bridge, explorer = rig()
    bridge.id = "robot_1"
    bridge.robot_type = robot_type
    monkeypatch.setattr(time, "monotonic", lambda: now[0])
    bridge._route_progress_pose = lambda _frame: {"x": 22.9, "y": -40.4, "z": -4.8}
    explorer.terrain_exclusions.own_zone_expiries.return_value = list(trip)
    explorer.terrain_exclusions.now = lambda: now[0]  # the zones' seen clock
    explorer.scouting_exclusions = Mock()
    explorer.scouting_exclusions.expiries_near.return_value = list(wedge)
    _start_with_path(explorer)
    explorer.start_client.call_async.reset_mock()
    return bridge, explorer


def _locally_exhausted(explorer, *, expect=True):
    """MGG's "complete" with a peer coordinator: locally exhausted."""
    explorer.coordinator = Mock()
    explorer.executing_plan = None
    explorer.on_status(
        NS(
            data=json.dumps(
                {
                    "stamp_ns": 3_000_000_000,
                    "state": "complete",
                    "reason": "exploration complete: 125 global frontier(s), "
                    "none reachable with gain",
                }
            )
        )
    )
    explorer.coordinator = None
    if expect:
        assert explorer.status == "locally_exhausted" and not explorer.active


def test_robot_1_re_plans_when_its_own_zone_expires(monkeypatch):
    now = [691.0]
    bridge, explorer = _rig(monkeypatch, now)
    _locally_exhausted(explorer)
    explorer.terrain_exclusions.own_zone_expiries.assert_called_with(22.9, -40.4)
    now[0] += 420.0 - 0.1
    explorer.tick()
    explorer.start_client.call_async.assert_not_called()
    now[0] += 0.1 + ZONE_EXPIRY_RESTART_MARGIN_S
    explorer.tick()
    explorer.start_client.call_async.assert_called_once()
    assert explorer.active and explorer.status == "starting"
    logged = [str(c.args[0]) for c in bridge.node.get_logger().info.call_args_list]
    assert any("its own no-go zone expired; exploring again" in l for l in logged)
    # Once: the restart is not repeated.
    now[0] += 60.0
    explorer.stop(status="stopped")
    explorer.tick()
    explorer.start_client.call_async.assert_called_once()


def test_a_blocked_robot_inside_its_wedge_exclusion_re_plans_at_its_expiry(
    monkeypatch,
):
    now = [100.0]
    bridge, explorer = _rig(monkeypatch, now, trip=(), wedge=(250.0, 120.0))
    explorer._stop_without_motion(status="blocked")
    explorer.scouting_exclusions.expiries_near.assert_called_with(22.9, -40.4)
    now[0] += 120.0 + ZONE_EXPIRY_RESTART_MARGIN_S
    explorer.tick()
    explorer.start_client.call_async.assert_called_once()  # the earliest


def test_no_own_zone_within_reach_no_restart(monkeypatch):
    now = [100.0]
    bridge, explorer = _rig(monkeypatch, now, trip=(), wedge=())
    _locally_exhausted(explorer)
    now[0] += 10_000.0
    explorer.tick()
    explorer.start_client.call_async.assert_not_called()


def test_an_operator_command_meanwhile_cancels_the_restart(monkeypatch):
    now = [100.0]
    bridge, explorer = _rig(monkeypatch, now)
    _locally_exhausted(explorer)
    bridge.cancel_goal()  # e.g. a navigate goal, teleop or cancel
    now[0] += 1000.0
    explorer.tick()
    explorer.start_client.call_async.assert_not_called()


@pytest.mark.parametrize("command", ["stop", "navigate"])
def test_an_operator_command_between_the_restart_check_and_its_start_wins(
    monkeypatch, command
):
    """Review finding 1: the restart tick confirms the goal generation, an
    operator Stop or new goal lands (on another thread, under the goal lock as
    the session dispatches it), then the tick resumes. It must not start
    exploring, nor cancel the operator's newer goal."""
    from adapters.session import _take_exploration_over

    now = [100.0]
    bridge, explorer = _rig(monkeypatch, now)
    _locally_exhausted(explorer)
    now[0] += 420.0 + ZONE_EXPIRY_RESTART_MARGIN_S
    issued = threading.Event()
    operator_goal = []

    def operator():
        with bridge._goal_lock:
            _take_exploration_over(bridge, explorer)
            if command == "stop":
                operator_goal.append(bridge.cancel_goal())
            else:
                operator_goal.append(bridge.follow_path(["operator route"]))
        issued.set()

    threads = []

    def done():
        # The tick's pending-request check, after its generation check: the
        # operator's command lands here.
        if not threads:
            threads.append(threading.Thread(target=operator, daemon=True))
            threads[0].start()
            issued.wait(timeout=2.0)
        return True

    explorer.pending_stop = Mock(done=Mock(side_effect=done))
    explorer.stop_deadline = now[0] + 30.0
    explorer.tick()
    assert threads, "the restart tick never reached its pending-request check"
    threads[0].join(timeout=5.0)
    assert not threads[0].is_alive() and operator_goal
    assert not explorer.active and explorer.zone_restart is None
    explorer.start_client.call_async.assert_not_called()
    assert bridge._goal_generation == operator_goal[0]  # not cancelled since
    if command == "navigate":
        assert bridge.nav_status == "active"
    now[0] += 1000.0
    explorer.tick()
    explorer.start_client.call_async.assert_not_called()


@pytest.mark.parametrize("command", ["stop", "navigate"])
def test_an_operator_command_while_the_restart_is_scheduled_wins(monkeypatch, command):
    """Re-review finding: the ending session reads its own zones' expiries,
    an operator Stop or new goal lands meanwhile (on another thread, under
    the goal lock as the session dispatches it), then scheduling resumes. It
    must not adopt the operator's goal generation: at expiry nothing
    restarts and the operator's goal is not cancelled."""
    from adapters.session import _take_exploration_over

    now = [100.0]
    bridge, explorer = _rig(monkeypatch, now)
    issued = threading.Event()
    operator_goal = []

    def operator():
        with bridge._goal_lock:
            _take_exploration_over(bridge, explorer)
            if command == "stop":
                operator_goal.append(bridge.cancel_goal())
            else:
                operator_goal.append(bridge.follow_path(["operator route"]))
        issued.set()

    threads = []

    def own_zone_expiries(*_here):
        if not threads:
            threads.append(threading.Thread(target=operator, daemon=True))
            threads[0].start()
            issued.wait(timeout=2.0)
        return [420.0]

    explorer.terrain_exclusions.own_zone_expiries.side_effect = own_zone_expiries
    _locally_exhausted(explorer, expect=False)  # the operator's Stop: "stopped"
    assert threads, "scheduling never read its own zones' expiries"
    threads[0].join(timeout=5.0)
    assert not threads[0].is_alive() and operator_goal
    now[0] += 420.0 + ZONE_EXPIRY_RESTART_MARGIN_S + 1.0
    explorer.tick()
    assert not explorer.active and explorer.zone_restart is None
    explorer.start_client.call_async.assert_not_called()
    assert bridge._goal_generation == operator_goal[0]  # not cancelled since
    if command == "navigate":
        assert bridge.nav_status == "active"


class _EndLockWithHook:
    """The session's ``_end_lock``, running ``after_release`` on the thread
    that armed it right after that thread's next release."""

    def __init__(self):
        self._lock = threading.Lock()
        self.armed_for = None
        self.after_release = None

    def __enter__(self):
        self._lock.acquire()
        return self

    def __exit__(self, *_exc):
        self._lock.release()
        if self.armed_for is threading.current_thread():
            self.armed_for = None
            self.after_release()
        return False


def _operator(bridge, explorer, command, issued, operator_goal):
    """An operator Stop or new goal, as the session dispatches it: taken
    over and issued under the goal lock."""
    from adapters.session import _take_exploration_over

    def run():
        with bridge._goal_lock:
            _take_exploration_over(bridge, explorer)
            if command == "stop":
                operator_goal.append(bridge.cancel_goal())
            else:
                operator_goal.append(bridge.follow_path(["operator route"]))
        issued.set()

    return threading.Thread(target=run, daemon=True)


@pytest.mark.parametrize("command", ["stop", "navigate"])
def test_an_operator_command_as_the_session_ends_wins(monkeypatch, command):
    """Re-review r2: MGG's terminal status (on the ROS thread) enters stop(),
    which releases _end_lock with the session ended; an operator Stop or new
    goal tries to land right there, before the ending transition has taken
    its ownership snapshot. The whole transition runs under the goal lock,
    so the operator cannot come in mid-transition; it lands after, and
    cancels the restart: at expiry nothing restarts and the operator's goal
    is not cancelled."""
    now = [100.0]
    bridge, explorer = _rig(monkeypatch, now)
    explorer._end_lock = hooked = _EndLockWithHook()
    issued = threading.Event()
    operator_goal = []
    thread = _operator(bridge, explorer, command, issued, operator_goal)
    inside = []

    def operator_mid_transition():
        thread.start()
        inside.append(issued.wait(timeout=0.5))

    hooked.after_release = operator_mid_transition
    hooked.armed_for = threading.current_thread()
    _locally_exhausted(explorer, expect=False)
    thread.join(timeout=5.0)
    assert not thread.is_alive() and operator_goal
    now[0] += 420.0 + ZONE_EXPIRY_RESTART_MARGIN_S + 1.0
    explorer.tick()
    assert not explorer.active and explorer.zone_restart is None
    explorer.start_client.call_async.assert_not_called()
    assert bridge._goal_generation == operator_goal[0]  # not cancelled since
    if command == "navigate":
        assert bridge.nav_status == "active"
    assert inside == [False], "the operator came in mid-transition"


def test_terminal_status_and_a_concurrent_operator_stop_both_complete(monkeypatch):
    """No deadlock between MGG's terminal status on the ROS thread (now
    ending the session under the goal lock, then _end_lock) and an operator
    takeover (goal lock, then exploration.stop, then _end_lock), in either
    order; and whichever wins, nothing restarts over the operator."""
    for attempt in range(40):
        now = [100.0]
        bridge, explorer = _rig(monkeypatch, now)
        explorer._end_lock = threading.Lock()
        explorer.coordinator = Mock()
        explorer.executing_plan = None
        start = threading.Barrier(2)
        issued = threading.Event()
        operator_goal = []
        operator = _operator(bridge, explorer, "stop", issued, operator_goal)

        def terminal():
            start.wait(timeout=2.0)
            explorer.on_status(
                NS(
                    data=json.dumps(
                        {
                            "stamp_ns": 3_000_000_000,
                            "state": "complete",
                            "reason": "none reachable",
                        }
                    )
                )
            )

        status = threading.Thread(target=terminal, daemon=True)

        def operator_run(run=operator.run):
            start.wait(timeout=2.0)
            run()

        operator.run = operator_run
        status.start()
        operator.start()
        status.join(timeout=5.0)
        operator.join(timeout=5.0)
        assert not status.is_alive() and not operator.is_alive(), attempt
        assert issued.is_set() and not explorer.active
        now[0] += 420.0 + ZONE_EXPIRY_RESTART_MARGIN_S + 1.0
        explorer.tick()
        explorer.start_client.call_async.assert_not_called()
        assert bridge._goal_generation == operator_goal[0]


# ------------------------------------- every operator command, dispatched

# One message of every operator command type (OPERATOR_COMMAND_TYPES), and
# the explore variants: off, refused, and on with MGG's services unavailable
# (start() returns early). Explore on with MGG ready is an operator start,
# not a cancellation, so it is not here.
OPERATOR_COMMANDS = {
    "stop": {"type": "stop"},
    "cancel_goal": {"type": "cancel_goal"},
    "drive": {"type": "drive", "linear": 0.1, "angular": 0.0},
    "explore off": {"type": "explore", "enabled": False},
    "explore refused": {"type": "explore", "enabled": True},
    "explore unavailable": {"type": "explore", "enabled": True},
    "navigate": {
        "type": "plan_objective",
        "objective": "navigate",
        "goal": {"x": 1.0, "y": 2.0, "yaw": 0.0},
    },
    "return_home": {"type": "plan_objective", "objective": "return_home"},
    "flight_command": {"type": "flight_command", "action": "takeoff"},
    "body_command": {"type": "body_command", "action": "stand"},
    "set_mode": {"type": "set_mode", "mode": "teleop"},
}


def test_the_operator_commands_cover_every_operator_command_type():
    from adapters.session import OPERATOR_COMMAND_TYPES

    assert {m["type"] for m in OPERATOR_COMMANDS.values()} == OPERATOR_COMMAND_TYPES


def _dispatch_rig(monkeypatch, now, command):
    """The rig, its bridge dispatching operator commands to ``explorer``;
    returns (bridge, explorer, dispatch)."""
    import asyncio

    from adapters.session import dispatch_command

    bridge, explorer = _rig(monkeypatch, now)
    bridge.exploration = explorer
    bridge.goal_exploration = None
    if command == "explore refused":
        bridge.exploration_refusal = lambda: "no map yet"
    else:
        bridge.exploration_refusal = lambda: None

    def dispatch():
        if command == "explore unavailable":
            explorer.start_client.service_is_ready.return_value = False

        async def run():
            await dispatch_command(
                bridge, dict(OPERATOR_COMMANDS[command]), asyncio.get_running_loop()
            )

        asyncio.run(run())

    return bridge, explorer, dispatch


def _no_restart_at_expiry(explorer, now):
    # Whatever the operator command left unavailable is back by the expiry.
    explorer.start_client.service_is_ready.return_value = True
    explorer.stop_client.service_is_ready.return_value = True
    now[0] += 420.0 + ZONE_EXPIRY_RESTART_MARGIN_S + 1.0
    explorer.tick()
    now[0] += 60.0
    explorer.tick()
    explorer.start_client.call_async.assert_not_called()
    assert not explorer.active and explorer.zone_restart is None


@pytest.mark.parametrize("command", sorted(OPERATOR_COMMANDS))
def test_any_operator_command_after_the_restart_is_scheduled_cancels_it(
    monkeypatch, command
):
    """Re-review r3: set_mode and an Explore that returns early cancelled
    nothing. Every operator command, through the real dispatch, cancels a
    scheduled restart."""
    now = [100.0]
    bridge, explorer, dispatch = _dispatch_rig(monkeypatch, now, command)
    _locally_exhausted(explorer)
    assert explorer.zone_restart is not None
    dispatch()
    _no_restart_at_expiry(explorer, now)


@pytest.mark.parametrize("command", sorted(OPERATOR_COMMANDS))
def test_any_operator_command_while_the_restart_is_scheduled_cancels_it(
    monkeypatch, command
):
    """The same, with the command dispatched (on another thread, through the
    real dispatch) while the ending session reads its zones' expiries."""
    now = [100.0]
    bridge, explorer, dispatch = _dispatch_rig(monkeypatch, now, command)
    issued = threading.Event()
    threads = []

    def run():
        dispatch()
        issued.set()

    def own_zone_expiries(*_here):
        if not threads:
            threads.append(threading.Thread(target=run, daemon=True))
            threads[0].start()
            assert issued.wait(timeout=5.0), "the command did not complete"
        return [420.0]

    explorer.terrain_exclusions.own_zone_expiries.side_effect = own_zone_expiries
    _locally_exhausted(explorer, expect=False)
    assert threads, "scheduling never read its own zones' expiries"
    threads[0].join(timeout=5.0)
    assert not threads[0].is_alive()
    _no_restart_at_expiry(explorer, now)


@pytest.mark.parametrize("status", ["stopped", "complete"])
def test_other_ends_schedule_nothing(monkeypatch, status):
    now = [100.0]
    bridge, explorer = _rig(monkeypatch, now)
    explorer.stop(status=status)
    now[0] += 1000.0
    explorer.tick()
    explorer.start_client.call_async.assert_not_called()


@pytest.mark.parametrize("robot_type", ["drone", "iridia_drone"])
def test_a_drone_keeps_its_own_blocked_policy(monkeypatch, robot_type):
    now = [100.0]
    bridge, explorer = _rig(monkeypatch, now, robot_type=robot_type)
    explorer._stop_without_motion(status="blocked")
    now[0] += 1000.0
    explorer.tick()
    explorer.start_client.call_async.assert_not_called()


# ------------------------------------------------------ the zones' expiries


def test_terrain_exclusions_report_only_its_own_zones_within_reach(fleet):
    now, ((a, _sent, _w, _auth), _b) = fleet
    a.bridge._route_progress_pose = lambda frame: {
        "x": 1.0,
        "y": 2.0,
        "z": 0.0,
        "yaw": 0.0,
    }
    assert a.record_trip()
    centre = a.last_trip_zone
    # Another robot's zone 1.5 m further on: in force, but not a's own.
    a.receive(
        NS(
            data=json.dumps(
                {
                    "mission_id": "mission",
                    "robot_id": "r1",
                    "zones": [
                        {
                            "frame": "component:shared",
                            "center": [centre[0] + 1.5, centre[1], 0.0],
                            "expires": now[0] + 600.0,
                        }
                    ],
                }
            )
        )
    )
    now[0] += 100.0
    assert a.own_zone_expiries(centre[0] + 2.1, centre[1]) == [pytest.approx(500.0)]
    assert a.own_zone_expiries(centre[0] + 2.3, centre[1]) == []
    now[0] += 500.0
    assert a.own_zone_expiries(centre[0], centre[1]) == []


def test_scouting_exclusions_report_their_discs_expiries_within_reach(fleet):
    from adapters.scouting_exclusions import ScoutingExclusions

    now, ((zones, _sent, _w, _auth), _b) = fleet
    exclusions = ScoutingExclusions(zones.bridge)
    exclusions.clock = lambda: now[0]
    exclusions.record_failed_site((10.0, 2.0, 0.0), 1.0, "r0/odom", 300.0)
    now[0] += 50.0
    assert exclusions.expiries_near(10.5, 2.0) == [pytest.approx(250.0)]
    assert exclusions.expiries_near(11.5, 2.0) == []


from adapters.test.test_terrain_exclusions import fleet  # noqa: E402,F401
