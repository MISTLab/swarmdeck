"""Shared WebSocket session contracts without a live socket."""

from __future__ import annotations

import asyncio
import json
import threading
from concurrent.futures import ThreadPoolExecutor
from types import SimpleNamespace

import pytest

from adapters.session import _rx, dispatch_command


def test_unknown_command_types_are_ignored():
    bridge = SimpleNamespace()

    async def run():
        await dispatch_command(
            bridge, {"type": "not_a_command"}, asyncio.get_running_loop()
        )

    asyncio.run(run())


def test_a_legacy_reset_command_is_ignored():
    """Resets go through the epoch supervisor; the adapter ignores `reset`."""
    calls = []
    bridge = SimpleNamespace(
        reset=lambda: calls.append("reset"),
        exploration=SimpleNamespace(stop=lambda: calls.append("stop_exploration")),
        goal_exploration=SimpleNamespace(cancel=lambda: calls.append("cancel")),
    )

    async def run():
        await dispatch_command(bridge, {"type": "reset"}, asyncio.get_running_loop())
        await asyncio.sleep(0)

    asyncio.run(run())
    assert calls == []


@pytest.mark.parametrize("optional_hook", [False, True])
def test_explore_command_binds_common_run_before_start(optional_hook):
    calls = []
    coordinator = SimpleNamespace(begin_run=lambda *args: calls.append(("run", *args)))
    explorer = SimpleNamespace(
        coordinator=coordinator, active=False, start=lambda: calls.append(("start",))
    )
    bridge = SimpleNamespace(exploration=explorer)
    if optional_hook:
        bridge.exploration_refusal = None

    async def run():
        await dispatch_command(
            bridge,
            {
                "type": "explore",
                "enabled": True,
                "run_id": "shared",
                "participants": ["r0", "r1"],
            },
            asyncio.get_running_loop(),
        )

    asyncio.run(run())
    assert calls == [("run", "shared", ["r0", "r1"]), ("start",)]
    calls.clear()
    explorer.active = True
    coordinator.run_id = "previous"
    asyncio.run(run())
    assert calls == [("run", "shared", ["r0", "r1"]), ("start",)]


def test_exploration_refusal_holds_goal_lock_and_does_not_start(capsys):
    from unittest.mock import Mock

    lock = threading.Lock()
    held = []

    def refusal():
        acquired = lock.acquire(blocking=False)
        held.append(not acquired)
        if acquired:
            lock.release()
        return "the drone is returning home"

    explorer = SimpleNamespace(start=Mock())
    bridge = SimpleNamespace(
        _goal_lock=lock, exploration=explorer, exploration_refusal=refusal
    )

    async def run():
        await dispatch_command(
            bridge,
            {"type": "explore", "enabled": True},
            asyncio.get_running_loop(),
        )

    asyncio.run(run())
    assert held == [True]
    explorer.start.assert_not_called()
    assert "the drone is returning home" in capsys.readouterr().out


@pytest.mark.parametrize("optional_hook", [False, True])
@pytest.mark.parametrize("legacy", [False, True])
def test_cancel_without_operator_hook_preserves_ground_behavior(optional_hook, legacy):
    calls = []
    bridge = SimpleNamespace()
    setattr(
        bridge, "cancel" if legacy else "cancel_goal", lambda: calls.append("cancel")
    )
    if optional_hook:
        bridge.operator_cancel_goal = None

    async def run():
        await dispatch_command(
            bridge, {"type": "cancel_goal"}, asyncio.get_running_loop()
        )

    asyncio.run(run())
    assert calls == ["cancel"]


def test_home_objective_stops_exploration_before_dispatching_home():
    calls = []
    bridge = SimpleNamespace(
        exploration=SimpleNamespace(stop=lambda: calls.append("stop_exploration")),
        return_home=lambda: calls.append("home"),
    )

    async def run():
        await dispatch_command(
            bridge,
            {"type": "plan_objective", "objective": "return_home"},
            asyncio.get_running_loop(),
        )

    asyncio.run(run())
    assert calls == ["stop_exploration", "home"]


def test_receive_loop_processes_stop_while_claimed_objective_is_planning():
    started = threading.Event()
    release = threading.Event()
    finished = threading.Event()
    submitted = []

    class Planner:
        def __init__(self, bridge):
            self.bridge = bridge

        def claim_objective(self, objective, goal):
            self.bridge._goal_generation += 1
            return objective, goal, self.bridge._goal_generation

        def execute_claimed(self, claim):
            started.set()
            release.wait(2.0)
            if claim[2] == self.bridge._goal_generation:
                submitted.append(claim)
            finished.set()

    class Bridge:
        id = "robot_1"

        def __init__(self):
            self._goal_generation = 0
            self.objective_planner = Planner(self)
            self.stopped = False

        def stop(self):
            self._goal_generation += 1
            self.stopped = True

        def note_link_activity(self):
            pass

    class Socket:
        def __init__(self):
            self.index = 0

        def __aiter__(self):
            return self

        async def __anext__(self):
            if self.index == 0:
                self.index += 1
                return json.dumps(
                    {
                        "type": "plan_objective",
                        "objective": "navigate",
                        "goal": {"x": 10.0, "y": 0.0},
                    }
                )
            if self.index == 1:
                self.index += 1
                while not started.is_set():
                    await asyncio.sleep(0.001)
                return json.dumps({"type": "stop"})
            raise StopAsyncIteration

    bridge = Bridge()

    async def run():
        await _rx(bridge, Socket())
        assert bridge.stopped
        assert bridge._goal_generation == 2
        assert not release.is_set()
        release.set()
        while not finished.is_set():
            await asyncio.sleep(0.001)

    asyncio.run(run())
    assert submitted == []


def test_command_queued_before_reset_cannot_move_after_new_epoch_is_ready():
    from autonomy.map_epochs import robot_run_id

    mission = "00000000-0000-0000-0000-000000000001"
    state = {"epoch": 0, "ready": True, "goal": None}
    release = threading.Event()

    def authority():
        if not state["ready"]:
            return None
        return {
            "mission_id": mission,
            "robot_map_epoch": state["epoch"],
            "run_id": robot_run_id(mission, "r0", state["epoch"]),
        }

    def command(epoch):
        return {
            "type": "plan_objective",
            "objective": "navigate",
            "goal": {"x": 2, "y": 0},
            "mission_id": mission,
            "robot_map_epoch": epoch,
            "map_run_id": robot_run_id(mission, "r0", epoch),
        }

    bridge = SimpleNamespace(
        _goal_lock=threading.RLock(),
        _mapping_authority=SimpleNamespace(current=authority),
        plan_objective=lambda objective, goal: state.update(goal=goal),
        stop=lambda: state.update(goal=None),
    )

    async def run():
        loop = asyncio.get_running_loop()
        loop.set_default_executor(ThreadPoolExecutor(max_workers=1))
        blocked = loop.run_in_executor(None, release.wait)
        pending = asyncio.create_task(dispatch_command(bridge, command(0), loop))
        await asyncio.sleep(0)
        state["epoch"] = 1
        release.set()
        await blocked
        await pending
        assert state["goal"] is None

        await dispatch_command(bridge, command(1), loop)
        assert state["goal"] == {"x": 2, "y": 0}
        state["ready"] = False
        await dispatch_command(bridge, {"type": "stop"}, loop)
        assert state["goal"] is None

    asyncio.run(run())


def test_a_camera_click_is_answered_without_holding_up_a_stop():
    """`project_pixel` waits for depth off the receive loop, then answers."""
    release = threading.Event()
    calls = []
    sent = []

    def project_pixel(u, v):
        release.wait(2.0)
        calls.append((u, v))
        return {"x": 3.0, "y": -1.0}, None

    bridge = SimpleNamespace(
        id="robot_0",
        project_pixel=project_pixel,
        stop=lambda: calls.append("stop"),
    )

    async def send(payload):
        sent.append(payload)

    async def run():
        loop = asyncio.get_running_loop()
        click = {"type": "project_pixel", "request_id": "q1", "u": 0.25, "v": 0.75}
        await dispatch_command(bridge, click, loop, send)
        await dispatch_command(bridge, {"type": "stop"}, loop, send)
        assert calls == ["stop"] and sent == []
        release.set()
        while not sent:
            await asyncio.sleep(0.001)

    asyncio.run(run())
    assert calls == ["stop", (0.25, 0.75)]
    assert sent == [
        {
            "type": "pixel_projection",
            "robot_id": "robot_0",
            "request_id": "q1",
            "point": {"x": 3.0, "y": -1.0},
            "reason": None,
        }
    ]


def test_a_camera_click_on_a_bridge_that_cannot_project_answers_no_point():
    sent = []

    async def send(payload):
        sent.append(payload)

    async def run():
        loop = asyncio.get_running_loop()
        click = {"type": "project_pixel", "request_id": "q2", "u": 0.5, "v": 0.5}
        await dispatch_command(SimpleNamespace(id="robot_0"), click, loop, send)
        while not sent:
            await asyncio.sleep(0.001)

    asyncio.run(run())
    assert sent[0]["point"] is None and sent[0]["request_id"] == "q2"
    assert sent[0]["reason"] == "no_depth"


def test_a_camera_click_forwards_the_reason_there_is_no_point():
    sent = []

    async def send(payload):
        sent.append(payload)

    bridge = SimpleNamespace(
        id="robot_0", project_pixel=lambda u, v: (None, "depth_starting")
    )

    async def run():
        loop = asyncio.get_running_loop()
        click = {"type": "project_pixel", "request_id": "q3", "u": 0.5, "v": 0.5}
        await dispatch_command(bridge, click, loop, send)
        while not sent:
            await asyncio.sleep(0.001)

    asyncio.run(run())
    assert (sent[0]["point"], sent[0]["reason"]) == (None, "depth_starting")


def test_camera_goal_arming_reaches_the_bridge():
    armed = []
    bridge = SimpleNamespace(arm_pixel_projection=armed.append)

    async def run():
        loop = asyncio.get_running_loop()
        for value in (True, False, "yes"):
            await dispatch_command(
                bridge, {"type": "project_pixel_arm", "armed": value}, loop
            )

    asyncio.run(run())
    assert armed == [True, False, False]


class _Unreachable:
    async def __aenter__(self):
        raise ConnectionRefusedError("server unreachable")

    async def __aexit__(self, *_exc):
        return False


def _run_session_briefly(bridge, seconds=0.15):
    from adapters.session import run_adapter_session

    async def scenario():
        task = asyncio.ensure_future(
            run_adapter_session(
                bridge, "ws://test", connect=lambda *a, **k: _Unreachable()
            )
        )
        await asyncio.sleep(seconds)
        task.cancel()
        try:
            await task
        except asyncio.CancelledError:
            pass

    asyncio.run(scenario())


def _ticking_bridge(session_state_tick, warnings):
    return SimpleNamespace(
        id="r0",
        cfg={"rates": {"state_hz": 100.0}},
        session_state_tick=session_state_tick,
        stop_teleop=lambda: None,
        node=SimpleNamespace(
            get_logger=lambda: SimpleNamespace(
                warn=warnings.append, info=lambda _msg: None
            )
        ),
    )


def test_state_tick_runs_while_the_server_is_unreachable_and_survives_errors():
    """Autonomy that steps in `session_state_tick` must not stall with the link,
    and one failing tick must not stop the next."""
    ticks = []
    warnings = []

    def session_state_tick():
        ticks.append(len(ticks))
        if len(ticks) <= 3:
            raise RuntimeError("pose unavailable")

    _run_session_briefly(_ticking_bridge(session_state_tick, warnings))

    assert len(ticks) > 5
    tick_warnings = [w for w in warnings if "state tick" in w]
    assert len(tick_warnings) == 1
    assert tick_warnings[0].startswith("[r0] state tick failed: pose unavailable\n")
    assert "Traceback" in tick_warnings[0]


def test_state_tick_errors_are_rate_limited_by_exception_type():
    """A message that changes every tick (a pose, a stamp) must not log every
    tick; a different kind of failure is still reported, with its traceback."""
    ticks = []
    warnings = []

    def session_state_tick():
        ticks.append(len(ticks))
        if len(ticks) <= 5:
            raise ValueError(f"pose {len(ticks)} out of range")
        raise KeyError("goal")

    _run_session_briefly(_ticking_bridge(session_state_tick, warnings))

    assert len(ticks) > 7
    tick_warnings = [w for w in warnings if "state tick" in w]
    assert len(tick_warnings) == 2
    assert tick_warnings[0].startswith("[r0] state tick failed: pose 1 out of range")
    assert "ValueError" in tick_warnings[0]
    assert tick_warnings[1].startswith("[r0] state tick failed: 'goal'")
    assert "KeyError" in tick_warnings[1]


def test_a_tick_error_after_a_recovery_is_logged_again_with_its_traceback():
    ticks = []
    warnings = []

    def session_state_tick():
        ticks.append(len(ticks))
        if len(ticks) in (1, 3):
            raise RuntimeError(f"pose unavailable {len(ticks)}")

    _run_session_briefly(_ticking_bridge(session_state_tick, warnings))

    tick_warnings = [w for w in warnings if "state tick" in w]
    assert [w.split("\n")[0] for w in tick_warnings] == [
        "[r0] state tick failed: pose unavailable 1",
        "[r0] state tick failed: pose unavailable 3",
    ]
    assert all("Traceback" in w for w in tick_warnings)


class _OpenSocket:
    """A websocket that stays connected and records what is sent."""

    def __init__(self):
        self.sent = []

    async def __aenter__(self):
        return self

    async def __aexit__(self, *_exc):
        return False

    async def send(self, raw):
        self.sent.append(json.loads(raw))

    def __aiter__(self):
        return self

    async def __anext__(self):
        await asyncio.Event().wait()


def test_a_detection_failure_does_not_disconnect_the_session():
    """A detection whose depth projection raises (as the ROS 2 bridge did
    reading a camera_depth_cloud it never set) skips that frame; the session
    stays connected and later frames still send detections."""
    from adapters.session import run_adapter_session

    detections = []
    warnings = []
    opens = []

    def run_detection():
        detections.append(len(detections))
        if len(detections) <= 3:
            raise AttributeError("no attribute '_camera_depth_cloud'")

    bridge = SimpleNamespace(
        id="r0",
        t0=0.0,
        navigation_frame="map",
        cfg={
            "ping_interval_s": 2.0,
            "ping_timeout_s": 4.0,
            "rates": {"state_hz": 100.0, "camera_period_s": 0.0},
        },
        hello=lambda: {"type": "hello", "robot_id": "r0"},
        capabilities=lambda: [],
        state=lambda: {},
        run_detection=run_detection,
        take_detections=lambda: [] if len(detections) > 3 else None,
        stop_teleop=lambda: None,
        node=SimpleNamespace(
            get_logger=lambda: SimpleNamespace(
                warn=warnings.append, info=lambda _msg: None
            )
        ),
    )

    def connect(*_a, **_k):
        socket = _OpenSocket()
        opens.append(socket)
        return socket

    async def scenario():
        task = asyncio.ensure_future(
            run_adapter_session(bridge, "ws://test", connect=connect)
        )
        await asyncio.sleep(0.2)
        task.cancel()
        try:
            await task
        except asyncio.CancelledError:
            pass

    asyncio.run(scenario())

    assert len(opens) == 1
    assert not [w for w in warnings if "disconnected" in w]
    assert len(detections) > 4
    failures = [w for w in warnings if "detection" in w]
    assert len(failures) == 1
    assert failures[0].startswith(
        "[r0] detection failed: no attribute '_camera_depth_cloud'\n"
    )
    assert "AttributeError" in failures[0]
    assert any(m.get("type") == "detections" for m in opens[0].sent)


def test_flight_commands_reach_the_bridge():
    from unittest.mock import Mock
    from types import SimpleNamespace

    bridge = SimpleNamespace(flight_command=Mock(return_value=None))

    async def run():
        await dispatch_command(
            bridge,
            {"type": "flight_command", "action": "takeoff"},
            asyncio.get_running_loop(),
        )

    asyncio.run(run())
    bridge.flight_command.assert_called_once_with("takeoff", goal=None)


def test_only_a_drone_hears_the_vertical_speed_of_a_drive():
    from unittest.mock import Mock
    from types import SimpleNamespace

    drone = SimpleNamespace(
        drives_vertically=True, drive=Mock(), note_drive_command=Mock()
    )
    ground = SimpleNamespace(drive=Mock(), note_drive_command=Mock())
    msg = {"type": "drive", "linear": 0.0, "angular": 0.0, "vertical": 0.3}

    async def run():
        await dispatch_command(drone, dict(msg), asyncio.get_running_loop())
        await dispatch_command(ground, dict(msg), asyncio.get_running_loop())

    asyncio.run(run())
    drone.drive.assert_called_once_with(0.0, 0.0, 0.3)
    drone.note_drive_command.assert_called_once_with(0.0, 0.0, 0.3)
    ground.drive.assert_called_once_with(0.0, 0.0)


def test_a_vertical_only_drive_is_fenced_by_the_map_epoch():
    from types import SimpleNamespace

    from adapters.session import command_matches_map_epoch

    reader = SimpleNamespace(current=lambda: None)
    bridge = SimpleNamespace(_mapping_authority=reader)
    assert not command_matches_map_epoch(
        bridge, {"type": "drive", "linear": 0, "angular": 0, "vertical": 0.3}
    )
    assert command_matches_map_epoch(
        bridge, {"type": "drive", "linear": 0, "angular": 0, "vertical": 0}
    )


@pytest.mark.parametrize("objective", ["navigate", "return_home"])
@pytest.mark.parametrize("optional_hook", [False, True])
def test_the_bridge_hears_which_objective_owns_a_claim(objective, optional_hook):
    from unittest.mock import Mock
    from types import SimpleNamespace

    claim = SimpleNamespace(generation=7)
    planner = SimpleNamespace(
        claim_objective=Mock(return_value=claim), execute_claimed=Mock()
    )
    bridge = SimpleNamespace(objective_planner=planner, objective_claimed=Mock())
    if optional_hook:
        bridge.objective_refusal = None

    async def run():
        await dispatch_command(
            bridge,
            {"type": "plan_objective", "objective": objective},
            asyncio.get_running_loop(),
        )

    asyncio.run(run())
    bridge.objective_claimed.assert_called_once_with(objective, 7)
    planner.execute_claimed.assert_called_once_with(claim)


def test_objective_refusal_is_checked_under_the_goal_lock_before_claim(capsys):
    from unittest.mock import Mock

    lock = threading.Lock()
    held = []

    def refusal(objective):
        acquired = lock.acquire(blocking=False)
        held.append(not acquired)
        if acquired:
            lock.release()
        return "the drone is returning home"

    planner = SimpleNamespace(claim_objective=Mock(), execute_claimed=Mock())
    bridge = SimpleNamespace(
        _goal_lock=lock, objective_planner=planner, objective_refusal=refusal
    )

    async def run():
        await dispatch_command(
            bridge,
            {"type": "plan_objective", "objective": "navigate"},
            asyncio.get_running_loop(),
        )

    asyncio.run(run())
    assert held == [True]
    planner.claim_objective.assert_not_called()
    planner.execute_claimed.assert_not_called()
    assert "the drone is returning home" in capsys.readouterr().out


def test_a_goal_refusal_after_the_objective_check_prevents_the_claim(capsys):
    from unittest.mock import Mock

    asked = []

    def goal_refusal(objective, goal):
        asked.append((objective, goal))
        return "no safe height at the goal"

    planner = SimpleNamespace(claim_objective=Mock(), execute_claimed=Mock())
    bridge = SimpleNamespace(
        objective_planner=planner,
        objective_refusal=lambda objective: None,
        objective_goal_refusal=goal_refusal,
    )

    async def run():
        await dispatch_command(
            bridge,
            {"type": "plan_objective", "objective": "navigate", "goal": {"x": 1}},
            asyncio.get_running_loop(),
        )

    asyncio.run(run())
    assert asked == [("navigate", {"x": 1})]
    planner.claim_objective.assert_not_called()
    assert "Objective refused: no safe height at the goal" in capsys.readouterr().out


@pytest.mark.parametrize("drone", [True, False])
def test_an_accepted_objective_keeps_its_takeover_and_claim_order(drone):
    """The refusal checks come first; an accepted objective then takes over
    goal exploration and exploration, and is claimed, as before. A ground
    robot has no refusal hooks and sees only the takeover and the claim."""
    from unittest.mock import Mock

    calls = []
    planner = SimpleNamespace(
        claim_objective=lambda objective, goal, **_: calls.append("claim")
        or SimpleNamespace(generation=1),
        execute_claimed=Mock(),
    )
    bridge = SimpleNamespace(
        objective_planner=planner,
        goal_exploration=SimpleNamespace(
            cancel=lambda: calls.append("goal exploration")
        ),
        exploration=SimpleNamespace(stop=lambda: calls.append("exploration stop")),
        exploration_taken_over=lambda: calls.append("taken over"),
    )
    if drone:
        bridge.objective_refusal = lambda objective: calls.append("refusal") or None
        bridge.objective_goal_refusal = lambda objective, goal: (
            calls.append("goal refusal") or None
        )

    async def run():
        await dispatch_command(
            bridge,
            {"type": "plan_objective", "objective": "navigate", "goal": {"x": 1}},
            asyncio.get_running_loop(),
        )

    asyncio.run(run())
    takeover = ["goal exploration", "taken over", "exploration stop"]
    checks = ["refusal", "goal refusal"] if drone else []
    assert calls == [*checks, *takeover, *checks, "claim"]


def test_a_refused_objective_takes_nothing_over(capsys):
    from unittest.mock import Mock

    calls = []
    planner = SimpleNamespace(claim_objective=Mock(), execute_claimed=Mock())
    bridge = SimpleNamespace(
        objective_planner=planner,
        goal_exploration=SimpleNamespace(
            cancel=lambda: calls.append("goal exploration")
        ),
        exploration=SimpleNamespace(stop=lambda: calls.append("exploration stop")),
        exploration_taken_over=lambda: calls.append("taken over"),
        objective_refusal=lambda objective: None,
        objective_goal_refusal=lambda objective, goal: "no safe height at the goal",
    )

    async def run():
        await dispatch_command(
            bridge,
            {"type": "plan_objective", "objective": "navigate", "goal": {"x": 1}},
            asyncio.get_running_loop(),
        )

    asyncio.run(run())
    assert calls == []
    planner.claim_objective.assert_not_called()
    assert "Objective refused: no safe height at the goal" in capsys.readouterr().out


def test_a_flight_command_runs_in_the_map_epoch_it_was_checked_in():
    """Task 15 F3: an epoch advance (which takes the goal lock, then cancels
    motion) cannot slip between the epoch check and the take-off or landing."""
    import time

    lock = threading.RLock()
    authority = {"mission_id": "m", "robot_map_epoch": 1, "run_id": "r"}
    advanced = threading.Event()

    def advance():
        with lock:
            authority["robot_map_epoch"] = 2
        advanced.set()

    def current():
        return dict(authority)

    executed_in = []

    def flight_command(action, goal=None):
        # Give a pending epoch advance every chance to run first.
        advanced.wait(0.3)
        executed_in.append(authority["robot_map_epoch"])

    bridge = SimpleNamespace(
        _goal_lock=lock,
        _mapping_authority=SimpleNamespace(current=current),
        flight_command=flight_command,
    )
    msg = {
        "type": "flight_command",
        "action": "takeoff",
        "mission_id": "m",
        "robot_map_epoch": 1,
        "map_run_id": "r",
    }
    checks = []

    def current_then_advance():
        # The second check is the one made just before the bridge call; the
        # advance starts right after it and waits for the goal lock.
        value = current()
        checks.append(value["robot_map_epoch"])
        if len(checks) == 2:
            threading.Thread(target=advance).start()
            time.sleep(0.05)
        return value

    bridge._mapping_authority = SimpleNamespace(current=current_then_advance)

    async def run():
        await dispatch_command(bridge, msg, asyncio.get_running_loop())

    asyncio.run(run())
    advanced.wait(1.0)
    assert checks == [1, 1] and executed_in == [1]


# ----------------------------------------------- the operator generation


def _operator_bridge():
    """A bridge whose every hook dispatch may call is a no-op."""
    from unittest.mock import MagicMock

    bridge = MagicMock()
    bridge._goal_lock = threading.RLock()
    bridge._mapping_authority = None
    bridge.objective_planner = None
    bridge.exploration = None
    bridge.goal_exploration = None
    bridge.operator_generation = 0
    return bridge


def _dispatch(bridge, msg):
    async def run():
        await dispatch_command(bridge, msg, asyncio.get_running_loop())

    asyncio.run(run())


def test_every_operator_command_type_bumps_the_operator_generation():
    """Ground-escape re-review r3: one cancellation generation for every
    operator command (OPERATOR_COMMAND_TYPES), bumped under the goal lock
    first thing in dispatch, so a zone-expiry restart can tell."""
    from adapters.session import OPERATOR_COMMAND_TYPES

    for kind in sorted(OPERATOR_COMMAND_TYPES):
        bridge = _operator_bridge()
        _dispatch(bridge, {"type": kind})
        assert bridge.operator_generation == 1, kind


@pytest.mark.parametrize(
    "msg",
    [
        {"type": "project_pixel", "request_id": "r", "u": 0.5, "v": 0.5},
        {"type": "project_pixel_arm", "armed": True},
        {"type": "pad_exclusions", "pads": []},
        {"type": "hello_ack"},
        {"type": "not_a_command"},
    ],
)
def test_camera_queries_and_protocol_messages_do_not_bump_it(msg):
    bridge = _operator_bridge()
    _dispatch(bridge, msg)
    assert bridge.operator_generation == 0


def test_the_operator_generation_is_bumped_under_the_goal_lock():
    class Bridge:
        def __init__(self):
            self._goal_lock = threading.RLock()
            self._generation = 0
            self.held = []
            self.mode = "idle"

        @property
        def operator_generation(self):
            return self._generation

        @operator_generation.setter
        def operator_generation(self, value):
            # Probed from another thread: is the goal lock held right now?
            free = []

            def probe():
                free.append(self._goal_lock.acquire(blocking=False))
                if free[-1]:
                    self._goal_lock.release()

            thread = threading.Thread(target=probe)
            thread.start()
            thread.join(timeout=2.0)
            self.held.append(free == [False])
            self._generation = value

    bridge = Bridge()
    _dispatch(bridge, {"type": "set_mode", "mode": "teleop"})
    assert bridge.operator_generation == 1 and bridge.held == [True]
    assert bridge.mode == "teleop"


@pytest.mark.parametrize(
    "msg",
    [
        # Refused: the map epoch moved (rejected before any per-command step).
        {
            "type": "plan_objective",
            "objective": "navigate",
            "goal": {"x": 1.0, "y": 0.0},
            "mission_id": "old",
            "robot_map_epoch": 0,
            "map_run_id": "old",
        },
        # Refused by the bridge.
        {"type": "explore", "enabled": True},
        # Malformed.
        {"type": "drive", "linear": "fast"},
    ],
)
def test_a_refused_or_malformed_operator_command_still_bumps_it(msg):
    """It still expresses operator intent: a restart must yield to it."""
    from unittest.mock import MagicMock

    bridge = _operator_bridge()
    bridge._mapping_authority = MagicMock()
    bridge._mapping_authority.current.return_value = {
        "mission_id": "new",
        "robot_map_epoch": 1,
        "run_id": "new",
    }
    bridge.exploration = MagicMock(active=False, coordinator=None)
    bridge.exploration_refusal = lambda: "no map yet"
    bridge.drive.side_effect = ValueError("could not convert string to float")
    try:
        _dispatch(bridge, msg)
    except ValueError:
        pass
    assert bridge.operator_generation == 1


def test_explore_refusal_has_correlated_terminal_outcome():
    bridge = SimpleNamespace(
        id="drone",
        exploration=SimpleNamespace(active=False, start=lambda: "MGG unavailable"),
    )
    results = []

    async def run():
        async def send(msg):
            results.append(msg)

        await dispatch_command(
            bridge,
            {"type": "explore", "enabled": True, "command_id": "click-1"},
            asyncio.get_running_loop(),
            send,
        )

    asyncio.run(run())
    assert results[-1]["command_id"] == "click-1"
    assert results[-1]["outcome"] == "refused"
    assert "MGG unavailable" in results[-1]["reason"]


def test_map_epoch_recheck_is_a_visible_refusal():
    from unittest.mock import Mock

    current = {"mission_id": "m", "robot_map_epoch": 0, "run_id": "r"}
    reader = Mock()
    reader.current.side_effect = [current, None]
    exploration = SimpleNamespace(active=False, start=Mock())
    bridge = SimpleNamespace(
        id="drone", exploration=exploration, _mapping_authority=reader
    )
    results = []

    async def run():
        async def send(result):
            results.append(result)

        await dispatch_command(
            bridge,
            {
                "type": "explore",
                "enabled": True,
                "command_id": "race",
                "mission_id": "m",
                "robot_map_epoch": 0,
                "map_run_id": "r",
            },
            asyncio.get_running_loop(),
            send,
        )

    asyncio.run(run())
    exploration.start.assert_not_called()
    assert results[-1]["outcome"] == "refused"
    assert "epoch changed during Explore" in results[-1]["reason"]


@pytest.mark.parametrize("kind", ["flight_command", "body_command", "plan_objective"])
@pytest.mark.parametrize("epoch_race", [False, True])
def test_executor_refusals_are_not_accepted(kind, epoch_race):
    from unittest.mock import Mock

    current = {"mission_id": "m", "robot_map_epoch": 0, "run_id": "r"}
    reader = Mock()
    reader.current.side_effect = [current, None if epoch_race else current]
    # The epoch race refuses before the call; otherwise the bridges' real
    # refusal returns: DroneBridge.flight_command's and HardwareBridge.
    # body_command's reason strings, the fallback planner's False. The real
    # implementations: test_fallback_planner_false_is_refused here,
    # test_body_command_returns_its_refusal_reason in test_adapter_ros2.
    real = {
        "flight_command": "the drone is landed; take off first",
        "body_command": "body command 'sit' has no service configured",
    }
    fn = Mock(return_value=real.get(kind, False))
    bridge = SimpleNamespace(id="drone", _mapping_authority=reader, **{kind: fn})
    results = []

    async def run():
        async def send(result):
            results.append(result)

        await dispatch_command(
            bridge,
            {
                "type": kind,
                "action": "explore_region",
                "objective": "navigate",
                "command_id": "executor",
                "mission_id": "m",
                "robot_map_epoch": 0,
                "map_run_id": "r",
            },
            asyncio.get_running_loop(),
            send,
        )

    asyncio.run(run())
    assert results[-1]["outcome"] == "refused"
    expected = {
        "flight_command": "take off first",
        "body_command": "no service configured",
        "plan_objective": "planning failed",
    }
    assert ("epoch changed" if epoch_race else expected.get(kind, "")) in results[-1][
        "reason"
    ]


@pytest.mark.parametrize("objective", ["navigate", "return_home"])
def test_fallback_planner_false_is_refused(sim_module, objective):
    """The real adapter_sim fallbacks return False with no objective planner
    (or a failed plan): not accepted (review-r1 P2-4)."""
    import types

    bridge = SimpleNamespace(id="sim", objective_planner=None)
    for name in ("plan_objective", "return_home"):
        setattr(
            bridge,
            name,
            types.MethodType(getattr(sim_module.RobotBridge, name), bridge),
        )
    results = []

    async def run():
        async def send(result):
            results.append(result)

        await dispatch_command(
            bridge,
            {
                "type": "plan_objective",
                "objective": objective,
                "goal": {"x": 1.0, "y": 2.0},
                "command_id": "fallback",
            },
            asyncio.get_running_loop(),
            send,
        )

    asyncio.run(run())
    assert results[-1]["outcome"] == "refused"
    assert "planning failed" in results[-1]["reason"]


def test_refused_explore_does_not_reset_handback():
    from unittest.mock import Mock

    prepare = Mock()
    bridge = SimpleNamespace(
        exploration=SimpleNamespace(active=False, start=lambda: "pending stop"),
        prepare_operator_exploration=prepare,
    )
    _dispatch(bridge, {"type": "explore", "enabled": True})
    prepare.assert_not_called()


def test_refused_claim_does_not_reset_handback():
    from unittest.mock import Mock

    prepare = Mock()
    bridge = SimpleNamespace(
        objective_planner=SimpleNamespace(
            claim_objective=Mock(side_effect=ValueError("bad goal")),
            execute_claimed=Mock(),
        ),
        prepare_operator_exploration=prepare,
    )
    _dispatch(
        bridge,
        {"type": "plan_objective", "objective": "navigate", "explore_if_unknown": True},
    )
    prepare.assert_not_called()


def test_accepted_drive_packets_only_acknowledge_stream_boundaries(capsys):
    bridge = SimpleNamespace(id="drone", drive=lambda *args: None)
    results = []

    async def run():
        async def send(result):
            results.append(result.copy())

        for i, speed in enumerate([1, 1, 0.5, 0, 0]):
            await dispatch_command(
                bridge,
                {"type": "drive", "linear": speed, "command_id": str(i)},
                asyncio.get_running_loop(),
                send,
            )

    asyncio.run(run())
    assert len(results) == 2
    assert [r["drive_stream"] for r in results] == ["start", "stop"]
    assert capsys.readouterr().out.count("Command outcome:") == 2
