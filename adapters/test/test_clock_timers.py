"""The adapter's periodic callbacks run as its clock moves, and only then."""

import threading
import time

import pytest

from adapters.clock_timers import ClockTimers


def test_each_callback_runs_once_its_period_has_passed_on_the_clock():
    now = [100.0]
    timers = ClockTimers(clock_s=lambda: now[0])
    ran = {0.2: 0, 0.05: 0, 1.0: 0}
    for period in ran:
        timers.create_timer(
            period, lambda period=period: ran.__setitem__(period, ran[period] + 1)
        )
    for _ in range(100):  # Ten seconds of /clock at its 0.1 s step.
        now[0] = round(now[0] + 0.1, 1)
        timers.run(now[0])
    # A period shorter than the clock's step runs once a step.
    assert ran == {0.2: 50, 0.05: 100, 1.0: 10}


def test_no_burst_of_clock_messages_runs_a_callback_early_or_puts_it_in_debt():
    """The executor's own timers, called early in a burst, were then not due
    again for as long as the burst had overshot (clock_timers.py)."""
    now = [100.0]
    timers = ClockTimers(clock_s=lambda: now[0])
    ran = []
    timers.create_timer(0.2, lambda: ran.append(now[0]))
    for _ in range(1000):  # The same instant delivered a thousand times.
        timers.run(now[0])
    assert ran == []
    for _ in range(20):
        now[0] = round(now[0] + 0.1, 1)
        for _ in range(50):
            timers.run(now[0])
    assert ran == pytest.approx([100.2 + 0.2 * i for i in range(10)])
    # A clock that leapt runs it once, not once per period missed; one that
    # went back starts the period again.
    now[0] = 500.0
    assert timers.run(now[0]) == 1 and timers.run(now[0]) == 0
    now[0] = 10.0
    assert timers.run(now[0]) == 0
    now[0] = 10.2
    assert timers.run(now[0]) == 1


def test_cancel_and_reset_as_the_wake_timer_uses_them():
    now = [0.0]
    timers = ClockTimers(clock_s=lambda: now[0])
    ran = []
    timer = timers.create_timer(0.5, lambda: ran.append(now[0]))
    timer.cancel()
    now[0] = 1.0
    assert timers.run(now[0]) == 0 and timer.is_canceled()
    timer.timer_period_ns = int(0.2e9)
    timer.reset()
    now[0] = 1.1
    assert timers.run(now[0]) == 0
    now[0] = 1.2
    assert timers.run(now[0]) == 1 and ran == [1.2]


def test_a_timer_on_another_clock_is_the_nodes_own():
    calls = []

    class Node:
        def create_timer(self, *args, **kwargs):
            calls.append((args, kwargs))
            return "node timer"

    timers = ClockTimers(clock_s=lambda: 0.0)
    timers._create_timer = Node().create_timer
    assert timers.create_timer(0.02, print, clock="steady") == "node timer"
    assert calls == [((0.02, print), {"clock": "steady"})]


def test_an_overloaded_executor_thread_does_not_silence_the_callbacks():
    """The measurement in clock_timers.py, on the real executor: a burst of
    subscription callbacks worth more than the thread, then quiet. The
    executor's own simulation-time timer is called early throughout the burst
    and is then silent; the clock-driven callback keeps its period."""
    rclpy = pytest.importorskip("rclpy")
    pytest.importorskip("rclpy.experimental")
    from rclpy.experimental import EventsExecutor
    from rclpy.parameter import Parameter
    from rclpy.qos import QoSProfile, QoSReliabilityPolicy
    from rosgraph_msgs.msg import Clock
    from std_msgs.msg import String

    rclpy.init()
    try:
        source = rclpy.create_node("clock_timers_test_source")
        best = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT)
        clock_pub = source.create_publisher(Clock, "/clock", best)
        load_pub = source.create_publisher(String, "/clock_timers_test_load", 200)
        node = rclpy.create_node(
            "clock_timers_test",
            parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
        )
        sim = [100.0]
        executor_timer, clock_driven = [], []
        for _ in range(6):  # Six robots' ticks and watchdogs.
            node.create_timer(0.2, lambda: executor_timer.append(sim[0]))
            for period in (0.2, 0.1, 0.05, 0.02):
                node.create_timer(period, lambda: None)
        ClockTimers(node).create_timer(0.2, lambda: clock_driven.append(sim[0]))

        def busy(_msg):
            end = time.perf_counter() + 0.012
            while time.perf_counter() < end:
                pass

        node.create_subscription(String, "/clock_timers_test_load", busy, 200)
        executor = EventsExecutor()
        executor.add_node(node)
        threading.Thread(target=executor.spin, daemon=True).start()
        time.sleep(1.0)
        for step in range(250):  # 25 simulated seconds at real time.
            sim[0] = round(sim[0] + 0.1, 1)
            message = Clock()
            message.clock.sec = int(sim[0])
            message.clock.nanosec = int(round((sim[0] - int(sim[0])) * 1e9)) % 10**9
            clock_pub.publish(message)
            if 30 <= step < 80:  # 120 % of the thread for five seconds.
                for _ in range(10):
                    load_pub.publish(String())
            time.sleep(0.1)
        executor.shutdown(timeout_sec=2.0)
    finally:
        rclpy.shutdown()

    def per_second(stamps, start, end):
        return sum(start < s <= end for s in stamps) / (end - start)

    # After the burst (it ends at 108 s; its backlog is done by 112 s).
    assert per_second(clock_driven, 113.0, 125.0) == pytest.approx(5.0, abs=0.5)
    assert max(b - a for a, b in zip(clock_driven, clock_driven[1:])) < 3.0
    # The defect this replaces (30 a second is healthy); if rclpy ever fixes
    # it, this line says so.
    assert per_second(executor_timer, 113.0, 125.0) < 6 * 1.0
