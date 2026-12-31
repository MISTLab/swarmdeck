"""Lane drone-smooth: teleoperating the drone without oscillation.

The operator: "even teleoperating the drone oscillates a lot". The real
drone bridge drives a simulated position controller with the dynamics of
the ARGoS drone it flies (JoltDronePlant below), on a fake clock: DrivePanel
packets every 120 ms, the bridge's 20 Hz teleop tick and its deadman and
link watchdogs, odometry back from the plant. The assertions bound
overshoot, reversal, oscillation and deceleration.
"""

import math
import time
from types import SimpleNamespace

import pytest

from adapters.test.test_drone_bridge import (  # noqa: F401 (fixtures)
    drone_module,
    fake_clock,
    make_bridge,
)

GRAVITY = 9.81
PACKET_S = 0.12  # DrivePanel's drive interval
TICK_S = 0.05  # the bridge's watchdog timer (_teleop_tick)
PHYSICS_S = 0.005


class JoltDronePlant:
    """The ARGoS Jolt drone's position control (argos3 90a4c804,
    src/plugins/robots/drone/simulator/jolt_drone_model.cpp), reduced to
    its outer loops:

    - XY: velocity command XY_POS_KP (1/s) times the position error, at
      most max_xy_velocity; acceleration XY_VEL_KP (3/s) times the velocity
      error, within the tilt limit (0.5 rad); the attitude loop as a
      first-order lag of `attitude_tau_s`;
    - Z: the altitude PD, (ALTITUDE_KP e + ALTITUDE_KD (v_ff - vz)) / MASS,
      v_ff the setpoint's rate of climb clamped to Z_VEL_MAX.
    """

    def __init__(self, x=1.0, y=2.0, z=1.3, attitude_tau_s=0.15):
        self.position = [x, y, z]
        self.velocity = [0.0, 0.0, 0.0]
        self.acceleration = [0.0, 0.0]
        self.tau = attitude_tau_s
        self._previous_z = None
        self.wall_x = None  # a wall the drone cannot pass

    def step(self, setpoint, dt):
        ex, ey = setpoint.x - self.position[0], setpoint.y - self.position[1]
        command = [ex * 1.0, ey * 1.0]
        norm = math.hypot(*command)
        if norm > 5.0:
            command = [c * 5.0 / norm for c in command]
        wanted = [3.0 * (c - v) for c, v in zip(command, self.velocity)]
        limit = GRAVITY * math.tan(0.5)
        norm = math.hypot(*wanted)
        if norm > limit:
            wanted = [w * limit / norm for w in wanted]
        for i in range(2):
            self.acceleration[i] += (wanted[i] - self.acceleration[i]) * dt / self.tau
        climb = (
            0.0
            if self._previous_z is None
            else max(-0.05, min(0.05, (setpoint.z - self._previous_z) / dt))
        )
        self._previous_z = setpoint.z
        az = (
            5.0 * (setpoint.z - self.position[2]) + 6.0 * (climb - self.velocity[2])
        ) / 0.812
        for i, a in enumerate((*self.acceleration, az)):
            self.velocity[i] += a * dt
            self.position[i] += self.velocity[i] * dt
        if self.wall_x is not None and self.position[0] > self.wall_x:
            self.position[0], self.velocity[0], self.acceleration[0] = (
                self.wall_x,
                0.0,
                0.0,
            )


class Flight:
    """The bridge, the plant and the clock, stepped together."""

    def __init__(self, drone_module, sim_module, monkeypatch, yaw=0.0):
        import adapters.runtime as runtime

        self.clock = fake_clock(monkeypatch, drone_module, runtime)
        self.bridge = make_bridge(drone_module, sim_module)
        self.plant = JoltDronePlant()
        self.yaw = yaw
        self.setpoint = None
        self.samples = []  # (t, position, velocity, setpoint)
        self._next_tick = self.clock[0]
        self._sync()

    def _sync(self):
        x, y, z = self.plant.position
        pose = {"x": x, "y": y, "z": z, "yaw": self.yaw}
        self.bridge.map_pose = lambda: dict(pose)
        self.bridge._velocity = tuple(self.plant.velocity)
        self.bridge._odom_at = self.clock[0]
        self.bridge._last_link_at = self.clock[0]
        calls = self.bridge._publish_setpoint.call_args
        if calls is not None:
            self.setpoint = calls.args[0]
        if self.setpoint is None:
            self.setpoint = SimpleNamespace(x=x, y=y, z=z, yaw=self.yaw)

    def run(self, seconds, packet=None, packets_until=None, link=True):
        """Fly `seconds`; `packet` (linear, angular, vertical) is sent every
        PACKET_S until `packets_until` (seconds from now; default all)."""
        start = self.clock[0]
        next_packet = start
        last_packet = start + (seconds if packets_until is None else packets_until)
        end = start + seconds
        while self.clock[0] < end - 1e-9:
            now = self.clock[0]
            if packet is not None and now >= next_packet - 1e-9:
                if now <= last_packet + 1e-9:
                    self.bridge.drive(*packet)
                next_packet += PACKET_S
            if now >= self._next_tick - 1e-9:
                self.bridge.drive_watchdog()
                if not link:
                    self.bridge._last_link_at = start
                    self.bridge.link_watchdog()
                self.bridge._teleop_tick()
                self._next_tick += TICK_S
            self._sync()
            self.plant.step(self.setpoint, PHYSICS_S)
            self.clock[0] += PHYSICS_S
            self._sync()
            if not link:
                self.bridge._last_link_at = start
            self.samples.append(
                (
                    self.clock[0],
                    list(self.plant.position),
                    list(self.plant.velocity),
                    self.setpoint,
                )
            )

    def release(self):
        self.bridge.drive(0.0, 0.0, 0.0)
        self._sync()

    def since(self, t):
        return [s for s in self.samples if s[0] >= t]


def along(samples, axis=0):
    return [s[1][axis] for s in samples], [s[2][axis] for s in samples]


def accelerations(velocities):
    return [(b - a) / PHYSICS_S for a, b in zip(velocities, velocities[1:])]


def reversals(velocities, threshold=0.02):
    """Sign changes of a velocity beyond `threshold`: an oscillation."""
    signs = [math.copysign(1, v) for v in velocities if abs(v) > threshold]
    return sum(1 for a, b in zip(signs, signs[1:]) if a != b)


def test_holding_forward_cruises_at_the_command_without_overshoot(
    drone_module, sim_module, monkeypatch
):
    flight = Flight(drone_module, sim_module, monkeypatch)
    flight.run(5.0, packet=(1.0, 0.0, 0.0))
    _x, vx = along(flight.samples)
    assert max(vx) <= 1.0 * 1.03  # no overshoot of the commanded speed
    cruise = [v for t, v in zip((s[0] for s in flight.samples), vx) if t > 1003.0]
    assert min(cruise) >= 0.95 and max(cruise) - min(cruise) <= 0.05
    assert reversals(vx) == 0
    # Started at a ramp, not a step to full speed.
    assert max(abs(a) for a in accelerations(vx)) <= 2.0


def test_releasing_forward_decelerates_without_flying_back(
    drone_module, sim_module, monkeypatch
):
    """The old setpoint snapped to the drone: it overshot the release point
    by 0.28 m and flew 0.29 m back at up to 0.29 m/s."""
    flight = Flight(drone_module, sim_module, monkeypatch)
    flight.run(4.0, packet=(1.0, 0.0, 0.0))
    released = flight.clock[0]
    at_release = flight.plant.position[0]
    flight.release()
    flight.run(4.0)
    x, vx = along(flight.since(released))
    assert min(vx) >= -0.02, "flew back after the release"
    assert max(x) - x[-1] <= 0.02
    assert reversals(vx) == 0
    # Decelerated at a comfortable rate, and stopped.
    assert max(-a for a in accelerations(vx)) <= 1.5
    assert abs(vx[-1]) < 0.02
    assert 0.3 <= x[-1] - at_release <= 1.0
    assert not flight.bridge.teleop.active and flight.bridge.mode == "idle"


def test_packet_gaps_of_two_periods_are_ignored(drone_module, sim_module, monkeypatch):
    flight = Flight(drone_module, sim_module, monkeypatch)
    flight.run(2.0, packet=(1.0, 0.0, 0.0))
    start = flight.clock[0]
    for _ in range(4):  # two packets lost, then one sent, four times
        flight.run(3 * PACKET_S, packet=(1.0, 0.0, 0.0), packets_until=0.0)
    _x, vx = along(flight.since(start))
    assert min(vx) >= 0.95
    assert flight.bridge.mode == "teleop"


def test_a_zero_packet_between_two_drives_is_a_dip_not_a_restart(
    drone_module, sim_module, monkeypatch
):
    """A key swapped or the joystick through its centre: one zero packet
    between drive packets. The drive resumes from the drone's speed."""
    flight = Flight(drone_module, sim_module, monkeypatch)
    flight.run(3.0, packet=(1.0, 0.0, 0.0))
    start = flight.clock[0]
    flight.release()
    flight.run(PACKET_S)
    flight.run(3.0, packet=(1.0, 0.0, 0.0))
    _x, vx = along(flight.since(start))
    assert min(vx) >= 0.85
    assert reversals(vx) == 0


def test_the_deadman_stops_the_drone_without_flying_back(
    drone_module, sim_module, monkeypatch
):
    flight = Flight(drone_module, sim_module, monkeypatch)
    flight.run(3.0, packet=(1.0, 0.0, 0.0))
    last = flight.bridge._last_drive_at  # the last packet
    flight.run(last + 0.40 - flight.clock[0])  # within the deadman: flying on
    assert flight.bridge.mode == "teleop"
    flight.run(0.10)  # the deadman (0.45 s) has fired
    assert flight.bridge.mode == "idle" and not flight.bridge.teleop.active
    flight.run(3.0)
    x, vx = along(flight.since(last))
    assert min(vx) >= -0.02 and reversals(vx) == 0
    assert abs(vx[-1]) < 0.02
    stopped = next(
        t for t, v in zip((s[0] for s in flight.since(last)), vx) if v < 0.05
    )
    assert stopped - last <= 1.8
    assert x[-1] - x[0] <= 1.1


def test_a_lost_link_stops_teleop_the_same_way(drone_module, sim_module, monkeypatch):
    flight = Flight(drone_module, sim_module, monkeypatch)
    flight.run(3.0, packet=(1.0, 0.0, 0.0))
    lost = flight.clock[0]
    flight.bridge._last_link_at = lost - 3600.0
    flight.bridge.link_watchdog()
    assert flight.bridge.mode == "idle" and not flight.bridge.teleop.active
    flight.run(3.0)
    _x, vx = along(flight.since(lost))
    assert min(vx) >= -0.02 and abs(vx[-1]) < 0.02


def test_turning_while_driving_stays_on_the_setpoint_and_stops_cleanly(
    drone_module, sim_module, monkeypatch
):
    flight = Flight(drone_module, sim_module, monkeypatch)
    flight.run(1.5, packet=(1.0, 0.0, 0.0))
    flight.run(3.0, packet=(1.0, 0.8, 0.0))
    # The setpoint leads the drone by about its speed's worth, never more
    # than the leash.
    assert all(
        math.hypot(s[3].x - s[1][0], s[3].y - s[1][1]) <= 1.0 + 1e-6
        for s in flight.samples
    )
    released = flight.clock[0]
    heading = math.atan2(flight.plant.velocity[1], flight.plant.velocity[0])
    flight.release()
    flight.run(4.0)
    after = flight.since(released)
    along_heading = [
        s[2][0] * math.cos(heading) + s[2][1] * math.sin(heading) for s in after
    ]
    assert min(along_heading) >= -0.02
    assert math.hypot(*after[-1][2][:2]) < 0.02


def test_releasing_move_up_stops_the_climb_without_bouncing(
    drone_module, sim_module, monkeypatch
):
    flight = Flight(drone_module, sim_module, monkeypatch)
    flight.run(3.0, packet=(0.0, 0.0, 0.8))
    released = flight.clock[0]
    flight.release()
    flight.run(4.0)
    z, vz = along(flight.since(released), axis=2)
    assert max(z) - z[-1] <= 0.03
    assert min(vz) >= -0.03
    assert abs(vz[-1]) < 0.02


def test_releasing_forward_while_climbing_stops_only_the_forward_push(
    drone_module, sim_module, monkeypatch
):
    flight = Flight(drone_module, sim_module, monkeypatch)
    flight.run(3.0, packet=(1.0, 0.0, 0.5))
    released = flight.clock[0]
    flight.run(3.0, packet=(0.0, 0.0, 0.5))
    x, vx = along(flight.since(released))
    _z, vz = along(flight.since(released), axis=2)
    assert min(vx) >= -0.02 and max(x) - x[-1] <= 0.02
    assert vz[-1] > 0.3  # still climbing


def test_a_drone_held_back_by_a_wall_is_not_pushed_on_and_holds_where_it_is(
    drone_module, sim_module, monkeypatch
):
    """Carry 4 (Task 14 M-4) kept: the setpoint never more than the leash
    ahead of a drone that cannot follow, and ending teleop holds it where it
    is."""
    flight = Flight(drone_module, sim_module, monkeypatch)
    flight.plant.wall_x = 1.6
    flight.run(4.0, packet=(1.0, 0.0, 0.0))
    assert all(s[3].x - s[1][0] <= 1.0 + 1e-6 for s in flight.samples)
    flight.release()
    hold = flight.bridge._publish_setpoint.call_args.args[0]
    assert hold.x == pytest.approx(1.6, abs=1e-6)


def test_move_down_keeps_its_clearance_over_observed_ground(
    drone_module, sim_module, monkeypatch
):
    import numpy as np

    flight = Flight(drone_module, sim_module, monkeypatch)
    xs, ys = np.meshgrid(np.arange(-2.0, 4.0, 0.1), np.arange(0.0, 4.0, 0.1))
    floor = np.column_stack([xs.ravel(), ys.ravel(), np.zeros(xs.size)])
    flight.bridge.ground.add_points(floor, (1.0, 2.0, 1.3))
    flight.run(6.0, packet=(0.0, 0.0, -0.4))
    assert all(s[3].z >= 0.5 - 1e-6 for s in flight.samples)
    flight.release()
    flight.run(3.0)
    assert flight.plant.position[2] >= 0.5 - 0.03
