"""The drone's simulated battery and the time it needs to get home (§2, §4.3).

A full battery flies `flight_time_s` at hover. Flying drains faster with the
square of speed (relative to cruise) and with climb; descending does not give
charge back, and a landed, disarmed drone draws nothing. Remaining flight time
is quoted at cruise, the rate the drone flies home at.
"""

from __future__ import annotations

from dataclasses import dataclass

from adapters.drone_config import BatteryConfig

NO_ACTION = "none"
RETURN = "return"
LAND_NOW = "land_now"


def drain_multiplier(
    config: BatteryConfig, speed_mps: float, climb_mps: float, cruise_mps: float
) -> float:
    return (
        1.0
        + config.speed_coeff * (max(0.0, speed_mps) / cruise_mps) ** 2
        + config.climb_coeff * max(0.0, climb_mps) / config.climb_ref_mps
    )


class DroneBattery:
    def __init__(
        self, config: BatteryConfig, cruise_mps: float, charge: float = 1.0
    ) -> None:
        self.config = config
        self.cruise_mps = float(cruise_mps)
        self.charge = min(1.0, max(0.0, float(charge)))
        self._recharged_at: float | None = None

    def step(
        self, dt_s: float, armed: bool, speed_mps: float, climb_mps: float
    ) -> None:
        if not armed or dt_s <= 0.0:
            return
        rate = drain_multiplier(self.config, speed_mps, climb_mps, self.cruise_mps)
        self.charge = max(0.0, self.charge - dt_s * rate / self.config.flight_time_s)

    def remaining_flight_s(self) -> float:
        at_cruise = drain_multiplier(self.config, self.cruise_mps, 0.0, self.cruise_mps)
        return self.charge * self.config.flight_time_s / at_cruise

    def start_recharge(self, now: float) -> None:
        if self.config.recharge_s <= 0.0:
            self.charge = 1.0
            self._recharged_at = None
        else:
            self._recharged_at = now + self.config.recharge_s

    def recharge_remaining_s(self, now: float) -> float | None:
        if self._recharged_at is None:
            return None
        return max(0.0, self._recharged_at - now)

    def update_recharge(self, now: float) -> bool:
        """Finish a due recharge; True exactly when it finished now."""
        if self._recharged_at is None or now < self._recharged_at:
            return False
        self.charge = 1.0
        self._recharged_at = None
        return True


def time_needed_home(
    config: BatteryConfig,
    route_length_m: float | None,
    straight_m: float,
    cruise_mps: float,
    landing_s: float,
) -> float:
    """Route home at cruise x route_factor, else straight line x
    straight_factor; plus `landing_s`, the return's time beyond its route
    (DroneConfig.return_overhead_s), and the reserve."""
    if route_length_m is not None:
        distance = route_length_m * config.route_factor
    else:
        distance = straight_m * config.straight_factor
    return distance / cruise_mps + landing_s + config.reserve_s


def flight_reach_m(
    config: BatteryConfig, remaining_s: float, cruise_mps: float, landing_s: float
) -> float:
    """Metres the drone may still fly out and back (drone scout §4.3): the
    time left after landing and the reserve, at cruise, over the route
    factor. MGG caps the drone's tour and bids by it."""
    spare = remaining_s - landing_s - config.reserve_s
    return max(0.0, spare) * cruise_mps / config.route_factor


@dataclass(frozen=True)
class BatteryVerdict:
    remaining_s: float
    needed_s: float
    margin_s: float
    action: str
    warning: bool


def battery_verdict(
    config: BatteryConfig, remaining_s: float, needed_s: float
) -> BatteryVerdict:
    """LAND_NOW at the critical level; RETURN once the time left is within
    `return_slack_s` of the time needed home (diag-drone6 §5.2: a return
    at 0 s margin leaves no room for a failed route home). `margin_s` is
    the time left over the time needed, slack not counted."""
    margin = remaining_s - needed_s
    if remaining_s <= config.critical_s:
        action = LAND_NOW
    elif margin <= config.return_slack_s:
        action = RETURN
    else:
        action = NO_ACTION
    return BatteryVerdict(
        remaining_s, needed_s, margin, action, margin <= config.warn_margin_s
    )
