"""The drone's flight states (drone scout design §4.1).

landed (disarmed) -> taking_off -> flying (hovering, exploring or flying to
a goal) -> returning -> landing -> landed; emergency_landing from any flying
state. A landing that is called off (the ground turned out unsafe) goes back
to flying; a return's landing whose site is taken (a peer on it) goes back to
returning, to choose another site. The state is published in the fleet status.
"""

from __future__ import annotations

from dataclasses import dataclass
import math

LANDED = "landed"
TAKING_OFF = "taking_off"
FLYING = "flying"
RETURNING = "returning"
LANDING = "landing"
EMERGENCY_LANDING = "emergency_landing"
FLIGHT_STATES = (LANDED, TAKING_OFF, FLYING, RETURNING, LANDING, EMERGENCY_LANDING)
AIRBORNE = frozenset(FLIGHT_STATES) - {LANDED}

_TRANSITIONS = {
    LANDED: {TAKING_OFF},
    TAKING_OFF: {FLYING, LANDING, EMERGENCY_LANDING},
    FLYING: {RETURNING, LANDING, EMERGENCY_LANDING},
    RETURNING: {FLYING, LANDING, EMERGENCY_LANDING},
    LANDING: {LANDED, FLYING, RETURNING, EMERGENCY_LANDING},
    EMERGENCY_LANDING: {LANDED},
}


class FlightStateError(ValueError):
    pass


class FlightStateMachine:
    def __init__(self, now: float = 0.0) -> None:
        self.state = LANDED
        self.since = float(now)

    def can(self, new: str) -> bool:
        return new in _TRANSITIONS[self.state]

    def go(self, new: str, now: float) -> None:
        if not self.can(new):
            raise FlightStateError(f"cannot go from {self.state} to {new}")
        self.state = new
        self.since = float(now)


@dataclass(frozen=True)
class TakeoffCheck:
    allowed: bool
    reason: str | None = None


def takeoff_check(
    state: str,
    battery_fraction: float,
    takeoff_min: float,
    space_above_clear: bool,
    recharge_remaining_s: float | None,
) -> TakeoffCheck:
    """Whether the drone may take off now, and why not (§4.2)."""
    if state == TAKING_OFF:
        return TakeoffCheck(False, "already taking off")
    if state != LANDED:
        return TakeoffCheck(False, "already flying")
    if recharge_remaining_s is not None and recharge_remaining_s > 0.0:
        return TakeoffCheck(False, f"recharging ({recharge_remaining_s:.0f} s left)")
    if battery_fraction < takeoff_min:
        # Rounded down, so the level shown is below the minimum too; the
        # epsilon keeps 0.29 from showing as 28%.
        shown = math.floor(battery_fraction * 100 + 1e-9)
        return TakeoffCheck(
            False,
            f"battery {shown}% is below the "
            f"{takeoff_min * 100:.0f}% take-off minimum",
        )
    if not space_above_clear:
        return TakeoffCheck(False, "the space above is not clear")
    return TakeoffCheck(True)
