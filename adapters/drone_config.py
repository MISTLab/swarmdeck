"""The drone's mission parameters (drone scout design §2, §4).

Flight limits come from the platform (`spawn_fleet.FlightSpec`); the session
config may adjust the mission under `fleet.drone`:

    fleet:
      drone:
        takeoff_height_m: 1.2
        height_band_m: [0.8, 2.5]
        # "Explore here": the box around the clicked point.
        explore_half_extent_m: 5.0
        explore_below_m: 10.0
        explore_above_m: 2.0
        teleop_mps: 1.0          # teleoperation speed along the heading
        # How the adapter talks to EGO-Planner (adapters/ego_link.py):
        # "ordered" (ordered commands, the default) or "legacy"
        # (goal/cancel topics, for tools that publish those themselves).
        ego_commands: ordered
        # Who flies a Navigate: "ego" (EGO-Planner, the default) or "mgg"
        # (MGG's local planner and swarmdeck_sim's drone_path_follower).
        planner: ego
        # EGO-Planner down this long (adapters/ego_health.py): the drone
        # lands at the nearest safe site (lane ego-health).
        ego_down_land_s: 20
        # Monotonic seconds without an executable exploration path; then
        # seconds of refused return before trying a qualified landing away.
        no_plan_return_s: 90
        no_plan_land_s: 30
        battery:
          recharge_s: 300        # 0 = instant swap
          auto_relaunch: true
          takeoff_min: 0.4
          # The low-battery return starts this much before the time left
          # reaches the time needed home (trip, landing and reserve), so a
          # failed route home does not eat the reserve (diag-drone6 §5.2).
          return_slack_s: 25

Unknown keys are refused: a misspelt battery setting must not silently leave
the default in force.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field, fields
import math
from typing import Any

# How the adapter talks to EGO-Planner (adapters/ego_link.py). Here, not
# there: the drone and MGG containers mount this file alone.
EGO_COMMANDS = ("legacy", "ordered")
PLANNERS = ("ego", "mgg")
SCOUT_BAND_MARGIN_M = 0.15
# A landing site the drone has to fly to, level, has its ground at least this
# far under the drone's underside (review r1 I2).
LANDING_SITE_BELOW_M = 0.3
# The one clearance budget (operator policy after run drone-r7, lane
# drone-door): the drone's footprint radius, DroneConfig.footprint_radius_m,
# the half-diagonal of its 0.5 x 0.5 m spec (a 0.71 m disc round a 35 cm
# drone), already holds the safety margin. No layer adds a margin on top of
# it for flight that passes a wall; each derives its own value from it here,
# rounded DOWN to that layer's grid, without another body margin. Raw
# occupied-voxel rasterization can still close an oblique narrow opening:
# - MGG's aerial body: the square circumscribing the footprint circle (side
#   2r, 0.708 m; lane dronebox: the inscribed square, side r*sqrt(2), let a
#   certified centre have a wall voxel's face 0.30 m off, inside the rotor
#   circle), no size extension, swept exactly on MGG's map grid. The r2
#   free-run eligibility policy below is a floor under it (.600001 m) so it
#   cannot offer EGO an unexecutable three-voxel opening;
# - EGO's grid_map/obstacles_inflation: r on EGO's 0.1 m grid (0.3 m);
# - the adapter's pass-through wall distance: r on its 0.2 m cells (0.2 m,
#   to cell centres: WALL_TOUCH_M, intermediate EGO goals).
# Points the drone dwells at (a scouting route's last goal, where it hovers;
# landing and take-off sites) keep DWELL_CLEARANCE_M.
FOOTPRINT_RADIUS_M = 0.354
DWELL_CLEARANCE_M = 1.0
EGO_GRID_RESOLUTION_M = 0.1
ADAPTER_CELL_M = 0.2
# EGO's binary inflation needs two free cells between inflated jambs.
# Operator/supervisor r2: reject A (.6 m) until EGO can fly it; B is shared
# by MGG sweeps and the adapter backstop. This is a run-eligibility policy,
# not another physical body margin.
MIN_AERIAL_FREE_RUN_M = 0.8


def validate_aerial_free_run(footprint_radius_m: float) -> None:
    supported = (
        2 * ego_obstacles_inflation_m(footprint_radius_m) + 2 * EGO_GRID_RESOLUTION_M
    )
    if MIN_AERIAL_FREE_RUN_M + 1e-9 < supported:
        raise ValueError(
            "MIN_AERIAL_FREE_RUN_M is below EGO's inflated-grid capability"
        )


def round_down_to_grid(value_m: float, grid_m: float) -> float:
    """`value_m` in whole cells of `grid_m`, rounded down."""
    return round(math.floor(value_m / grid_m + 1e-9) * grid_m, 9)


def ego_obstacles_inflation_m(
    footprint_radius_m: float, resolution_m: float = EGO_GRID_RESOLUTION_M
) -> float:
    """EGO plans a point, so its inflation stands for the body: the budget
    in whole EGO cells (EGO inflates ceil(inflation / resolution) cells)."""
    return round_down_to_grid(footprint_radius_m, resolution_m)


def adapter_pass_clearance_m(
    footprint_radius_m: float, cell_m: float = ADAPTER_CELL_M
) -> float:
    """How near a seen cell's centre a point the drone passes may come."""
    return round_down_to_grid(footprint_radius_m, cell_m)


def mgg_aerial_box_side_m(footprint_radius_m: float, voxel_m: float) -> float:
    """Grid-aligned sweep width: the square containing the rotor circle at
    any yaw, never under the minimum eligible voxel run.

    The voxel size is supplied by the MGG launch (MOLA_MAP_RESOLUTION_M).
    The run floor is just wider than the last refused voxel run; the
    micrometre makes touching refusal stable under grid/navigation roundoff.
    """
    validate_aerial_free_run(footprint_radius_m)
    return max(
        2.0 * footprint_radius_m,
        MIN_AERIAL_FREE_RUN_M - voxel_m + 1e-6,
    )


# The tolerance EGO's occupied-start check allows while executing
# (ego_replan_fsm.cpp).
EGO_OCCUPIED_START_TOLERANCE_M = 0.1
EGO_OBSTACLES_INFLATION_M = ego_obstacles_inflation_m(FOOTPRINT_RADIUS_M)
# EGO routes arrive within this of their goal (adapters/ego_route.EgoRoute):
# a return may hold that far under the take-off height it flew home at.
EGO_ARRIVAL_M = 0.5
# So a return arriving short still finds home sites far enough under it:
# the take-off height is at least this (review r2 I2, r3 I2), 0.9 m.
MIN_TAKEOFF_HEIGHT_M = LANDING_SITE_BELOW_M + EGO_ARRIVAL_M + 0.1
# The return's time model (diag-drone3 §3, run drone-3mps: 12.6 s from the
# trigger to touchdown against 7.0 s budgeted, 3.5 s into the reserve).
# The descent setpoint is followed at this fraction of descent_mps: 1.26 to
# 0.115 m took 4.1 s at 0.4 m/s set, 0.28 m/s.
DESCENT_TRACKING = 0.7
# Touchdown confirmed (setpoint 0.2 m under the drone, climb under
# touchdown_speed_mps for 1 s, through the climb filter): 3.1 s measured.
TOUCHDOWN_SETTLE_S = 3.0
# From the trigger to the route flown: the claim, MGG's plan (0.3-0.4 s in
# mgg.log) and EGO taking the goal.
RETURN_START_S = 1.0
# Braking from cruise (3 m/s at 3 m/s^2: 1 s) and settling over the site
# below LANDING_SETTLE_MPS (flight_supervisor) before descending.
ARRIVAL_S = 2.0
# Moving over a site up to home_tolerance_m off the pad: 1.2 m took 1.5 s.
SITE_MOVE_MPS = 0.8
MIN_SCOUT_BAND_WIDTH_M = 2 * SCOUT_BAND_MARGIN_M + 0.2


def _number(value, where: str) -> float:
    if isinstance(value, bool):
        raise ValueError(f"{where} must be a number, got {value!r}")
    try:
        number = float(value)
    except (TypeError, ValueError):
        raise ValueError(f"{where} must be a number, got {value!r}") from None
    if not math.isfinite(number):
        raise ValueError(f"{where} must be finite")
    return number


@dataclass(frozen=True)
class BatteryConfig:
    """The simulated battery. Flight time is at hover; speed and climb cost more."""

    flight_time_s: float = 1200.0
    speed_coeff: float = 0.15
    climb_coeff: float = 0.5
    climb_ref_mps: float = 1.0
    recharge_s: float = 300.0
    takeoff_min: float = 0.40
    auto_relaunch: bool = False
    reserve_s: float = 120.0
    critical_s: float = 60.0
    route_factor: float = 1.3
    straight_factor: float = 1.5
    warn_margin_s: float = 180.0
    return_slack_s: float = 25.0

    def __post_init__(self) -> None:
        if self.flight_time_s <= 0.0 or self.climb_ref_mps <= 0.0:
            raise ValueError("battery flight_time_s and climb_ref_mps must be > 0")
        for name in (
            "speed_coeff",
            "climb_coeff",
            "recharge_s",
            "reserve_s",
            "critical_s",
            "warn_margin_s",
            "return_slack_s",
        ):
            if getattr(self, name) < 0.0:
                raise ValueError(f"battery.{name} must be >= 0")
        if self.critical_s >= self.reserve_s:
            # Otherwise the drone could land in place with the charge to fly home.
            raise ValueError("battery.critical_s must be below battery.reserve_s")
        if not 0.0 <= self.takeoff_min <= 1.0:
            raise ValueError("battery.takeoff_min is a fraction in [0, 1]")
        if self.route_factor < 1.0 or self.straight_factor < 1.0:
            raise ValueError("battery route and straight-line factors must be >= 1")


@dataclass(frozen=True)
class DroneConfig:
    cruise_mps: float = 3.0
    max_mps: float = 5.0
    height_band_m: tuple[float, float] = (0.8, 2.5)
    takeoff_height_m: float = 1.2
    climb_mps: float = 0.8
    descent_mps: float = 0.4
    takeoff_hold_s: float = 2.0
    # Below this vertical speed, with the setpoint under the drone, it has
    # touched down.
    touchdown_speed_mps: float = 0.05
    home_tolerance_m: float = 1.0
    footprint_radius_m: float = FOOTPRINT_RADIUS_M
    base_height_m: float = 0.125
    # "Explore here" (§3.5): the region explored around the clicked point,
    # +/- half extent horizontally, below and above it vertically.
    explore_half_extent_m: float = 5.0
    explore_below_m: float = 10.0
    explore_above_m: float = 2.0
    # Teleoperation (§5): speed along the heading and yaw rate. Climb and
    # descent use climb_mps and descent_mps.
    teleop_mps: float = 1.0
    teleop_yaw_rate_rps: float = 1.0
    # adapters/ego_link.py: the EGO pin carries lane ego-exec's ordered
    # commands, whose order the legacy goal/cancel topics lack (diag-drone3
    # §1.2). "legacy" is for sessions whose EGO takes goals from a tool
    # on those topics (configs/1drone_subt.yaml, drone_flight_check.py).
    ego_commands: str = "ordered"
    planner: str = "ego"
    # Operator policy after run drone-r5 (diag-drone7): EGO-Planner down
    # (dead, stalled or restarted, adapters/ego_health.py) this long while
    # flying or returning, the drone lands at the nearest safe site, which
    # needs no planner. Back before that, the objective resumes.
    ego_down_land_s: float = 20.0
    # r3–r6 recordings: longest waiting stretch that resumed exploration
    # was 58.15 wall seconds (r4), with up to 59.15 s between active-route
    # samples. 90 gives at least 30 s headroom while bounding r6's retries.
    no_plan_return_s: float = 90.0
    # Three of MGG's 10 s retry windows, after the first refused return.
    no_plan_land_s: float = 30.0
    # Blocked exploration while flying (adapters/drone_blocked.py): hold this
    # long, then retry a fresh plan, this many times before returning home.
    blocked_hold_s: float = 45.0
    blocked_retries: float = 3
    pad_exclusion_enabled: bool = True
    battery: BatteryConfig = field(default_factory=BatteryConfig)

    def __post_init__(self) -> None:
        validate_aerial_free_run(self.footprint_radius_m)
        low, high = self.height_band_m
        if not 0.0 < low < high:
            raise ValueError("drone height_band_m must be 0 < low < high")
        if high - low < MIN_SCOUT_BAND_WIDTH_M - 1e-9:
            raise ValueError(
                "drone height_band_m: insufficient band margin (width < 0.5 m)"
            )
        if not low <= self.takeoff_height_m <= high:
            raise ValueError("drone takeoff_height_m must lie in the height band")
        if self.takeoff_height_m < low + SCOUT_BAND_MARGIN_M - 1e-9:
            # At the band's edge the first scouting route could start out of
            # EGO's band (OCCUPIED_START) and retreat down the climb.
            raise ValueError(
                "drone takeoff_height_m must be at least the band's low + "
                f"{SCOUT_BAND_MARGIN_M} m"
            )
        if self.takeoff_height_m < MIN_TAKEOFF_HEIGHT_M - 1e-9:
            # A return arrives home at take-off height, or up to EGO's
            # arrival tolerance under it: no home site it has to fly to
            # would lie far enough under it (review r2 I2, r3 I2).
            raise ValueError(
                "drone takeoff_height_m must be at least "
                f"{MIN_TAKEOFF_HEIGHT_M:g} m for a return to land at home"
            )
        if self.climb_mps <= 0.0 or self.descent_mps <= 0.0:
            raise ValueError("drone climb and descent speeds must be > 0")
        if self.explore_half_extent_m <= 0.0:
            raise ValueError("drone explore_half_extent_m must be > 0")
        if self.explore_below_m < 0.0 or self.explore_above_m < 0.0:
            raise ValueError("drone explore_below_m and explore_above_m must be >= 0")
        if self.explore_below_m + self.explore_above_m <= 0.0:
            raise ValueError("the drone's explore region needs a height range")
        if self.teleop_mps <= 0.0 or self.teleop_yaw_rate_rps <= 0.0:
            raise ValueError("drone teleop speeds must be > 0")
        if not self.ego_down_land_s > 0.0:
            raise ValueError("drone ego_down_land_s must be > 0")
        if not (
            self.blocked_hold_s > 0.0
            and self.blocked_retries >= 0
            and float(self.blocked_retries).is_integer()
        ):
            raise ValueError(
                "drone blocked_hold_s must be > 0, blocked_retries a count"
            )
        for name in ("no_plan_return_s", "no_plan_land_s"):
            value = getattr(self, name)
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"drone {name} must be finite and > 0")
        if self.planner not in PLANNERS:
            raise ValueError(
                f"drone planner must be one of {PLANNERS}, got {self.planner!r}"
            )
        if self.ego_commands not in EGO_COMMANDS:
            raise ValueError(
                f"drone ego_commands must be one of {EGO_COMMANDS}, "
                f"got {self.ego_commands!r}"
            )

    @property
    def ego_obstacles_inflation_m(self) -> float:
        return ego_obstacles_inflation_m(self.footprint_radius_m)

    @property
    def pass_clearance_m(self) -> float:
        """The adapter's pass-through wall distance (to cell centres)."""
        return adapter_pass_clearance_m(self.footprint_radius_m)

    def landing_s(self, height_m: float) -> float:
        """Time to descend `height_m`, as the descent is flown, and settle."""
        return (
            max(0.0, float(height_m)) / (self.descent_mps * DESCENT_TRACKING)
            + TOUCHDOWN_SETTLE_S
        )

    def landing_away_s(self, move_m: float, height_m: float) -> float:
        """A landing away from home's time (return-persist, review r0 #3):
        braking and settling, the level move over its site at SITE_MOVE_MPS,
        and the descent of `height_m` to the site's ground with the
        touchdown settle."""
        return (
            ARRIVAL_S
            + max(0.0, float(move_m)) / SITE_MOVE_MPS
            + self.landing_s(height_m)
        )

    def return_overhead_s(self, height_m: float) -> float:
        """A return home's time beyond its route: its start, the arrival,
        the move to a site within home_tolerance_m and the landing."""
        return (
            RETURN_START_S
            + ARRIVAL_S
            + self.home_tolerance_m / SITE_MOVE_MPS
            + self.landing_s(height_m)
        )

    @classmethod
    def from_session(
        cls,
        fleet_cfg: Mapping[str, Any] | None,
        flight_spec,
        footprint_radius_m: float,
        base_height_m: float,
    ) -> "DroneConfig":
        block = dict((fleet_cfg or {}).get("drone") or {})
        battery_block = dict(block.pop("battery", None) or {})
        pad_enabled = block.pop("pad_exclusion_enabled", True)
        if not isinstance(pad_enabled, bool):
            raise ValueError("fleet.drone.pad_exclusion_enabled must be true/false")
        numbers = (
            "climb_mps",
            "descent_mps",
            "explore_half_extent_m",
            "explore_below_m",
            "explore_above_m",
            "teleop_mps",
            "ego_down_land_s",
            "no_plan_return_s",
            "no_plan_land_s",
            "blocked_hold_s",
            "blocked_retries",
        )
        allowed = {
            "height_band_m",
            "takeoff_height_m",
            "ego_commands",
            "planner",
            *numbers,
        }
        unknown = set(block) - allowed
        if unknown:
            raise ValueError(f"unknown fleet.drone keys {sorted(unknown)}")
        battery_fields = {f.name: f for f in fields(BatteryConfig)}
        unknown = set(battery_block) - set(battery_fields)
        if unknown:
            raise ValueError(f"unknown fleet.drone.battery keys {sorted(unknown)}")
        battery_values = {}
        for name, value in battery_block.items():
            if name == "auto_relaunch":
                if not isinstance(value, bool):
                    raise ValueError(
                        "fleet.drone.battery.auto_relaunch must be true/false"
                    )
                battery_values[name] = value
            else:
                battery_values[name] = _number(value, f"fleet.drone.battery.{name}")
        band = block.get("height_band_m", flight_spec.height_band_m)
        try:
            band = tuple(_number(v, "fleet.drone.height_band_m") for v in band)
        except TypeError:
            raise ValueError("fleet.drone.height_band_m must be [low, high]") from None
        if len(band) != 2:
            raise ValueError("fleet.drone.height_band_m must be [low, high]")
        extra = {
            name: _number(block[name], f"fleet.drone.{name}")
            for name in numbers
            if name in block
        }
        extra_text = {}
        for name, choices in (("ego_commands", EGO_COMMANDS), ("planner", PLANNERS)):
            if name in block:
                if not isinstance(block[name], str):
                    raise ValueError(
                        f"fleet.drone.{name} must be one of {choices}, "
                        f"got {block[name]!r}"
                    )
                extra_text[name] = block[name]
        return cls(
            pad_exclusion_enabled=pad_enabled,
            cruise_mps=float(flight_spec.cruise_mps),
            max_mps=float(flight_spec.max_mps),
            height_band_m=band,
            takeoff_height_m=_number(
                block.get("takeoff_height_m", flight_spec.takeoff_height_m),
                "fleet.drone.takeoff_height_m",
            ),
            footprint_radius_m=float(footprint_radius_m),
            base_height_m=float(base_height_m),
            battery=BatteryConfig(**battery_values),
            **extra,
            **extra_text,
        )
