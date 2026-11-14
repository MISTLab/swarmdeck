#!/usr/bin/env python3
"""Render N robot SDFs and spawn them into a running Gazebo world.

Start poses come from the study config, so `static` map merging has known
transforms and `auto` merging has ground truth to be scored against.

    python3 spawn_fleet.py --config ../../../../study/4robot.yaml
"""

from __future__ import annotations

import argparse
from collections.abc import Mapping
import math
import re
import subprocess
import sys
import tempfile
from dataclasses import dataclass, fields, replace
from pathlib import Path
from typing import Any
import yaml

try:
    from swarmdeck_protocol import (
        DEFAULT_SIM_ODOMETRY,
        ODOMETRY_PROFILES,
        OdometrySpec,
        get_odometry_spec,
        resolve_odometry_types,
    )
except ImportError:
    _PROTOCOL = Path(__file__).resolve().parents[5] / "adapters" / "protocol"
    if str(_PROTOCOL) not in sys.path:
        sys.path.insert(0, str(_PROTOCOL))
    from swarmdeck_protocol import (
        DEFAULT_SIM_ODOMETRY,
        ODOMETRY_PROFILES,
        OdometrySpec,
        get_odometry_spec,
        resolve_odometry_types,
    )

odometry_spec = get_odometry_spec
odometry_types = resolve_odometry_types

# The most robots one simulation holds: deploy/simulation_launch.py's
# MAX_SIMULATION_PEERS (one compose peer service each) is the same number,
# and server/tests/test_sim_up.py keeps the two in step.
MAX_FLEET_ROBOTS = 6
COLORS = [
    "0.22 0.74 0.97",  # robot_0
    "0.65 0.55 0.98",
    "0.20 0.83 0.60",
    "0.98 0.57 0.18",
    "0.96 0.45 0.71",
    "0.85 0.85 0.25",
]
# Named hardware robots (and Spot's chassis) keep a stable Gazebo colour.
IDENTITY_COLORS = {
    "spot": "0.79 0.63 0.00",  # yellow
    "botman": "0.00 0.48 1.00",  # blue
    "aslan": "0.88 0.44 0.00",  # orange
}
TYPE_COLORS = {
    "spot": IDENTITY_COLORS["spot"],
}


def color_for(name: str, index: int, profile: str | None = None) -> str:
    """Gazebo body colour: named robots first, then chassis, then list order."""
    stem = re.sub(r"_\d+$", "", name)
    if stem in IDENTITY_COLORS:
        return IDENTITY_COLORS[stem]
    if profile in TYPE_COLORS:
        return TYPE_COLORS[profile]
    return COLORS[index % len(COLORS)]


HERE = Path(__file__).resolve().parent
DESCRIPTION = HERE.parent.parent / "swarmdeck_description" / "urdf"
TEMPLATE = DESCRIPTION / "robot.sdf.jinja"
CHASSIS_DIR = DESCRIPTION / "chassis"

# Height above the floor at which every robot's bumper scan is taken, metres.
#
# One number for the whole fleet, and it has to clear the SHORTEST robot's roof
# from the TALLEST robot's point of view. A Scout Mini is 0.245 m tall overall;
# a Spot's body floats at 0.40-0.60 m. Put the scan at Spot's body height and it
# misses the Scout entirely; put it at 0.05 m and it grazes the floor on a ramp.
# 0.15 m sits inside every platform's collision volume (Spot's via the leg
# envelope in chassis/spot.xml) with margin on both sides.
PROXIMITY_SCAN_HEIGHT = 0.15

# +/- 22.5 deg, the vertical spread of a typical 32-beam scanning lidar.
LIDAR_VFOV_DEFAULT = 0.3927


@dataclass(frozen=True)
class LidarSpec:
    """Mapping-lidar geometry, in the form the SDF template needs.

    Every field is validated on construction, because each of these has a
    failure mode that is silent in Gazebo: the model spawns, the sensor
    publishes, and the map is quietly worse.
    """

    h_samples: int = 1800
    rings: int = 1
    vfov: float = 0.0  # half-angle, radians; 0 for a single horizontal ring
    range_max: float = 30.0
    rate: float = 10.0

    def __post_init__(self) -> None:
        if self.h_samples < 8:
            raise ValueError(f"lidar h_samples must be >= 8, got {self.h_samples}")
        if self.rings < 1:
            raise ValueError(f"lidar rings must be >= 1, got {self.rings}")
        if self.rings > 1 and self.rings % 2 == 0:
            # Gazebo distributes N samples evenly across [min_angle, max_angle]
            # INCLUSIVE, so an even N leaves no ring at elevation 0 — every ring
            # is tilted, and a tilted ring at elevation e vanishes beyond
            # (band half-height / sin e) once a height band slices it. That is
            # what turned the merged map into a hatched wedge; see
            # docs/operations/known-issues.md. Refuse rather than map badly in silence.
            raise ValueError(
                f"lidar rings={self.rings} is even, so no ring sits at elevation 0 "
                f"and any height band truncates the 2D scan at short range. "
                f"Use {self.rings + 1}."
            )
        if self.rings == 1 and self.vfov:
            raise ValueError(
                f"a single-ring lidar is horizontal by definition, but vfov is "
                f"{self.vfov}. Set vfov to 0, or raise rings to an odd value > 1."
            )
        if self.rings > 1 and self.vfov <= 0:
            raise ValueError(f"rings={self.rings} needs a vfov > 0, got {self.vfov}")
        if self.range_max <= 0:
            raise ValueError(f"lidar range_max must be > 0, got {self.range_max}")
        if self.rate <= 0:
            raise ValueError(f"lidar rate must be > 0, got {self.rate}")

    @property
    def h_step_deg(self) -> float:
        """Angular step between adjacent rays.

        This is the number that decides whether distant walls come out
        continuous or dotted: two adjacent returns land `range * radians(step)`
        apart, so against a 5 cm grid cell a 1.003 deg step (the 360-sample
        lidar SwarmDeck shipped) separates them by one cell at 2.9 m and three
        cells at 8.6 m. Real units are 0.1-0.4 deg.

        Divided by N-1, not N, for the same reason the ring count must be odd:
        Gazebo spreads samples across [min_angle, max_angle] INCLUSIVE. On a full
        revolution that makes the first and last ray the same bearing, so 360
        samples buy 359 distinct ones — which is where the 1.003 deg in
        docs/operations/known-issues.md comes from rather than a round 1.000.
        """
        return 360.0 / (self.h_samples - 1)

    def fields(self) -> dict[str, str]:
        vmin, vmax = (-self.vfov, self.vfov) if self.rings > 1 else (0.0, 0.0)
        return {
            "LIDAR_HSAMPLES": str(self.h_samples),
            "LIDAR_RINGS": str(self.rings),
            "LIDAR_VMIN": f"{vmin:.5f}",
            "LIDAR_VMAX": f"{vmax:.5f}",
            "LIDAR_RANGE_MAX": f"{self.range_max:g}",
            "LIDAR_RATE": f"{self.rate:g}",
        }


# Named sensor profiles. The point of the table is that swapping the fleet's
# lidar is a one-line config change rather than an SDF edit, so what gets tuned
# in simulation can be re-pointed at whatever hardware is actually bought.
#
# `vlp16` and `os1_32` are approximations of uniformly spaced spinning units and
# are honest as ring models. A Livox Mid-360 deliberately has NO profile here: it
# scans a non-repetitive rosette, which a fixed ring count does not represent at
# all, and pretending otherwise would make simulated results transfer badly.
LIDAR_PROFILES: dict[str, LidarSpec] = {
    # Exactly what SwarmDeck shipped. Kept as the A/B control for measuring any
    # of the changes below — not as a thing to run.
    "legacy_360": LidarSpec(h_samples=360, rings=1, vfov=0.0, range_max=16.0),
    # 0.2 deg planar scan: same 2D pipeline, walls that stay continuous to the
    # far end of a 24 m building.
    "generic_2d": LidarSpec(h_samples=1800, rings=1, vfov=0.0, range_max=30.0),
    # Generic 32-beam 3D unit, the target for the IMU + 3D lidar stack.
    # 1024 columns rather than the 2D profiles' 1800: this is what a real
    # 32-beam unit does (an OS1-32 is 32x1024 at 10 Hz), and the product is what
    # costs. At 1800 the fleet emits 4 x 594k points/s, which starved
    # ros_gz_bridge badly enough that clouds arrived at 2-3 Hz instead of 10 and
    # lidar odometry could not keep a lock. Raise `rings` before `h_samples` if
    # more fidelity is needed: vertical structure is what ICP registers on.
    "generic_32": LidarSpec(
        h_samples=1024, rings=33, vfov=LIDAR_VFOV_DEFAULT, range_max=30.0
    ),
    "vlp16": LidarSpec(h_samples=1800, rings=17, vfov=0.2618, range_max=100.0),
    "os1_32": LidarSpec(
        h_samples=1024, rings=33, vfov=LIDAR_VFOV_DEFAULT, range_max=100.0
    ),
    # The drone's unit: under the body, a wide vertical field of view so it
    # sees floors and ceilings in shafts and pits, and fewer channels than the
    # ground robots' 33 rings to keep the rendering cost down.
    "drone_45": LidarSpec(
        h_samples=1024, rings=17, vfov=math.radians(45.0), range_max=30.0
    ),
}

DEFAULT_LIDAR_PROFILE = "generic_2d"


@dataclass(frozen=True)
class FlightSpec:
    """An aerial platform's flight envelope (drone scout design, §2 Limits).

    `cruise_mps` is what battery estimates assume and EGO-Planner flies by
    default; `max_mps` is the most it may be allowed. The Jolt drone's own
    position controller clamps its velocity target to `sim_velocity_limit_mps`,
    which therefore has to exceed `max_mps` or the simulator would set the
    speed instead of the planner.
    """

    cruise_mps: float = 3.0
    max_mps: float = 5.0
    max_accel_mps2: float = 3.0
    max_yaw_rate_rps: float = 1.5
    height_band_m: tuple[float, float] = (0.8, 2.5)
    takeoff_height_m: float = 1.2
    sim_velocity_limit_mps: float = 5.5
    sim_max_tilt_rad: float = 0.5

    def __post_init__(self) -> None:
        if not 0.0 < self.cruise_mps <= self.max_mps:
            raise ValueError(
                f"flight cruise {self.cruise_mps} m/s must be in (0, max {self.max_mps}]"
            )
        if self.sim_velocity_limit_mps < self.max_mps:
            raise ValueError("the simulator's velocity limit must reach max_mps")
        if self.max_accel_mps2 <= 0.0 or self.max_yaw_rate_rps <= 0.0:
            raise ValueError("flight acceleration and yaw-rate limits must be > 0")
        low, high = self.height_band_m
        if not 0.0 < low < high:
            raise ValueError(f"height band {self.height_band_m} must be 0 < low < high")
        if not low <= self.takeoff_height_m <= high:
            raise ValueError("takeoff height must lie inside the height band")
        if not 0.0 < self.sim_max_tilt_rad < 1.5:
            raise ValueError("sim_max_tilt_rad must be in (0, 1.5)")


@dataclass(frozen=True)
class RobotSpec:
    """One platform's physical facts, in the form the SDF and Nav2 both need.

    Everything here is a nominal datasheet figure or a mount choice, NOT a
    calibration. On hardware these come from the unit's URDF; the numbers below
    describe the simulated stand-in and nothing more.

    `base_height` is what ties the file together: it is how far base_link floats
    above the floor, set by the drive geometry in the chassis fragment. The
    proximity sensor's z is derived from it so that every robot scans at the
    same absolute height (PROXIMITY_SCAN_HEIGHT) no matter how tall it is —
    which is the only way a tall robot and a short one can see each other.
    """

    chassis: str  # chassis/<name>.xml
    robot_type: str  # reported to the backend at `hello`
    length: float  # metres, for the record and for footprint maths
    width: float
    base_height: float  # base_link height above the floor
    # Wheel/track separation, metres. NOT derivable from `width`: a Scout
    # Mini's wheels sit 0.45 m apart inside a 0.58 m body, and Spot's legs
    # 0.50 m apart inside a 0.50 m one. It is the number that turns a
    # commanded (v, omega) into left/right wheel speeds, so it must equal the
    # TRACK_GAUGE constant in the matching ARGoS entity plugin
    # (argos3/src/plugins/robots/<name>/simulator/<name>_entity.cpp). If the
    # two disagree, every commanded turn rate is scaled wrong and the robot
    # quietly under- or over-steers.
    track_gauge: float
    lidar_x: float  # mapping lidar mount, relative to base_link
    lidar_z: float
    camera_x: float
    camera_z: float
    prox_x: float  # bumper scan, forward of base_link
    # Highest vertical step the platform climbs in the simulator; planners
    # must not exceed it. Bunker and Scout Mini take the default: their native
    # Jolt bodies climb 0.05 m and stop at 0.06 m, at 0.3 and 0.6 m/s (the
    # pose-changing step helper that lifted them over 0.15 m is gone).
    max_step_height: float = 0.05
    # The highest thing on the robot's own back that the mapping lidar has to
    # see OVER, and how far it reaches from base_link. A multi-ring lidar sweeps
    # downwards as well as outwards, so a mount that clears the deck at zero
    # range still buries the lower rings in it further out.
    deck_top: float = 0.0
    deck_half_length: float = 0.0
    prox_range_max: float = 6.0
    prox_samples: int = 181
    prox_fov: float = math.pi  # total horizontal sweep, radians
    # Set for aerial platforms only: they fly instead of driving, get no Nav2
    # and plan in MGG's aerial mode.
    flight: FlightSpec | None = None
    # A platform that carries its own lidar instead of the fleet's.
    lidar_profile: str | None = None
    # Returns nearer than this are the robot's own body and are dropped.
    lidar_min_range: float = 0.0

    @property
    def footprint_radius(self) -> float:
        """Circumscribed radius of the chassis rectangle.

        Nav2 is configured with a circular footprint, so this must circumscribe
        rather than inscribe: an inscribed radius lets a corner of a 1.02 m
        Bunker clip a wall the planner believed was clear.
        """
        return math.hypot(self.length, self.width) / 2.0

    @property
    def prox_z(self) -> float:
        return PROXIMITY_SCAN_HEIGHT - self.base_height

    def min_lidar_z(self, vfov: float) -> float:
        """Lowest mount height at which no ring lands on the robot's own deck.

        Gazebo's `gpu_lidar` raytraces the RENDER scene, so it hits visuals —
        the decks, masts and (on Spot) legs, none of which are collision
        geometry. The steepest downward ring falls `tan(vfov)` per metre of
        range, so it meets deck height at `(lidar_z - deck_top)/tan(vfov)`; the
        mount has to be high enough that this happens beyond the deck's far
        edge.

        Getting this wrong does not look like a sensor fault. The robot simply
        reports a ring of obstacles at its own radius, every direction is
        blocked, and it sits still having "found nowhere to go" — which is what
        a Spot with its lidar 0.17 m too low actually did.
        """
        if not self.deck_top or vfov <= 0.0:
            return 0.0
        reach = self.deck_half_length + abs(self.lidar_x)
        return self.deck_top + math.tan(vfov) * reach

    @property
    def footprint(self) -> str:
        """The chassis rectangle, as Nav2's `footprint` polygon parameter.

        Nav2 accepts either `robot_radius` (a circle) or `footprint` (a polygon),
        and the difference decides whether these robots can plan through a door.
        A circle has to circumscribe, so an AgileX Bunker that is 0.778 m wide
        becomes a 1.285 m disc, and every cell within 0.643 m of a wall is
        lethal. Given the polygon, Nav2 computes an inscribed radius of 0.389 m
        — the actual half-width — and the same door is passable.

        Rectangles rather than the true silhouette on purpose: the inscribed and
        circumscribed radii are what the costmap actually uses, and a rectangle
        gets both right without paying for a polygon collision check per cell.
        """
        half_l, half_w = self.length / 2.0, self.width / 2.0
        corners = (
            (half_l, half_w),
            (half_l, -half_w),
            (-half_l, -half_w),
            (-half_l, half_w),
        )
        return "[" + ",".join(f"[{x:.3f},{y:.3f}]" for x, y in corners) + "]"

    @property
    def spawn_z(self) -> float:
        """Height to create the model at, with clearance to settle rather than
        interpenetrate the floor on the first physics step."""
        return self.base_height + 0.03

    def fields(self) -> dict[str, str]:
        half = self.prox_fov / 2.0
        return {
            "SPAWN_Z": f"{self.base_height:.4f}",
            "LIDAR_X": f"{self.lidar_x:.4f}",
            "LIDAR_Z": f"{self.lidar_z:.4f}",
            "CAM_X": f"{self.camera_x:.4f}",
            "CAM_Z": f"{self.camera_z:.4f}",
            "PROX_X": f"{self.prox_x:.4f}",
            "PROX_Z": f"{self.prox_z:.4f}",
            "PROX_RANGE_MAX": f"{self.prox_range_max:g}",
            "PROX_SAMPLES": str(self.prox_samples),
            "PROX_MIN_ANGLE": f"{-half:.5f}",
            "PROX_MAX_ANGLE": f"{half:.5f}",
        }


# The simulated fleet's platforms. Adding one means adding a chassis fragment
# and a row here; nothing else in the stack needs to know.
#
# base_height is DERIVED from each fragment's drive geometry and must match it:
#   bunker  track wheel centre -0.100, radius 0.100 -> 0.200
#   scout   wheel centre       -0.035, radius 0.0875 -> 0.1225
#   spot    hidden wheel       -0.340, radius 0.160 -> 0.500
# Get it wrong and the robot spawns inside the floor or drops on start.
ROBOT_PROFILES: dict[str, RobotSpec] = {
    # lidar_z on every platform clears min_lidar_z(0.3927) — the steepest ring
    # of the generic_32 profile — with roughly 0.09 m to spare. They were all
    # originally set just below it, which cost a Spot every direction it could
    # have driven in.
    "bunker": RobotSpec(
        chassis="bunker",
        robot_type="agilex_bunker",
        length=1.023,
        width=0.778,
        base_height=0.200,
        track_gauge=0.620,
        lidar_x=-0.150,
        lidar_z=0.520,
        camera_x=0.515,
        camera_z=0.100,
        prox_x=0.530,
        prox_range_max=8.0,
        deck_top=0.180,
        deck_half_length=0.450,
    ),
    "scout_mini": RobotSpec(
        chassis="scout_mini",
        robot_type="agilex_scout_mini",
        length=0.612,
        width=0.580,
        base_height=0.1225,
        track_gauge=0.450,
        lidar_x=-0.080,
        lidar_z=0.330,
        camera_x=0.322,
        camera_z=0.090,
        prox_x=0.320,
        prox_range_max=6.0,
        deck_top=0.121,
        deck_half_length=0.250,
    ),
    "spot": RobotSpec(
        chassis="spot",
        robot_type="boston_dynamics_spot",
        length=1.100,
        width=0.500,
        base_height=0.500,
        track_gauge=0.500,
        lidar_x=-0.180,
        lidar_z=0.470,
        camera_x=0.598,
        camera_z=0.020,
        prox_x=0.580,
        max_step_height=0.30,
        prox_range_max=8.0,
        deck_top=0.120,
        deck_half_length=0.450,
    ),
    # The IRIDIA drone of the ARGoS fork under Jolt. base_link is the body
    # centre (the Jolt body is a 0.25 m cylinder standing on the origin
    # anchor), so base_height is half its height; the lidar hangs under the
    # body. Its wide vertical sweep sees the rotors, hence lidar_min_range.
    # A drone has no wheels, no Nav2 and no step to climb.
    "drone": RobotSpec(
        chassis="drone",
        robot_type="iridia_drone",
        length=0.500,
        width=0.500,
        base_height=0.125,
        track_gauge=0.0,
        lidar_x=0.0,
        lidar_z=-0.080,
        camera_x=0.150,
        camera_z=0.000,
        prox_x=0.250,
        max_step_height=0.0,
        deck_top=0.125,
        deck_half_length=0.250,
        flight=FlightSpec(),
        lidar_profile="drone_45",
        lidar_min_range=0.45,
    ),
}

# Platforms that drive: Gazebo chassis fragments, Nav2 and ground MGG exist
# for these only.
GROUND_PROFILES: dict[str, RobotSpec] = {
    name: spec for name, spec in ROBOT_PROFILES.items() if spec.flight is None
}

# Lidar profiles a platform carries as its own (RobotSpec.lidar_profile). They
# are not fleet lidars: drone_45's +/-45 degree sweep would land on a ground
# robot's own deck.
PLATFORM_LIDAR_PROFILES = frozenset(
    spec.lidar_profile for spec in ROBOT_PROFILES.values() if spec.lidar_profile
)

DEFAULT_ROBOT_PROFILE = "scout_mini"

# The three sections a chassis fragment is split into, in file order.
CHASSIS_SECTIONS = ("CHASSIS", "LINKS", "DRIVE")


def robot_spec(name: str) -> RobotSpec:
    if name not in ROBOT_PROFILES:
        raise ValueError(
            f"unknown robot profile {name!r}; available: {sorted(ROBOT_PROFILES)}"
        )
    return ROBOT_PROFILES[name]


def is_aerial(platform: str) -> bool:
    return robot_spec(platform).flight is not None


def robot_lidar_spec(
    fleet_cfg: Mapping[str, Any] | None, robot: RobotSpec
) -> LidarSpec:
    """The lidar `robot` carries: its platform's own profile when it names one,
    otherwise the fleet's `fleet.lidar`."""
    if robot.lidar_profile is None:
        return lidar_spec(fleet_cfg)
    if robot.lidar_profile not in LIDAR_PROFILES:
        raise ValueError(f"unknown platform lidar profile {robot.lidar_profile!r}")
    return LIDAR_PROFILES[robot.lidar_profile]


# How far MGG keeps a simulated robot's route from a peer robot's centre: its
# peer body disc (peer_body_radius_m; 0.6 m is MGG's own default in
# planner_node.h) plus half the largest side of the robot's planning box,
# RobotParams.size plus RobotParams.size_extension (0.05 m in MGG's
# bistro.yaml). deploy/mgg/fleet.launch.py sets both on every simulated
# planner, and the adapter's peer separation monitor derives its stopping gap
# from the same clearance (adapters/peer_separation.py), so a route MGG admits
# past a standing peer is not stopped again while it is driven.
MGG_PEER_BODY_RADIUS_M = 0.6
MGG_SIZE_EXTENSION_M = 0.05


def mgg_peer_clearance_m(spec: RobotSpec) -> float:
    """MGG's clearance between this platform's route and a peer's centre."""
    return MGG_PEER_BODY_RADIUS_M + 0.5 * (
        max(spec.length, spec.width) + MGG_SIZE_EXTENSION_M
    )


def mgg_planning_half_diagonal_m(spec: RobotSpec) -> float:
    """Half the diagonal of MGG's planning box for this platform (its
    chassis plus MGG_SIZE_EXTENSION_M): its horizontal reach from base_link."""
    return (
        math.hypot(
            spec.length + MGG_SIZE_EXTENSION_M, spec.width + MGG_SIZE_EXTENSION_M
        )
        / 2.0
    )


def body_top_above_base_m(spec: RobotSpec) -> float:
    """The platform's highest point above base_link: its mapping lidar or its
    deck, whichever is higher (autonomy/peer_mask.py's top_height)."""
    return max(spec.deck_top, spec.lidar_z)


def robot_types(
    fleet_cfg: Mapping[str, Any] | None, count: int, prefix: str
) -> list[str]:
    """Resolve which platform each robot is.

    ```yaml
    fleet:
      robot_type: scout_mini        # fleet-wide default
      robot_types:                  # per-robot override, by id
        robot_0: bunker
        robot_3: spot
    ```

    A mixed fleet is the point — the real deployment is two Bunkers, a Scout
    Mini and a Spot, and a merged map built from robots with different lidar
    heights and footprints is a different problem than one built from four
    identical ones.
    """
    fleet_cfg = fleet_cfg or {}
    default = fleet_cfg.get("robot_type", DEFAULT_ROBOT_PROFILE)
    per_robot = fleet_cfg.get("robot_types") or {}
    unknown = set(per_robot) - {f"{prefix}{i}" for i in range(count)}
    if unknown:
        raise ValueError(
            f"fleet.robot_types names robots that are not in this fleet: "
            f"{sorted(unknown)}"
        )
    return [per_robot.get(f"{prefix}{i}", default) for i in range(count)]


def chassis_sections(name: str) -> dict[str, str]:
    """Split a chassis fragment on its @SECTION markers."""
    path = CHASSIS_DIR / f"{name}.xml"
    if not path.exists():
        raise FileNotFoundError(f"no chassis fragment for {name!r}: {path}")
    text = path.read_text()
    out: dict[str, str] = {}
    for section in CHASSIS_SECTIONS:
        marker = f"<!-- @{section} -->"
        if marker not in text:
            raise ValueError(f"{path.name} is missing the {marker} marker")
        body = text.split(marker, 1)[1]
        for other in CHASSIS_SECTIONS:
            body = body.split(f"<!-- @{other} -->", 1)[0]
        out[section] = body.rstrip()
    return out


_INT_FIELDS = {"h_samples", "rings"}
_SPEC_FIELDS = {f.name for f in fields(LidarSpec)}


def lidar_spec(
    fleet_cfg: Mapping[str, Any] | None, rings_override: int | None = None
) -> LidarSpec:
    """Resolve `fleet.lidar` — a profile name plus per-field overrides.

    ```yaml
    fleet:
      lidar:
        profile: generic_32     # see LIDAR_PROFILES
        h_samples: 2048         # any field may be overridden individually
    ```

    `fleet.lidar_rings` is the pre-profile spelling and still works: it sets the
    ring count on top of whichever profile is in force.
    """
    fleet_cfg = fleet_cfg or {}
    # A bare lidar block is a caller error, not a fleet that has no lidar, and
    # the two are otherwise indistinguishable here: `lidar` is missing either
    # way, so the mis-shaped call falls through to DEFAULT_LIDAR_PROFILE. That
    # default is planar, and a planar spec is not a harmless approximation
    # downstream: adapter_sim reads `rings == 1` as "instantaneous scan, no
    # motion skew possible" and disables its turn-rate gate on the strength of
    # it. One wrong argument shape therefore turns off a safety check, silently,
    # somewhere else entirely. Refuse instead.
    if "lidar" not in fleet_cfg and (
        {"profile", "h_samples", "rings", "vfov", "range_max"} & set(fleet_cfg)
    ):
        raise ValueError(
            "lidar_spec() takes the fleet config, not the lidar block itself: "
            f"got keys {sorted(fleet_cfg)}. Pass {{'lidar': {{...}}}}."
        )
    block = dict(fleet_cfg.get("lidar") or {})
    name = block.pop("profile", DEFAULT_LIDAR_PROFILE)
    if name not in LIDAR_PROFILES:
        raise ValueError(
            f"unknown lidar profile {name!r}; available: {sorted(LIDAR_PROFILES)}"
        )
    if name in PLATFORM_LIDAR_PROFILES:
        raise ValueError(
            f"lidar profile {name!r} belongs to a platform and cannot be the "
            "fleet lidar"
        )
    spec = LIDAR_PROFILES[name]

    legacy_rings = fleet_cfg.get("lidar_rings")
    if legacy_rings is not None and "rings" not in block:
        block["rings"] = legacy_rings
    if rings_override is not None:
        block["rings"] = rings_override

    unknown = set(block) - _SPEC_FIELDS
    if unknown:
        raise ValueError(
            f"unknown fleet.lidar keys {sorted(unknown)}; expected "
            f"'profile' or any of {sorted(_SPEC_FIELDS)}"
        )
    block = {
        key: (int(value) if key in _INT_FIELDS else float(value))
        for key, value in block.items()
    }

    # Ring count and vfov are not independent, and LidarSpec (correctly) refuses
    # the two contradictory combinations. Rather than make every config restate
    # both, fill in the one that was not asked for.
    rings = block.get("rings", spec.rings)
    if "vfov" not in block:
        if rings == 1:
            block["vfov"] = 0.0
        elif not spec.vfov:
            # Raising a planar profile to several rings — the `lidar_rings: 9`
            # spelling does exactly this — has to pick a spread from somewhere.
            block["vfov"] = LIDAR_VFOV_DEFAULT
    return replace(spec, **block)


def render(
    name: str,
    color: str,
    spec: LidarSpec | None = None,
    robot: RobotSpec | None = None,
) -> str:
    """Assemble one robot's SDF from the shared shell plus its chassis fragment."""
    robot = robot or robot_spec(DEFAULT_ROBOT_PROFILE)
    sections = chassis_sections(robot.chassis)
    sdf = TEMPLATE.read_text()
    sdf = sdf.replace("{{CHASSIS}}", sections["CHASSIS"])
    sdf = sdf.replace("{{EXTRA_LINKS}}", sections["LINKS"])
    sdf = sdf.replace("{{DRIVE_PLUGIN}}", sections["DRIVE"])
    for key, value in {**robot.fields(), **(spec or LidarSpec()).fields()}.items():
        sdf = sdf.replace("{{" + key + "}}", value)
    # NAME and COLOR last: the chassis fragments use them too, and they are only
    # in the document after the sections above have been spliced in.
    sdf = sdf.replace("{{NAME}}", name).replace("{{COLOR}}", color)

    leftover = sorted(set(re.findall(r"\{\{([A-Z_]+)\}\}", sdf)))
    if leftover:
        # An unreplaced placeholder is not a cosmetic problem: Gazebo will
        # refuse the SDF, or worse parse `{{LIDAR_Z}}` as 0 and mount the
        # mapping lidar inside the chassis.
        raise ValueError(f"{name}: unfilled SDF placeholders {leftover}")
    return sdf


def yaw_quaternion(yaw: float) -> tuple[float, float]:
    """Return the normalized planar quaternion components (z, w)."""
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def spawn(
    world: str, name: str, sdf: str, x: float, y: float, yaw: float, z: float
) -> bool:
    """Create the model in a running world.

    `z` is per platform and must be supplied. EntityFactory's pose REPLACES the
    model's own `<pose>`, so the SPAWN_Z baked into the SDF does not apply here
    — a single hardcoded height buries a Spot's hidden drive wheels below the
    floor while leaving a Scout Mini hanging in the air.
    """
    with tempfile.NamedTemporaryFile("w", suffix=".sdf", delete=False) as fh:
        fh.write(sdf)
        path = fh.name
    qz, qw = yaw_quaternion(yaw)
    cmd = [
        "gz",
        "service",
        "-s",
        f"/world/{world}/create",
        "--reqtype",
        "gz.msgs.EntityFactory",
        "--reptype",
        "gz.msgs.Boolean",
        "--timeout",
        "5000",
        "--req",
        f'sdf_filename: "{path}", name: "{name}", '
        f"pose: {{position: {{x: {x}, y: {y}, z: {z}}}, "
        f"orientation: {{z: {qz:.9f}, w: {qw:.9f}}}}}",
    ]
    r = subprocess.run(cmd, capture_output=True, text=True)
    ok = "true" in r.stdout.lower()
    print(
        f"[spawn] {name} at ({x}, {y}) -> {'ok' if ok else 'FAILED: ' + r.stderr.strip()}"
    )
    return ok


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", required=True)
    ap.add_argument(
        "--robots",
        type=int,
        default=None,
        help="override the fleet count from the study config",
    )
    ap.add_argument("--world", default="swarmdeck_indoor")
    ap.add_argument(
        "--dry-run", action="store_true", help="render SDFs without spawning"
    )
    ap.add_argument("--outdir", default=None, help="write rendered SDFs here")
    ap.add_argument(
        "--lidar-rings",
        type=int,
        default=None,
        help="override the ring count from the config; 1 is 2D-only, "
        "odd values > 1 also publish a usable 3D cloud",
    )
    args = ap.parse_args()

    cfg = yaml.safe_load(Path(args.config).read_text())
    fleet_cfg = cfg.get("fleet", {})
    configured_count = int(fleet_cfg.get("robot_count", 4))
    count = (
        configured_count
        if args.robots is None
        else max(1, min(args.robots, MAX_FLEET_ROBOTS))
    )
    prefix = fleet_cfg.get("robot_prefix", "robot_")
    starts = cfg.get("map", {}).get("start_poses", {})
    spec = lidar_spec(fleet_cfg, args.lidar_rings)
    print(
        f"[spawn] lidar {spec.h_samples} samples/rev ({spec.h_step_deg:.3f} deg), "
        f"{spec.rings} ring(s), {spec.range_max:g} m, {spec.rate:g} Hz"
    )
    types = robot_types(fleet_cfg, min(count, MAX_FLEET_ROBOTS), prefix)

    ok = True
    for i in range(min(count, MAX_FLEET_ROBOTS)):
        name = f"{prefix}{i}"
        robot = robot_spec(types[i])
        pose = starts.get(name, {"x": i * 3.0, "y": 0.0, "yaw": 0.0})
        sdf = render(name, color_for(name, i, types[i]), spec, robot)
        print(
            f"[spawn] {name}: {types[i]} "
            f"({robot.length:.2f}x{robot.width:.2f} m, r={robot.footprint_radius:.2f} m, "
            f"lidar z={robot.lidar_z:.3f})"
        )

        if args.outdir:
            out = Path(args.outdir) / f"{name}.sdf"
            out.parent.mkdir(parents=True, exist_ok=True)
            out.write_text(sdf)
            print(f"[render] {out}")

        if not args.dry_run:
            ok &= spawn(
                args.world,
                name,
                sdf,
                pose["x"],
                pose["y"],
                pose.get("yaw", 0.0),
                z=robot.spawn_z,
            )

    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
