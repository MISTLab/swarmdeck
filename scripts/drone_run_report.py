#!/usr/bin/env python3
"""Record a live drone scout run and judge it against the success criteria.

Drone scout design §1: on the SubT simulation with 4 ground robots + 1 drone,
the drone explores ahead of the ground robots and its map merges with
theirs; it returns home and lands automatically with at least the reserve
left, recharges and relaunches; no collisions.

The judge reads robot_state records, one JSON object per line with the
recording time `t`. Given a `tools/sim_trial.py run --scenario subt_drone`
run directory, it judges `robot_states.jsonl` inside the trial's simulated
window only (start.json's `sim_s` through its deadline; later records, taken
while the maps settle, are reported under `after_window`) and measures
"ahead" on the world-frame ground truth of `trajectory.csv`. Given a JSONL
file (`record` below, from the dashboard socket for a stack brought up by
hand), it judges every record, on the dashboard's poses.

"Ahead" (same time, the operator's ruling on diag-drone4 §5 D6): at some
time t while the drone flies, its farthest horizontal distance by t from the
mean of every robot's starting position (the drone's included) exceeds
every ground robot's farthest by t by more than AHEAD_MARGIN_M. A whole-run
maximum compared a battery-limited sortie with the ground robots' whole
drive; the whole-run maxima are still reported. "Merged": at one sample the drone and a
ground robot in the same adopted map component (`live_mapping`), with the
merged-view assembler's rule met by that component's publishers (every one
holding an accepted solution, all from one optimizer);
`peer_slam.by_peer` registrations are reported as `registered_with` only.

    # judge a sim_trial run
    python3 scripts/drone_run_report.py judge sessions/sim-trials/drone-3mps \
        --drone robot_4 --ground robot_0 robot_1 robot_2 robot_3
    # or record 20 min from the dashboard server, launching the drone
    # first, and judge the recording
    python3 scripts/drone_run_report.py record --url ws://localhost:8080/ws \
        --out sessions/drone-run.jsonl --duration 1200 --drone robot_4
    python3 scripts/drone_run_report.py judge sessions/drone-run.jsonl

Tracking error at 3 and 5 m/s and EGO's rates are measured by
swarmdeck_sim/nodes/drone_flight_check.py (docs/operations/drone-scout.md).
"""

from __future__ import annotations

import argparse
import asyncio
import bisect
import csv
import json
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from adapters.drone_config import (
    FOOTPRINT_RADIUS_M,
    adapter_pass_clearance_m,
)  # noqa: E402

# The drone's one clearance budget (adapters/drone_config.py, lane
# drone-door): coming nearer a seen wall's cells is flagged.
WALL_CELL_BUDGET_M = adapter_pass_clearance_m(FOOTPRINT_RADIUS_M)
# "Ahead": the drone's farthest distance from the fleet's reference by some
# time while it flies must exceed every ground robot's by then by more than
# this. Its start behind the fleet
# alone puts it farther from the reference (0.5 m more in the SubT hangar).
AHEAD_MARGIN_M = 5.0
# A ground robot never farther than this from its own start in the window
# never left its start area (diag-drone4 §0: the Spot, 0.64 m). Flagged.
START_AREA_M = 3.0
# Lane drone-smooth: the drone counts as stopped below this speed (EGO's
# settled speed, adapters/ego_route.EGO_SETTLED_MPS); samples further apart
# than STOP_SAMPLE_GAP_S are a gap in the recording, not a stop.
STOPPED_MPS = 0.2
STOP_SAMPLE_GAP_S = 5.0
EXPLORING_STATUSES = ("exploring", "waiting", "starting")
# The adapter's cumulative route counters, reported as gained over the run.
ROUTE_COUNTERS = (
    "settling_s",
    "clearance_refusals",
    "failed_sites",
    "arrival_d2",
    "arrival_0_5m",
    "arrival_stopped_short",
    "intermediate",
    "ego_resends",
    "ego_handshake_resends",
    "ego_session_resends",
    "ego_restarts",
    "scouting_exclusion_publications",
    "lookahead_requests",
    "continuations",
    "continuations_refused",
    "continuations_same_target",
)
# Checks of the run that cannot be made; reported, never failed.
SKIPPED = {
    "fleet_award": (
        "N/A (blocked): MGG's fleet auction is off (SWARMDECK_MGG_FLEET=0) "
        "until SwarmDeck stops leasing MGG exploration targets, so no fleet "
        "award can list or omit the drone"
    ),
}


def load_records(path) -> list[dict]:
    return [
        json.loads(line) for line in Path(path).read_text().splitlines() if line.strip()
    ]


def load_trajectory(path) -> list[tuple[float, str, float, float]]:
    """``(sim_s, robot, x, y)`` world-frame ground truth from a trial's
    ``trajectory.csv`` (tools/sim_trial_recorder.py); unreadable rows are
    skipped."""
    rows = []
    with Path(path).open(newline="") as stream:
        for row in csv.DictReader(stream):
            try:
                sample = (
                    float(row["sim_s"]),
                    row["robot"],
                    float(row["x"]),
                    float(row["y"]),
                )
            except (KeyError, TypeError, ValueError):
                continue
            if all(math.isfinite(v) for v in (sample[0], sample[2], sample[3])):
                rows.append(sample)
    return rows


def in_window(sim_s, window) -> bool:
    if window is None:
        return True
    if not isinstance(sim_s, (int, float)) or not math.isfinite(sim_s):
        return False
    return window[0] <= sim_s <= window[1]


def _of(records, robot_id):
    return [r for r in records if r.get("robot_id") == robot_id]


def _xy(record):
    pose = record.get("pose") or {}
    try:
        x, y = float(pose["x"]), float(pose["y"])
    except (KeyError, TypeError, ValueError):
        return None
    return (x, y) if math.isfinite(x) and math.isfinite(y) else None


def positions(records, robot_id, trajectory=None) -> list[tuple[float, float]]:
    """The robot's horizontal positions in time order: world-frame ground
    truth when there is a trajectory, otherwise the dashboard's poses."""
    if trajectory is not None:
        return [(x, y) for _s, robot, x, y in trajectory if robot == robot_id]
    return [xy for xy in map(_xy, _of(records, robot_id)) if xy is not None]


def fleet_reference(records, robots, trajectory=None) -> tuple[float, float] | None:
    """The mean of every robot's first position, the drone's included: one
    point every robot's progress is measured from."""
    starts = [
        track[0]
        for track in (positions(records, r, trajectory) for r in robots)
        if track
    ]
    if not starts:
        return None
    return (
        sum(x for x, _y in starts) / len(starts),
        sum(y for _x, y in starts) / len(starts),
    )


def farthest_from(records, robot_id, reference, trajectory=None) -> float:
    """The robot's farthest horizontal distance from `reference`."""
    if reference is None:
        return 0.0
    return max(
        (
            math.hypot(x - reference[0], y - reference[1])
            for x, y in positions(records, robot_id, trajectory)
        ),
        default=0.0,
    )


def _time(record):
    """A record's time: simulated seconds in a trial (`sim_s`), otherwise
    the recording's `t`."""
    sim_s = record.get("sim_s")
    return sim_s if isinstance(sim_s, (int, float)) else record.get("t")


def timed_positions(records, robot_id, trajectory=None):
    """``(time, x, y)`` of the robot: ground truth on the simulated clock
    when there is a trajectory, otherwise the dashboard's poses."""
    if trajectory is not None:
        return [(s, x, y) for s, robot, x, y in trajectory if robot == robot_id]
    out = []
    for record in _of(records, robot_id):
        xy, time_s = _xy(record), _time(record)
        if xy is not None and isinstance(time_s, (int, float)):
            out.append((time_s, *xy))
    return out


def flying_at(records, robot_id):
    """``flying(time)``: whether the drone was off the ground then, from
    its robot_state records (the last flight state at or before that time
    not `landed`). Without any flight state, every time counts."""
    changes = sorted(
        (_time(r), r["flight"].get("state") != "landed")
        for r in _of(records, robot_id)
        if isinstance(r.get("flight"), dict) and isinstance(_time(r), (int, float))
    )
    if not changes:
        return lambda _time_s: True
    times = [time_s for time_s, _airborne in changes]

    def flying(time_s):
        index = bisect.bisect_right(times, time_s) - 1
        return index >= 0 and changes[index][1]

    return flying


def same_time_lead(records, drone, ground, reference, trajectory=None) -> dict:
    """The drone's largest lead at one time while it flies: its farthest
    distance from `reference` by then minus every ground robot's farthest
    by then (running maxima), and when, with the two distances."""
    best = {"lead_m": None, "at_s": None, "drone_m": None, "ground_m": None}
    if reference is None:
        return best
    samples = sorted(
        (time_s, robot, math.hypot(x - reference[0], y - reference[1]))
        for robot in (drone, *ground)
        for time_s, x, y in timed_positions(records, robot, trajectory)
    )
    flying = flying_at(records, drone)
    drone_far = ground_far = 0.0
    index = 0
    while index < len(samples):
        time_s = samples[index][0]
        drone_seen = False
        while index < len(samples) and samples[index][0] == time_s:
            _t, robot, distance = samples[index]
            if robot == drone:
                drone_far, drone_seen = max(drone_far, distance), True
            else:
                ground_far = max(ground_far, distance)
            index += 1
        if not drone_seen or not flying(time_s):
            continue
        lead = drone_far - ground_far
        if best["lead_m"] is None or lead > best["lead_m"]:
            best = {
                "lead_m": lead,
                "at_s": time_s,
                "drone_m": drone_far,
                "ground_m": ground_far,
            }
    return best


def _states(records, robot_id):
    return [
        (r["t"], r["flight"])
        for r in _of(records, robot_id)
        if isinstance(r.get("flight"), dict)
    ]


def landings(records, robot_id) -> list[dict]:
    """Each touchdown (-> landed), whether it followed a low-battery return,
    and the flight time left at it."""
    out = []
    previous = None
    returning = False
    for t, flight in _states(records, robot_id):
        codes = {a.get("code") for a in flight.get("alerts") or []}
        if flight["state"] == "returning" or "low_battery_return" in codes:
            returning = True
        if flight["state"] == "landed" and previous not in (None, "landed"):
            out.append(
                {"t": t, "automatic": returning, "remaining_s": flight["remaining_s"]}
            )
            returning = False
        previous = flight["state"]
    return out


# Why a landing away from home (the supervisor's `landing_away`) was made.
LANDED_AWAY_BATTERY = "the battery no longer covered the return"
LANDED_AWAY_EGO_DOWN = "the trajectory planner was down"
LANDED_AWAY_NO_PLAN = "no plan and return refused"
# Full charge as recorded (battery_pct, rounded to 0.1 %). A battery that
# rises to it on the ground after a landing has been recharged: with
# `recharge_s` 0 the swap is instant and no countdown is ever recorded
# (review r0 M1), from any charge below full (r1 M3).
FULL_PCT = 99.95


def _swapped(flight, before_pct) -> bool:
    """A battery risen to full on the ground after landing lower."""
    pct = flight.get("battery_pct")
    return (
        isinstance(pct, (int, float))
        and isinstance(before_pct, (int, float))
        and pct >= FULL_PCT
        and pct > before_pct
    )


def _recharged(flight, before_pct) -> bool:
    """Evidence of a recharge in a landed record: a countdown, or a swap."""
    return flight.get("recharge_remaining_s") is not None or _swapped(
        flight, before_pct
    )


def _landing_away_reason(flight) -> str:
    """Why the supervisor's `landing_away` was made: its message says so
    (flight_supervisor: "Trajectory planner down ..." or "Battery no longer
    covers the return ..."), whatever else is raised with it (review r2 #2:
    a battery landing within an outage's grace). Only a message naming
    neither (older records) falls back to whether `ego_down` was raised."""
    alerts = flight.get("alerts") or []
    message = next(
        (a.get("message") or "" for a in alerts if a.get("code") == "landing_away"),
        "",
    ).lower()
    if "no plan" in message or message == "no route and no site: vertical descent":
        return LANDED_AWAY_NO_PLAN
    if "trajectory planner down" in message:
        return LANDED_AWAY_EGO_DOWN
    if "battery no longer covers" in message:
        return LANDED_AWAY_BATTERY
    if any(a.get("code") == "ego_down" for a in alerts):
        return LANDED_AWAY_EGO_DOWN
    return LANDED_AWAY_BATTERY


def relaunched_after_recharge(records, robot_id) -> bool:
    """A take-off after a recharge (a countdown, or an instant swap).
    taking_off lasts at least the climb and the 2 s hold (3.5 s to 1.2 m),
    which a 1 Hz recording sees."""
    recharging = False
    airborne_pct = None
    for _t, flight in _states(records, robot_id):
        if flight["state"] != "landed":
            airborne_pct = flight.get("battery_pct", airborne_pct)
        if flight["state"] == "landed" and (
            (flight.get("recharge_remaining_s") or 0) > 0
            or _swapped(flight, airborne_pct)
        ):
            recharging = True
        if recharging and flight["state"] == "taking_off":
            return True
    return False


def exploring_stops(records, robot_id) -> dict:
    """The stop-and-go between scouting routes (lane drone-smooth): the
    time the drone, flying and exploring at both ends of a sample interval,
    moved slower than STOPPED_MPS (3D, from its recorded poses), and each
    stretch of it (a stop). Measure it per run: with the next route handed
    over before arrival, stops are left at the real ends of exploration
    only. Recorded poses are sampled at the recording's rate, so a stop
    shorter than a sample interval may be missed or rounded up."""
    samples = []
    for record in _of(records, robot_id):
        pose, time_s = record.get("pose") or {}, _time(record)
        flight = record.get("flight")
        try:
            xyz = tuple(float(pose[k]) for k in ("x", "y", "z"))
        except (KeyError, TypeError, ValueError):
            continue
        if not isinstance(time_s, (int, float)) or not all(map(math.isfinite, xyz)):
            continue
        exploring = (
            isinstance(flight, dict)
            and flight.get("state") == "flying"
            and record.get("exploration_status") in EXPLORING_STATUSES
        )
        samples.append((float(time_s), xyz, exploring))
    samples.sort(key=lambda sample: sample[0])
    exploring_s = 0.0
    stops, current = [], 0.0
    for (t0, a, e0), (t1, b, e1) in zip(samples, samples[1:]):
        dt = t1 - t0
        slow = False
        if e0 and e1 and 0.0 < dt <= STOP_SAMPLE_GAP_S:
            exploring_s += dt
            slow = math.dist(a, b) / dt < STOPPED_MPS
        if slow:
            current += dt
        elif current > 0.0:
            stops.append(current)
            current = 0.0
    if current > 0.0:
        stops.append(current)
    ordered = sorted(stops)
    return {
        "exploring_s": round(exploring_s, 3),
        "below_0_2_mps_s": round(sum(stops), 3),
        "stops": len(stops),
        "median_stop_s": (
            None
            if not stops
            else round(
                (ordered[(len(ordered) - 1) // 2] + ordered[len(ordered) // 2]) / 2,
                3,
            )
        ),
        "longest_stop_s": round(ordered[-1], 3) if stops else None,
    }


def no_plan_periods(records, robot_id) -> list[dict]:
    """Airborne pathless scouting, including PCI's active-but-waiting state.

    New recordings carry the supervisor's no_plan_s; old ones (r3–r6) use
    exploration/nav status. Durations use the recording clock as well as
    sim time: watchdog deadlines are monotonic, not simulated seconds.
    Escalations require an explicit no-plan return alert or landing reason;
    a later battery return/emergency is not credited to this watchdog.
    """
    periods = []
    since = pending = last = None
    for record in _of(records, robot_id):
        flight = record.get("flight")
        if not isinstance(flight, dict):
            continue
        last = record
        state = flight.get("state")
        codes = {a.get("code") for a in flight.get("alerts") or []}
        pathless = (
            state == "flying"
            and "ego_down" not in codes
            and (
                flight.get("no_plan_s") is not None
                if "no_plan_s" in flight
                else record.get("exploration_status")
                in ("starting", "waiting", "blocked")
                and record.get("nav_status") != "active"
            )
        )
        if pathless and since is None:
            since = record
            pending = None
        if not pathless and since is not None:
            pending = {
                **_blocked_stretch(since, record),
                "recording_duration_s": round(record["t"] - since["t"], 1),
                "escalations": [],
            }
            periods.append(pending)
            since = None
        if pending is not None:
            if (
                state == "returning"
                and codes & {"no_plan", "blocked_return"}
                and "return" not in pending["escalations"]
            ):
                pending["escalations"].append("return")
            no_plan_landing = (
                "landing_away" in codes
                and _landing_away_reason(flight) == LANDED_AWAY_NO_PLAN
            )
            if no_plan_landing and "landing_away" not in pending["escalations"]:
                pending["escalations"].append("landing_away")
            if state in ("flying", "landed", "taking_off"):
                pending = None
    if since is not None:
        periods.append(
            {
                **_blocked_stretch(since, last),
                "recording_duration_s": round(last["t"] - since["t"], 1),
                "escalations": [],
            }
        )
    return periods


def drone_flags(records, robot_id) -> dict:
    """What failed silently in run drone-3mps (diag-drone3 fix 9), flagged:
    exploration `blocked` while the drone hovered (`flying`), each stretch
    with its length; and each touchdown after which no recharge started
    (no `recharge_remaining_s` while it stayed landed), with the
    `no_recharge` alert if raised and whether the supervisor landed away
    from home because the battery no longer covered the return
    (`landing_away`, return-persist), for the battery or because the
    trajectory planner was down; each period EGO-Planner was down while the
    drone was airborne (the supervisor's `ego_down` alert, lane ego-health),
    with its length and how it ended; and the occupied starts and seconds
    short of EGO goals the adapter counted (diag-drone4 §5 G3). Reported,
    never failed: the criteria already fail the run these lead to."""
    no_plan = no_plan_periods(records, robot_id)
    blocked, landed, ego_down = [], [], []
    since = previous = stretch = airborne_pct = ego_since = None
    landing_away = False
    for record in _of(records, robot_id):
        flight = record.get("flight")
        if not isinstance(flight, dict):
            continue
        state = flight.get("state")
        codes = {a.get("code") for a in flight.get("alerts") or []}
        hovering_blocked = (
            state == "flying" and record.get("exploration_status") == "blocked"
        )
        if hovering_blocked and since is None:
            since = record
        elif not hovering_blocked and since is not None:
            blocked.append(_blocked_stretch(since, record))
            since = None
        if "ego_down" in codes and ego_since is None:
            ego_since = record
        elif "ego_down" not in codes and ego_since is not None:
            ego_down.append(
                {
                    **_blocked_stretch(ego_since, record),
                    "ended": "landed" if state == "landed" else "recovered",
                }
            )
            ego_since = None
        if state == "landed" and previous not in (None, "landed"):
            stretch = {
                "record": record,
                "recharged": False,
                "alert": None,
                "landed_away": landing_away,
            }
            landed.append(stretch)
        if state == "landed" and stretch is not None:
            if _recharged(flight, airborne_pct):
                stretch["recharged"] = True
            if "no_recharge" in codes:
                stretch["alert"] = "no_recharge"
        elif state != "landed":
            stretch = None
            airborne_pct = flight.get("battery_pct", airborne_pct)
        if state in ("flying", "taking_off"):
            landing_away = False
        elif "landing_away" in codes and not landing_away:
            # Its reason as it began (review r1 #5): EGO back during the
            # landing clears `ego_down`, not the landing's cause.
            landing_away = _landing_away_reason(flight)
        previous = state
        last = record
    if since is not None:
        blocked.append(_blocked_stretch(since, last))
    if ego_since is not None:
        ego_down.append({**_blocked_stretch(ego_since, last), "ended": None})
    unrecharged = [
        {
            "t": item["record"].get("t"),
            "sim_s": item["record"].get("sim_s"),
            "alert": item["alert"],
            "landed_away": bool(item["landed_away"]),
            "why": item["landed_away"] or None,
        }
        for item in landed
        if not item["recharged"]
    ]
    flags = [
        f"blocked while airborne for {item['duration_s']:.0f} s "
        f"(from sim {item['sim_s']} s)"
        for item in blocked
    ] + [
        f"landed with no recharge (sim {item['sim_s']} s"
        + (f"; landed away: {item['why']}" if item["why"] else "")
        + (f"; {item['alert']}" if item["alert"] else "")
        + ")"
        for item in unrecharged
    ]
    flags.extend(
        f"no plan while airborne for {item['recording_duration_s']:.0f} recording s "
        f"(from sim {item['sim_s']} s; escalations: {item['escalations']})"
        for item in no_plan
        if item["recording_duration_s"] >= 90
    )
    if ego_down:
        flags.append(
            f"EGO-Planner down {len(ego_down)} time(s) while airborne: "
            + ", ".join(
                f"{item['duration_s']:.0f} s from sim {item['sim_s']} s "
                f"({item['ended'] or 'until the end'})"
                for item in ego_down
            )
        )
    route_counters = {
        key: counter_gain(records, robot_id, key) for key in ROUTE_COUNTERS
    }
    occupied = counter_gain(records, robot_id, "occupied_starts")
    short = counter_gain(records, robot_id, "short_of_goal_s")
    nearest = min_wall_clearance(records, robot_id)
    if wall_cells_flag(nearest):
        flags.append(wall_cells_flag(nearest))
    if occupied:
        flags.append(f"{occupied:.0f} occupied start(s)")
    if short is not None and short >= 1.0:
        flags.append(f"{short:.0f} s hovering short of EGO goals")
    return {
        "blocked_airborne": blocked,
        "no_plan": no_plan,
        "no_plan_periods": len(no_plan),
        "no_plan_returns": sum("return" in p["escalations"] for p in no_plan),
        "no_plan_landings": sum("landing_away" in p["escalations"] for p in no_plan),
        "landed_without_recharge": unrecharged,
        **route_counters,
        "occupied_starts": occupied,
        "short_of_goal_s": None if short is None else round(short, 1),
        "min_wall_clearance_m": nearest,
        "ego_down": ego_down,
        "flags": flags,
    }


def min_wall_clearance(records, robot_id):
    """The nearest the drone came, airborne, to the centres of the wall
    cells its lidar had seen (the adapter's `min_wall_clearance_m`, lane
    drone-door): the tracking margin left at the reduced pass-through
    clearance. None when never recorded."""
    values = [
        r["flight"]["min_wall_clearance_m"]
        for r in _of(records, robot_id)
        if isinstance(r.get("flight"), dict)
        and isinstance(r["flight"].get("min_wall_clearance_m"), (int, float))
    ]
    return round(min(values), 3) if values else None


def wall_cells_flag(nearest) -> str | None:
    """The flag for `min_wall_clearance` under the footprint budget. It is
    the believed pose to remembered cell centres, not the truth: a trial on
    the simulator reports the ground truth instead (tools/drone_clearance.py)."""
    if nearest is None or nearest >= WALL_CELL_BUDGET_M:
        return None
    return (
        f"came within {nearest:.2f} m of a seen wall's cells (the footprint "
        f"budget is {WALL_CELL_BUDGET_M:.2f} m)"
    )


def counter_gain(records, robot_id, key):
    """What a cumulative flight counter of the adapter (diag-drone4 §5 G3:
    `occupied_starts`, `short_of_goal_s`) gained over the records, a fall
    being an adapter restart counted from 0; None when never recorded."""
    values = [
        r["flight"][key]
        for r in _of(records, robot_id)
        if isinstance(r.get("flight"), dict)
        and isinstance(r["flight"].get(key), (int, float))
    ]
    if not values:
        return None
    gain = 0
    for before, after in zip(values, values[1:]):
        gain += after - before if after >= before else after
    return gain


def stayed_at_start(records, ground, trajectory=None) -> list[dict]:
    """The ground robots never farther than START_AREA_M from their own
    first position: stuck from the start (diag-drone4 §0)."""
    out = []
    for robot in ground:
        track = positions(records, robot, trajectory)
        if not track:
            continue
        x0, y0 = track[0]
        farthest = max(math.hypot(x - x0, y - y0) for x, y in track)
        if farthest < START_AREA_M:
            out.append({"robot": robot, "farthest_m": round(farthest, 2)})
    return out


def _blocked_stretch(since, until) -> dict:
    """Its length in simulated seconds when both records carry `sim_s`
    (the trial's clock), else in recording time."""
    key = (
        "sim_s"
        if isinstance(since.get("sim_s"), (int, float))
        and isinstance(until.get("sim_s"), (int, float))
        else "t"
    )
    return {
        "t": since.get("t"),
        "sim_s": since.get("sim_s"),
        "duration_s": round(until[key] - since[key], 1),
    }


def collision_alerts(records, robot_id) -> int:
    count = 0
    active = False
    for _t, flight in _states(records, robot_id):
        now = any(a.get("code") == "collision" for a in flight.get("alerts") or [])
        count += int(now and not active)
        active = now
    return count


def accepted_solution_order(value) -> tuple[int, int] | None:
    """A publisher's accepted Swarm-SLAM solution ``(clock, optimizer)``, or
    None before any (absent, or the pre-solution sentinel ``[0, -1]``).
    As replica_components.solution_order in the server."""
    if value is None or value == [0, -1]:
        return None
    if not isinstance(value, list) or len(value) != 2:
        raise ValueError("Invalid accepted solution order")
    if any(type(item) is not int or item < 0 for item in value):
        raise ValueError("Invalid accepted solution order")
    return (value[0], value[1])


def common_accepted_solution(orders) -> bool:
    """Whether the merged-view assembler would assemble one component from
    publishers holding these solution orders (each the publisher's raw
    ``solution_order``, None when it carries none). The rule of
    ComponentCatalogue._resolve (swarmdeck_server/api/replica_components.py):
    with several publishers every one must hold an accepted solution, and
    all from one optimizer; their clocks may differ. Replicated so the judge
    runs on a host without the server package;
    tests/deployment/test_drone_run_report.py pins the two together.

    A publisher whose order is malformed is a source error to the assembler:
    it takes no part in the component, and neither does it here."""
    parsed = []
    for order in orders:
        try:
            parsed.append(accepted_solution_order(order))
        except ValueError:
            continue
    if len(parsed) > 1 and None in parsed:
        return False
    if len(parsed) > 1 and len({order[1] for order in parsed}) != 1:
        return False
    return True


def _well_formed(order) -> bool:
    try:
        accepted_solution_order(order)
    except ValueError:
        return False
    return True


def _authority(record):
    """``(component_id, solution_order)`` of the robot's live mapping
    authority, or None without one."""
    live = record.get("live_mapping")
    if not isinstance(live, dict):
        return None
    component = live.get("component_id")
    if not isinstance(component, str) or not component:
        return None
    return component, live.get("solution_order")


def merged_with(records, robot_id, others) -> set[str]:
    """The robots in `others` in one merged map with `robot_id` at one
    sample: in the same component as it and the merged-view assembler's
    rule met by every robot publishing that component then
    (common_accepted_solution). Each robot's live mapping authority names
    the component and solution of the newest map product it adopted
    (product-gated, see swarmdeck_peer/cslam_bridge.py); a sample is the
    records of one time `t`, each robot as last recorded."""
    authority: dict = {}
    merged = set()
    by_time: dict = {}
    for r in records:
        by_time.setdefault(r.get("t"), []).append(r)
    for _t, sample in by_time.items():
        for r in sample:
            authority[r.get("robot_id")] = _authority(r)
        ours = authority.get(robot_id)
        if ours is None:
            continue
        group = {
            robot: value[1]
            for robot, value in authority.items()
            if value is not None and value[0] == ours[0] and _well_formed(value[1])
        }
        if robot_id not in group:
            continue
        members = {o for o in others if o in group}
        if members and common_accepted_solution(list(group.values())):
            merged |= members
    return merged


def _registration_peers(records, robot_id) -> set[str]:
    peers = set()
    for r in _of(records, robot_id):
        by_peer = (r.get("peer_slam") or {}).get("by_peer") or {}
        peers |= {peer for peer, count in by_peer.items() if count}
    return peers


def registered_with(records, robot_id, others=()) -> set[str]:
    """Robots with a registered closure to `robot_id`, as either side counts
    it (peer_slam.by_peer). A diagnostic only: the count rises at frontend
    registration, before the optimizer and product adoption."""
    peers = _registration_peers(records, robot_id)
    peers |= {o for o in others if robot_id in _registration_peers(records, o)}
    return peers


def run_report(records, drone, ground, reserve_s, window=None, trajectory=None) -> dict:
    """The criteria over the records (and ground truth) inside `window`,
    ``(first, last)`` simulated seconds, or over all of them without one."""
    judged = [r for r in records if in_window(r.get("sim_s"), window)]
    track = (
        None
        if trajectory is None
        else [row for row in trajectory if in_window(row[0], window)]
    )
    reference = fleet_reference(judged, [*ground, drone], track)
    ground_far = max(
        (farthest_from(judged, g, reference, track) for g in ground), default=0.0
    )
    automatic = [landing for landing in landings(judged, drone) if landing["automatic"]]
    lead = same_time_lead(judged, drone, ground, reference, track)
    result = {
        "window_sim_s": None if window is None else list(window),
        "position_source": "dashboard" if track is None else "ground_truth",
        "reference": None if reference is None else list(reference),
        "ahead_metric": "same_time",
        "ahead_margin_m": AHEAD_MARGIN_M,
        "drone_lead_m": lead["lead_m"],
        "drone_lead_at_s": lead["at_s"],
        "drone_farthest_at_lead_m": lead["drone_m"],
        "ground_farthest_at_lead_m": lead["ground_m"],
        "drone_farthest_m": farthest_from(judged, drone, reference, track),
        "ground_farthest_m": ground_far,
        "merged_with": sorted(merged_with(judged, drone, ground)),
        "registered_with": sorted(registered_with(judged, drone, ground) & set(ground)),
        "automatic_landings": automatic,
        "reserve_s": reserve_s,
        "relaunched": relaunched_after_recharge(judged, drone),
        "collisions": collision_alerts(judged, drone),
        "skipped": dict(SKIPPED),
    }
    flagged = drone_flags(judged, drone)
    result["blocked_airborne"] = flagged["blocked_airborne"]
    result["landed_without_recharge"] = flagged["landed_without_recharge"]
    result["occupied_starts"] = flagged["occupied_starts"]
    result["short_of_goal_s"] = flagged["short_of_goal_s"]
    result["min_wall_clearance_m"] = flagged["min_wall_clearance_m"]
    result["ego_down"] = flagged["ego_down"]
    for key in ROUTE_COUNTERS:
        result[key] = flagged[key]
    result["exploring_stops"] = exploring_stops(judged, drone)
    result["stayed_at_start"] = stayed_at_start(judged, ground, track)
    result["flags"] = flagged["flags"] + [
        f"{item['robot']} never left its start area ({item['farthest_m']:.1f} m "
        f"from its start at most)"
        for item in result["stayed_at_start"]
    ]
    if window is not None:
        result["after_window"] = {
            "records": sum(
                1
                for r in records
                if isinstance(r.get("sim_s"), (int, float)) and r["sim_s"] > window[1]
            ),
            "relaunched": relaunched_after_recharge(records, drone),
        }
    return result


def report_failures(report) -> list[str]:
    failures = []
    lead = report.get("drone_lead_m")
    if lead is None or not lead > AHEAD_MARGIN_M:
        failures.append("the drone did not explore ahead of the ground robots")
    if not report["merged_with"]:
        failures.append("the drone's map did not merge with a ground robot's")
    landed = report["automatic_landings"]
    if not landed:
        failures.append("no automatic return and landing")
    elif any(landing["remaining_s"] < report["reserve_s"] for landing in landed):
        failures.append("an automatic landing used the reserve")
    if not report["relaunched"]:
        failures.append("no relaunch after recharging")
    if report["collisions"]:
        failures.append(f"{report['collisions']} collision(s)")
    return failures


def load_run(path):
    """``(records, window, trajectory)`` from a sim_trial run directory
    (robot_states.jsonl; the window from start.json's sim_s through its
    deadline; trajectory.csv if present), or the records of one JSONL file
    with neither."""
    path = Path(path)
    if not path.is_dir():
        return load_records(path), None, None
    start = json.loads((path / "start.json").read_text())
    first = float(start["sim_s"])
    window = (first, first + float(start["parameters"]["minutes"]) * 60.0)
    trajectory_path = path / "trajectory.csv"
    trajectory = load_trajectory(trajectory_path) if trajectory_path.exists() else None
    return load_records(path / "robot_states.jsonl"), window, trajectory


def wall_refusal_evidence(run, robot_id):
    """Summarize the optional on-refusal archive without bloating state polls."""
    path = Path(run) / "obstacle_cells.jsonl"
    if not path.is_file():
        return None
    events = [
        event for event in load_records(path) if event.get("robot_id") == robot_id
    ]
    distances = [
        cell["distance_m"]
        for event in events
        for cell in event.get("offenders", [])
        if isinstance(cell.get("distance_m"), (int, float))
    ]
    stats_path = Path(run) / "obstacle_cells_stats.json"
    stats = json.loads(stats_path.read_text()) if stats_path.exists() else {}
    return dict(
        events=len(events),
        reasons=sorted({e.get("reason", "unknown") for e in events}),
        min_offender_distance_m=min(distances) if distances else None,
        archive_dropped=stats.get("dropped", 0),
        malformed=stats.get("malformed", 0),
    )


async def record(url, path, duration_s, drone) -> None:
    """Record every robot_state; launch the drone and start it exploring."""
    import websockets

    out = Path(path)
    out.parent.mkdir(parents=True, exist_ok=True)
    start = time.monotonic()
    launched = exploring = False
    async with websockets.connect(url, max_size=None) as ws:
        with out.open("w") as sink:
            while time.monotonic() - start < duration_s:
                try:
                    raw = await asyncio.wait_for(ws.recv(), timeout=1.0)
                except asyncio.TimeoutError:
                    continue
                msg = json.loads(raw)
                robots = (
                    msg.get("robots", [])
                    if msg.get("type") == "fleet_change"
                    else [msg]
                )
                for robot in robots:
                    if robot.get("type", "robot_state") != "robot_state":
                        continue
                    t = round(time.monotonic() - start, 2)
                    sink.write(json.dumps({"t": t, **robot}) + "\n")
                    if robot.get("robot_id") != drone:
                        continue
                    flight = robot.get("flight") or {}
                    if not launched and flight.get("state") == "landed":
                        await ws.send(
                            json.dumps(
                                {
                                    "type": "flight_command",
                                    "robot_id": drone,
                                    "action": "takeoff",
                                }
                            )
                        )
                        launched = True
                    if launched and not exploring and flight.get("state") == "flying":
                        await ws.send(
                            json.dumps({"type": "start_explore", "robot_id": drone})
                        )
                        exploring = True


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="command", required=True)
    rec = sub.add_parser("record")
    rec.add_argument("--url", default="ws://localhost:8080/ws")
    rec.add_argument("--out", required=True)
    rec.add_argument("--duration", type=float, default=1200.0)
    rec.add_argument("--drone", default="robot_4")
    judge = sub.add_parser("judge")
    judge.add_argument("path")
    judge.add_argument("--drone", default="robot_4")
    judge.add_argument(
        "--ground", nargs="+", default=["robot_0", "robot_1", "robot_2", "robot_3"]
    )
    judge.add_argument("--reserve-s", type=float, default=120.0)
    args = ap.parse_args(argv)
    if args.command == "record":
        asyncio.run(record(args.url, args.out, args.duration, args.drone))
        return 0
    path = Path(args.path)
    if path.is_dir() and not (path / "start.json").exists():
        failure = "trial did not start"
        outcome_path = path / "outcome.json"
        if outcome_path.exists():
            error = json.loads(outcome_path.read_text()).get("error")
            if error:
                failure += f": {error}"
        print(json.dumps({"failures": [failure]}, indent=2))
        return 2
    records, window, trajectory = load_run(path)
    result = run_report(
        records, args.drone, args.ground, args.reserve_s, window, trajectory
    )
    if path.is_dir():
        result["wall_refusal_evidence"] = wall_refusal_evidence(path, args.drone)
    result["failures"] = report_failures(result)
    print(json.dumps(result, indent=2))
    return 2 if result["failures"] else 0


if __name__ == "__main__":
    sys.exit(main())
