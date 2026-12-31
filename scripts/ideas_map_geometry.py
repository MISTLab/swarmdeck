"""Compare planar inter-robot distances at paired local receipt timestamps.

Mapping JSONL has utc (ms at response), rtt (s), and rows keyed by robot.
Use a checksummed recording.json for mission binding. A running events.jsonl
requires --mission and is provisional. Neither stream provides synchronized
sensor capture times. These distances cannot establish absolute alignment.
Each snapshot uses the nearest journal UTC once. The freshness budget
includes the full request RTT, in addition to the reported telemetry age.
All errors are absolute, with nearest-rank p95. Bounds select samples, not
an accuracy criterion.
"""

import argparse
from bisect import bisect_left
from collections import Counter, defaultdict
from itertools import combinations
import json
import math
from pathlib import Path
import sys
from uuid import UUID

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "swarmdeck_ros/src/swarmdeck_sim/scenario"))
from autonomy.live_mapping import compatible_solution_orders, validate_live_mapping
from ideas_review import read_export


def unique(items):
    result = dict(items)
    if len(items) != len(result):
        raise ValueError("duplicate JSON key")
    return result


def records(path):
    with path.open(encoding="utf-8") as stream:
        for line in stream:
            yield json.loads(line, object_pairs_hook=unique)


def number(x):
    if type(x) not in (float, int) or not math.isfinite(x):
        raise ValueError("invalid number")
    return x


def world(events, mission, expected_robots=None):
    samples = {}
    previous = -1
    sim = -1
    names = None
    if expected_robots is not None:
        if type(expected_robots) is not int or not 2 <= expected_robots <= 6:
            raise ValueError("invalid recording robot count")
        names = {f"robot_{i}" for i in range(expected_robots)}
    for seq, event in enumerate(events):
        utc = number(event["utc"])
        if (
            type(event["seq"]) is not int
            or event["seq"] != seq
            or utc < 0
            or utc < previous
        ):
            raise ValueError("invalid event sequence")
        previous = utc
        if event["kind"] != "world_poses":
            continue
        data = event["data"]
        poses = data["poses"]
        if data.get("mission_id", mission) != mission:
            raise ValueError("world mission mismatch")
        if utc in samples or not (number(data["sim_s"]) >= 0 and data["sim_s"] > sim):
            raise ValueError("duplicate or reversed world sample")
        sim = data["sim_s"]
        if names is None:
            names = {f"robot_{i}" for i in range(len(poses))}
        if not 2 <= len(names) <= 6 or set(poses) != names:
            raise ValueError("world fleet mismatch")
        for point in poses.values():
            if not isinstance(point, list) or len(point) != 2:
                raise ValueError("expected planar point")
            for x in point:
                number(x)
        samples[utc] = (poses, sim)
    if not samples:
        raise ValueError("missing world poses")
    return samples, names


def checked_mapping(row, name, mission):
    """Check original JSON types before the protocol coerces them to floats."""
    if row["mission_id"] != mission or row["navigation_frame"] != name + "/odom":
        raise ValueError("mission or navigation frame")
    if not 0 <= number(row["authority_age_s"]) <= number(row["telemetry_age_s"]):
        raise ValueError("inconsistent authority age")
    for axis in ("x", "y", "z", "yaw"):
        number(row["pose"][axis])
    for line in row["T_component_navigation"]:
        for x in line:
            number(x)
    live = validate_live_mapping(row, name)
    if not {"map_epoch", "mapping_graph_revision"} <= live.keys():
        raise ValueError("missing graph revision")
    return live


def positions(rows, mission, previous, max_age, rtt):
    positions = {}
    epoch = {}
    first = None
    for name, row in rows.items():
        live = checked_mapping(row, name, mission)
        if row["online"] is not True or row["telemetry_age_s"] + rtt > max_age:
            raise ValueError("offline or stale")
        point = [live["pose"][axis] for axis in ("x", "y", "z")]
        if first is None:
            first = live
        order = live["solution_order"]
        same_frame = compatible_solution_orders(first["solution_order"], order)
        if live["component_id"] != first["component_id"] or not same_frame:
            raise ValueError("incompatible components")
        # Graph epochs are robot-local. A run ID binds the robot epoch to
        # this mission, while graph epochs can advance independently.
        # The server stamps rows while serializing its response. A new
        # response can repeat the very same producer measurement.
        stamp = number(row["t_wall"])
        revision = (live["map_epoch"], live["mapping_graph_revision"])
        epoch[name] = (live["run_id"], revision, order, stamp)
        if name in previous:
            run, graph, old_order, t = previous[name]
            if t >= stamp:
                raise ValueError("non-increasing server response time")
            if (
                run != live["run_id"]
                or graph > revision
                or not compatible_solution_orders(old_order, order)
                or old_order > order
            ):
                raise ValueError("run, epoch or solution inconsistency")
        transform = live["T_component_navigation"]
        positions[name] = [
            number(sum(a * b for a, b in zip(line, point)) + line[3])
            for line in transform[:2]
        ]
    stamps = [entry[-1] for entry in epoch.values()]
    if min(stamps) < 0 or max(stamps) - min(stamps) > max_age:
        raise ValueError("inconsistent server response times")
    return positions, epoch, first["component_id"]


def metrics(values):
    if not values:
        return None
    return dict(
        n=len(values),
        rmse_m=math.hypot(*values) / math.sqrt(len(values)),
        p95_abs_m=sorted(values)[math.ceil(0.95 * len(values)) - 1],
    )


def analyze(mapping, events, mission, max_age, max_offset, *, expected_robots=None):
    if (
        number(max_age) <= 0
        or number(max_offset) < 0
        or not mission
        or str(UUID(mission)) != mission
    ):
        raise ValueError("invalid bounds or missing mission")
    truth, names = world(events, mission, expected_robots)
    times = list(truth)
    rejected = Counter()
    pairs = defaultdict(list)
    used = set()
    previous = {}
    last = -1
    component = None
    support = []
    for sample in mapping:
        if expected_robots is not None:
            if not isinstance(sample, dict):
                raise ValueError("invalid mapping sample")
            if "rows" in sample or "error" not in sample:
                if (
                    not isinstance(sample.get("rows"), dict)
                    or sample["rows"].keys() != names
                ):
                    raise ValueError("mapping fleet differs from recording")
        try:
            utc = number(sample["utc"])
            if utc < 0 or utc <= last:
                raise ValueError("non-increasing mapping time")
            last = utc
            if "error" in sample:
                raise ValueError("collection error")
            rows = sample["rows"]
            rtt = number(sample["rtt"])
            if rtt < 0 or set(rows) != names:
                raise ValueError("incomplete fleet or invalid RTT")
            points, epoch, group = positions(rows, mission, previous, max_age, rtt)
            if component and group != component:
                raise ValueError("component changed")
            i = bisect_left(times, utc)
            nearest = min(times[max(0, i - 1) : i + 1], key=lambda t: abs(t - utc))
            offset = abs(nearest - utc) / 1000
            if offset > max_offset or nearest in used:
                raise ValueError("unmatched or reused world sample")
            poses, sim = truth[nearest]
            errors = {
                f"{a}/{b}": number(
                    abs(math.dist(points[a], points[b]) - math.dist(poses[a], poses[b]))
                )
                for a, b in combinations(sorted(names), 2)
            }
        except (KeyError, TypeError, IndexError, OverflowError, AttributeError):
            rejected["malformed mapping"] += 1
            continue
        except ValueError as exc:
            rejected[str(exc)] += 1
            continue
        previous = epoch
        component = group
        used.add(nearest)
        support.append((utc, sim, offset))
        for key, value in errors.items():
            pairs[key].append(value)
    return dict(
        mission=mission,
        robots=len(names),
        component=component,
        max_age_including_rtt_s=max_age,
        max_receipt_offset_s=max_offset,
        matched=len(support),
        mapping_samples=len(support) + sum(rejected.values()),
        world_samples=len(times),
        rejected=dict(rejected),
        utc_ms=[support[0][0], support[-1][0]] if support else None,
        sim_s=[support[0][1], support[-1][1]] if support else None,
        max_observed_offset_s=max((s[2] for s in support), default=None),
        max_gap_s=max(
            ((b[0] - a[0]) / 1000 for a, b in zip(support, support[1:])), default=None
        ),
        distance_residuals=metrics([x for values in pairs.values() for x in values]),
        pairs={k: metrics(v) for k, v in pairs.items()},
    )


def main(argv=None):
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("mapping", type=Path)
    cli.add_argument("trial", type=Path)
    cli.add_argument("--mission")
    cli.add_argument("--max-age-s", type=float, required=True)
    cli.add_argument("--max-offset-s", type=float, required=True)
    args = cli.parse_args(argv)
    bound = args.trial.suffix.lower() == ".json"
    mission = args.mission
    expected_robots = None
    try:
        if bound:
            envelope = json.loads(
                args.trial.read_text(encoding="utf-8"), object_pairs_hook=unique
            )
            trial = read_export(envelope)
            # read_export verifies the checksum and event order. Check nested
            # robot keys too, before trusting the parsed recording.
            json.loads(envelope["body"], object_pairs_hook=unique)
            if mission and mission != trial["simulator_mission_id"]:
                raise ValueError("recording mission mismatch")
            mission = trial["simulator_mission_id"]
            expected_robots = trial["robots"]
            if expected_robots is None:
                raise ValueError("missing recording robot count")
            events = trial["events"]
        else:
            events = records(args.trial)
        result = analyze(
            records(args.mapping),
            events,
            mission,
            args.max_age_s,
            args.max_offset_s,
            expected_robots=expected_robots,
        )
        print(json.dumps(dict(recording_bound=bound, **result), allow_nan=False))
        return 0 if result["matched"] else 1
    except (
        OSError,
        KeyError,
        ValueError,
        TypeError,
        OverflowError,
        AttributeError,
    ) as exc:
        cli.error(str(exc))


if __name__ == "__main__":
    sys.exit(main())
