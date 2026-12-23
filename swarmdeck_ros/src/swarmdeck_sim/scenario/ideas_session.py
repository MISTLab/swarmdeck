"""Build one isolated SwarmDeck ARGoS trial. Run from the repository root."""

import argparse
import json
import sys
import random
from itertools import combinations
from math import dist, isfinite, atan2
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT / "adapters" / "protocol"))

import indoor_geometry as geo
from ideas_routes import assess, GRID, ROBOT_RADIUS
from make_argos_session import generate_argos_xml
from make_argos_world import PROPS, build_indoor_world, generate_props, target_classes


def clear(points, layout, starts, fixtures):
    for x, y, _ in points:
        if any(
            a - 0.75 <= x <= c + 0.75 and b - 0.75 <= y <= d + 0.75
            for a, b, c, d in layout
        ):
            return False
        if any(dist((x, y), p[:2]) < 1.4 for _, _, p in fixtures):
            return False
        if any(dist((x, y), p[:2]) < 1.5 for p in starts):
            return False
    return True


def coordinate(pair, width, depth):
    if (
        not isinstance(pair, list)
        or len(pair) != 2
        or not all(type(v) is int or (type(v) is float and isfinite(v)) for v in pair)
    ):
        raise ValueError("Provide two finite coordinates in metres")
    if abs(pair[0]) > width / 2 or abs(pair[1]) > depth / 2:
        raise ValueError("Position outside the map")
    # ARGoS writes metre coordinates to four decimals. Check the rendered point.
    return [round(v, 4) for v in pair]


def generated_starts(cfg, seed, robots, *, grouped):
    # Draw from the same connected, footprint-cleared grid as the preview.
    grid = assess(cfg, return_grid=True, from_first=grouped)
    if grouped:
        # Shortest walk from the first indoor preset avoids grouping across a wall.
        cells = sorted(grid, key=grid.__getitem__)
    else:
        cells = list(grid)
        random.Random(seed).shuffle(cells)
    points = []
    for i, j in cells:
        xy = round(i * GRID, 3), round(j * GRID, 3)
        if all(dist(xy, other[:2]) >= 2 * ROBOT_RADIUS for other in points):
            x, y = xy
            points.append((x, y, atan2(-y, -x)))
            if len(points) == robots:
                return points
    raise ValueError("No clear robot start positions")


def plan(
    index,
    robots=4,
    width=24,
    depth=24,
    seed=20260801,
    *,
    furnished=True,
    count=10,
    model="mixed",
    positions=None,
    spawn="preset",
    moves=None,
):
    """Generate the exact configuration and static preview without creating a trial."""
    if not all(type(v) is int for v in (index, robots, seed)):
        raise ValueError("Layout, robot count and seed must be integers")
    if any(type(v) not in (int, float) for v in (width, depth)):
        raise ValueError("Invalid dimensions")
    if spawn not in ("preset", "seeded", "grouped"):
        raise ValueError("Invalid robot placement")
    if type(furnished) is not bool or type(count) is not int or not 0 <= count <= 10:
        raise ValueError("Invalid furniture or target count")
    if not isinstance(model, str) or (model != "mixed" and model not in PROPS):
        raise ValueError("Unknown target model")
    layout = geo.walls(index, width, depth)
    if robots not in range(1, 7):
        raise ValueError("expected 1..6 robots")
    cfg = yaml.safe_load((ROOT / "configs/4robot.yaml").read_text())
    cfg["fleet"]["robot_count"] = robots
    cfg["name"] = f"ideas-{index}-{robots}"
    locations = geo.PLAN_STARTS[index - 1]
    starts = [(x, y, atan2(-y, -x)) for x, y in locations[:robots]]

    def set_starts():
        cfg["map"]["start_poses"] = {
            f"robot_{i}": dict(x=x, y=y, yaw=yaw)
            for i, (x, y, yaw) in enumerate(starts)
        }

    set_starts()
    scene = dict(
        layout=index,
        name=geo.PLAN_NAMES[index - 1],
        width=width,
        depth=depth,
        version=5,
        furnished=furnished,
        objects=[],
        fixtures=[],
    )
    cfg["map"]["ideas"] = scene
    if furnished:
        furnish(cfg, layout, locations)
    fixtures = geo.plan_furniture(scene)
    if spawn != "preset":
        starts = generated_starts(cfg, seed, robots, grouped=spawn == "grouped")
        set_starts()
    if positions is not None:
        if not isinstance(positions, list) or len(positions) != count:
            raise ValueError("Provide one coordinate pair per target")
        points = [(*coordinate(pair, width, depth), 0.0) for pair in positions]
        candidate = seed
    else:
        candidate, points = seed, seeded(cfg, seed, count, layout, starts, fixtures)
    # Apply individual edits last. Unedited seeded targets retain position and yaw.
    if moves is not None:
        if not isinstance(moves, dict) or not set(moves) <= {
            *(f"robot_{i}" for i in range(robots)),
            *(f"target_{i}" for i in range(count)),
        }:
            raise ValueError("Select an existing robot or target")
        for name, pair in moves.items():
            x, y = coordinate(pair, width, depth)
            i = int(name.split("_")[1])
            if name.startswith("robot_"):
                starts[i] = (x, y, atan2(-y, -x))
            else:
                points[i] = (x, y, points[i][2])
        set_starts()
    if any(abs(x) > width / 2 - 1 or abs(y) > depth / 2 - 1 for x, y, _ in points):
        raise ValueError("Target outside interior")
    if any(dist(a[:2], b[:2]) < 2.45 for a, b in combinations(points, 2)):
        raise ValueError("Targets too close")
    if not clear(points, layout, starts, fixtures):
        raise ValueError("Target too close to wall, furniture or spawn")
    names = target_classes(count) if model == "mixed" else [model] * count
    objects = [
        dict(model=name, x=x, y=y, yaw=yaw) for name, (x, y, yaw) in zip(names, points)
    ]
    cfg["seed"] = candidate
    scene["objects"] = objects
    return cfg, assess(cfg)


def write_plan(out, cfg, report):
    """Publish the generated plan with its matching ARGoS world and collision mesh."""
    scene = cfg["map"]["ideas"]
    out.mkdir(parents=True, exist_ok=False)
    (out / "routes.json").write_text(json.dumps(report))
    config = out / "session.yaml"
    config.write_text(yaml.safe_dump(cfg))
    for floor, name in [(True, "indoor"), (False, "indoor_collision")]:
        mesh = build_indoor_world(
            floor=floor,
            layout=report["walls"],
            width=scene["width"],
            depth=scene["depth"],
            furnished=scene["furnished"],
            fixtures=geo.plan_furniture(scene),
        )
        mesh.export_gltf(out / (name + ".gltf"))
    generate_props(out / "props")
    xml = generate_argos_xml(config)
    (out / "session.argos").write_text(xml)
    return cfg


def build(out, *args, **kwargs):
    return write_plan(out, *plan(*args, **kwargs))


def furnish(cfg, layout, locations):
    # Static furniture per floor plan. Keep it away from all six spawn sites.
    scene = cfg["map"]["ideas"]
    rng = random.Random(scene["layout"] * 701)
    choices = [
        (x, y)
        for x in range(-10, 11)
        for y in range(-10, 11)
        if all(dist((x, y), p) > 2.4 for p in locations)
        and not any(
            a - 1.5 <= x <= c + 1.5 and b - 1.5 <= y <= e + 1.5 for a, b, c, e in layout
        )
    ]
    rng.shuffle(choices)
    for kind in ("table", "table", "table", "plant", "plant", "plant"):
        while choices:
            x, y = choices.pop()
            if any(dist((x, y), item["args"][:2]) < 3.6 for item in scene["fixtures"]):
                continue
            group = [dict(kind=kind, args=[x, y])]
            if kind == "table":
                group.extend(
                    [
                        dict(kind="chair", args=[x, y - 1.05, 1.57]),
                        dict(kind="chair", args=[x, y + 1.05, -1.57]),
                    ]
                )
            scene["fixtures"].extend(group)
            try:
                costs = assess(cfg, return_grid=True)
                if all(
                    (round(a / GRID), round(b / GRID)) in costs for a, b in locations
                ):
                    break
            except ValueError:
                pass
            del scene["fixtures"][-len(group) :]
        else:
            raise ValueError("No connected furniture placement")


def seeded(cfg, seed, count, layout, starts, fixtures):
    if count == 0:
        return []
    rng = random.Random(seed)
    costs = assess(cfg, return_grid=True)
    candidates = [
        (round(x * GRID, 3), round(y * GRID, 3), n)
        for (x, y), n in costs.items()
        if x % 2 == y % 2 == 0
        and abs(x * GRID) <= cfg["map"]["ideas"]["width"] / 2 - 1
        and abs(y * GRID) <= cfg["map"]["ideas"]["depth"] / 2 - 1
        and clear(
            [(round(x * GRID, 3), round(y * GRID, 3), 0)], layout, starts, fixtures
        )
    ]
    rng.shuffle(candidates)
    points = []
    for goal in (8, 5, 10, 7, 4, 9, 6, 11, 5, 8)[:count]:
        available = [
            (x, y, n)
            for x, y, n in candidates
            if all(dist((x, y), p[:2]) >= 2.45 for p in points)
        ]
        if not available:
            raise ValueError("No reachable placement for target")
        x, y, _ = min(available, key=lambda q: abs(q[2] * GRID - goal))
        points.append((x, y, rng.uniform(-3.14159, 3.14159)))
    return points


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument("--layout", type=int, required=True)
    parser.add_argument("--robots", type=int, default=4)
    parser.add_argument("--width", type=float, default=24)
    parser.add_argument("--depth", type=float, default=24)
    parser.add_argument("--seed", type=int, default=20260801)
    parser.add_argument(
        "--spawn", choices=["preset", "seeded", "grouped"], default="preset"
    )
    args = parser.parse_args()
    build(
        args.out,
        args.layout,
        args.robots,
        args.width,
        args.depth,
        args.seed,
        spawn=args.spawn,
    )
