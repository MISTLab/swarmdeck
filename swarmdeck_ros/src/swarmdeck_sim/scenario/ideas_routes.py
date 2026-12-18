"""Offline geometry screening only. Does not invoke or replace SwarmDeck planning."""

from collections import deque
from math import ceil, floor, hypot

from indoor_geometry import plan_furniture, walls

GRID = 0.2
# Bunker circumscribed circle plus half a grid diagonal for discretization.
MARGIN = hypot(1.023, 0.778) / 2 + GRID / 2**0.5


def assess(cfg, *, return_grid=False):
    scene = cfg["map"]["ideas"]
    width, depth = scene["width"], scene["depth"]
    layout = walls(scene["layout"], width, depth, scene.get("version", 3))
    blocked = set()
    for x0, y0, x1, y1 in layout:
        for x in range(ceil((x0 - MARGIN) / GRID), floor((x1 + MARGIN) / GRID) + 1):
            for y in range(ceil((y0 - MARGIN) / GRID), floor((y1 + MARGIN) / GRID) + 1):
                blocked.add((x, y))
    items = []
    if scene["furnished"]:
        for kind, _, args in plan_furniture(scene):
            if kind == "painting":
                continue
            cx, cy = args[:2]
            radius = {"table": 0.8, "chair": 0.4, "plant": 0.45}[kind]
            items.append([cx, cy, radius])
            limit = radius + MARGIN
            for x in range(ceil((cx - limit) / GRID), floor((cx + limit) / GRID) + 1):
                for y in range(
                    ceil((cy - limit) / GRID), floor((cy + limit) / GRID) + 1
                ):
                    if hypot(x * GRID - cx, y * GRID - cy) <= limit:
                        blocked.add((x, y))
    starts = [(p["x"], p["y"]) for p in cfg["map"]["start_poses"].values()]
    cells = [(round(x / GRID), round(y / GRID)) for x, y in starts]

    def flood(sources):
        costs = {c: 0 for c in sources if c not in blocked}
        queue = deque(costs)
        while queue:
            x, y = queue.popleft()
            for q in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)):
                if q in blocked or q in costs:
                    continue
                if abs(q[0] * GRID) >= width / 2 or abs(q[1] * GRID) >= depth / 2:
                    continue
                costs[q] = costs[x, y] + 1
                queue.append(q)
        return costs

    connected = flood(cells[:1])
    if any(c not in connected for c in cells):
        raise ValueError("Spawn isolated by geometry")
    costs = flood(cells)
    if return_grid:
        return costs
    routes = []
    for obj in scene["objects"]:
        x, y = obj["x"], obj["y"]
        # Occupied props are destinations, not barriers. An approach point
        # within one metre is a geometric proxy, not camera visibility.
        near = [
            costs[i, j]
            for i in range(ceil((x - 1) / GRID), floor((x + 1) / GRID) + 1)
            for j in range(ceil((y - 1) / GRID), floor((y + 1) / GRID) + 1)
            if (i, j) in costs and hypot(x - i * GRID, y - j * GRID) <= 1
        ]
        if not near:
            raise ValueError("Target has no clear approach in static grid")
        routes.append(round(min(near) * GRID, 2))
    return dict(
        grid_m=GRID,
        reachable_m2=round(len(costs) * GRID**2, 2),
        approach_m=routes,
        total_m=round(sum(routes), 2),
        walls=layout,
        furniture=items,
        starts=starts,
    )
