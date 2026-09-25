#!/usr/bin/env python3
"""Projection time per scan, with and without the rise rule.

Never runs a simulation. Each scan is a full os1_32 frame (33 x 1024 rays)
ray-marched over a 2.2 m corridor with a cambered floor, a wall base cove on
one side and a 0.25 m bank on the other: a dense worst case for the rule,
with every return within 6 m. For each platform, level and rolled, it prints
the best-of-N time of project_laserscan_proximity_navigation alone and of the
bridge's whole per-scan projection (project_scan, every product demanded),
and the ratios:

  python3 benchmark_nav_proximity.py [repeats]
"""

from __future__ import annotations

import math
import sys
import time

from types import SimpleNamespace

import numpy as np

import test_argos_bridge_banks as scene

bridge = scene.bridge
EVERY_PRODUCT = bridge.ScanDemand(*(True,) * len(bridge.ScanDemand._fields))


def robot(platform, rise):
    spec = bridge.proximity_spec(platform)
    return SimpleNamespace(
        lidar_x=spec["lidar_x"],
        lidar_z=spec["lidar_z"],
        base_height=spec["base_height"],
        prox_min_height=spec["prox_min_height"],
        prox_range_max=spec["prox_range_max"],
        cliff_min_drop=spec["cliff_min_drop"],
        cliff_max_slope=spec["cliff_max_slope"],
        footprint_half_extents=(
            (spec["footprint_half_length"], spec["footprint_half_width"])
            if rise
            else None
        ),
        odom_pose_history={},
        last_scan_raw=None,
        last_scan_products=None,
    )


def per_scan(platform, raw, attitude, rise):
    subject = robot(platform, rise)
    subject.odom_pose_history[0] = attitude
    return lambda: bridge.project_scan(subject, raw, 100.0, 0, EVERY_PRODUCT)


def corridor(x, y):
    camber = 0.1 * y
    wall = np.where(y < -1.1, 3.0, np.where(y < -0.8, (-0.8 - y) * 2.0, 0.0))
    bank = np.clip((y - 0.6) * 0.25 / 0.6, 0.0, 0.25)
    return camber + wall + bank


def best(calls, repeats):
    """Best time of each call, alternated so load noise hits both alike."""
    times = [math.inf] * len(calls)
    for _ in range(repeats):
        for index, call in enumerate(calls):
            start = time.perf_counter()
            call()
            times[index] = min(times[index], time.perf_counter() - start)
    return times


def main(repeats: int) -> None:
    for platform in sorted(scene.ROBOT_PROFILES):
        for roll in (0.0, 12.0):
            cloud = scene.raycast(platform, corridor, roll=roll, columns=1024)
            attitude = scene.pose(roll, 0.0, 30.0)
            old, new = best(
                (
                    lambda: scene.nav_prox(platform, cloud, attitude, rise=False),
                    lambda: scene.nav_prox(platform, cloud, attitude),
                ),
                repeats,
            )
            raw = cloud.tobytes()
            old_scan, new_scan = best(
                (
                    per_scan(platform, raw, attitude, rise=False),
                    per_scan(platform, raw, attitude, rise=True),
                ),
                repeats,
            )
            print(
                f"{platform:10s} roll {roll:4.1f}  {cloud.size:6d} hits  "
                f"nav_prox {old * 1e3:5.3f} -> {new * 1e3:5.3f} ms "
                f"x{new / old:.3f}  "
                f"per scan {old_scan * 1e3:6.3f} -> {new_scan * 1e3:6.3f} ms "
                f"x{new_scan / old_scan:.3f}"
            )


if __name__ == "__main__":
    main(int(sys.argv[1]) if len(sys.argv) > 1 else 200)
