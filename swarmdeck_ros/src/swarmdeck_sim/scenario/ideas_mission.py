"""Experimenter-only ground truth scoring. No camera, planner or participant input."""

import math
from copy import deepcopy


def _number(n):
    return type(n) in (float, int) and math.isfinite(n)


def _cents(c):
    if type(c) is not int or not 0 <= c <= 2**53 // 16 - 1:
        raise ValueError("Use nonnegative integer cents")


class Mission:
    def __init__(self, settings, cfg):
        scene = cfg["map"]["ideas"]
        self.locations = [(o["x"], o["y"]) for o in scene["objects"]]
        self.robots = [f"robot_{i}" for i in range(cfg["fleet"]["robot_count"])]
        if not isinstance(settings, dict) or set(settings) != {
            "packages",
            "radius_m",
            "robot_values_cents",
            "exit_zone",
        }:
            raise ValueError("Incomplete mission settings")
        radius = settings["radius_m"]
        if not _number(radius) or radius <= 0:
            raise ValueError("Enter a positive proximity distance")
        pkgs = settings["packages"]
        costs = settings["robot_values_cents"]
        if not isinstance(pkgs, list) or len(pkgs) != len(self.locations):
            raise ValueError("Specify each package")
        if not isinstance(costs, list) or len(costs) != len(self.robots):
            raise ValueError("Specify each robot value")
        for item in pkgs:
            if (
                not isinstance(item, dict)
                or set(item) != {"decoy", "value_cents"}
                or type(item["decoy"]) is not bool
            ):
                raise ValueError("Specify package type and value")
            _cents(item["value_cents"])
            if item["decoy"] and item["value_cents"]:
                raise ValueError("A decoy cannot earn money")
        for amount in costs:
            _cents(amount)
        zone = settings["exit_zone"]
        if zone is not None:
            if (
                not isinstance(zone, list)
                or len(zone) != 4
                or not all(map(_number, zone))
            ):
                raise ValueError("Specify the exit rectangle")
            if not (zone[0] < zone[2] and zone[1] < zone[3]):
                raise ValueError("Empty exit zone")
        self.settings = deepcopy(settings)
        self.visited = {}
        self.poses = {}
        self.last_stamp = None
        self.complete = False
        self.interrupted = False

    def observe(self, stamp, poses):
        """One coherent simulator step. Repeated steps never count twice."""
        if (
            not _number(stamp)
            or stamp < 0
            or not isinstance(poses, dict)
            or not poses
            or not set(poses) <= set(self.robots)
        ):
            raise ValueError("Invalid simulation step")
        if any(
            not isinstance(p, (tuple, list)) or len(p) != 2 or not all(map(_number, p))
            for p in poses.values()
        ):
            raise ValueError("Missing or invalid world position")
        if self.last_stamp is not None:
            if stamp < self.last_stamp:
                raise ValueError("Simulator clock went backwards")
            if stamp == self.last_stamp:
                return []
        self.last_stamp = stamp
        self.poses = {r: tuple(p) for r, p in poses.items()}
        events = []
        for i, (x, y) in enumerate(self.locations):
            if i in self.visited:
                continue
            distance, robot = min(
                (math.hypot(x - p[0], y - p[1]), r) for r, p in self.poses.items()
            )
            if distance > self.settings["radius_m"]:
                continue
            item = self.settings["packages"][i]
            result = dict(
                index=i, robot=robot, distance_m=distance, sim_s=stamp, **item
            )
            self.visited[i] = result
            events.append(result.copy())
        return events

    def summary(self, deadline=False):
        zone = self.settings["exit_zone"]
        exited = []
        if zone:
            x0, y0, x1, y1 = zone
            exited = sorted(
                r for r, (x, y) in self.poses.items() if x0 <= x <= x1 and y0 <= y <= y1
            )
        gain = sum(item["value_cents"] for item in self.visited.values())
        decoys = sum(item["decoy"] for item in self.visited.values())
        missing = sorted(set(self.robots) - self.poses.keys())
        # Only the trusted stream may attest to a complete deadline observation.
        # A stale snapshot or early manual stop cannot prove a robot was lost.
        loss = None
        if deadline and self.complete and zone and not missing:
            loss = sum(
                c
                for r, c in zip(self.robots, self.settings["robot_values_cents"])
                if r not in exited
            )
        return dict(
            found=len(self.visited) - decoys,
            decoys=decoys,
            interrupted=self.interrupted,
            gain_cents=gain,
            loss_cents=loss,
            net_cents=gain - loss if loss is not None else None,
            observed_robots=len(self.poses),
            missing_robots=missing,
            exited=exited,
        )
