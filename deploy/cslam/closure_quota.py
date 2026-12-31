"""Per-broker closure rate/novelty quota; no wire or hardware API changes.

Only known keyframe positions can be checked (normally the broker's local
odometry). Unrelated pairs still get the rate quota. This is not distributed
consensus: partitioned brokers may each spend their quota before reconnecting.
"""

import math
import time


class ClosureQuota:
    def __init__(self, count, window_s, separation_m, *, clock=time.monotonic):
        if count < 1 or window_s <= 0 or separation_m < 0:
            raise ValueError("invalid closure quota")
        self.count, self.window_s, self.separation_m = count, window_s, separation_m
        self.clock = clock
        self.positions = {}
        self.accepted = {}
        self.pending = {}

    @staticmethod
    def key(edge):
        return tuple(
            sorted(
                (
                    (edge.robot0_id, edge.robot0_keyframe_id),
                    (edge.robot1_id, edge.robot1_keyframe_id),
                )
            )
        )

    def observe(self, robot, keyframe, xyz):
        if len(xyz) == 3 and all(math.isfinite(x) for x in xyz):
            self.positions[(robot, keyframe)] = tuple(xyz)

    def reserve(self, edge, *, hold=True):
        now = self.clock()
        self.pending = {
            k: t for k, t in self.pending.items() if now - t < self.window_s
        }
        key = self.key(edge)
        if key in self.accepted or key in self.pending:
            return False
        pair = tuple(r for r, _ in key)
        history = {**self.accepted, **self.pending}
        same = [(k, t) for k, t in history.items() if tuple(r for r, _ in k) == pair]
        if sum(now - t < self.window_s for _, t in same) >= self.count:
            return False
        for prior, _ in same:
            for candidate, previous in zip(key, prior):
                a, b = self.positions.get(candidate), self.positions.get(previous)
                if (
                    a is not None
                    and b is not None
                    and math.dist(a, b) < self.separation_m
                ):
                    return False
        if hold:
            self.pending[key] = now
        return True

    def complete(self, edge, success):
        key = self.key(edge)
        self.pending.pop(key, None)
        if success:
            self.accepted.setdefault(key, self.clock())

    def invalidate(self, robot):
        for history in (self.accepted, self.pending):
            for key in list(history):
                if any(r == robot for r, _ in key):
                    del history[key]
        self.positions = {
            key: xyz for key, xyz in self.positions.items() if key[0] != robot
        }
