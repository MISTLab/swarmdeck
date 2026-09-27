"""One bounded retreat along recent collision-free odometry breadcrumbs.

This is not a planner and cannot certify that a previously traversed corridor
is still clear. Missing/discontinuous history denies movement. New ownership,
stale odometry, persistent contact, no progress and a deadline all stop it.
"""

from collections import deque
import math


class BreadcrumbRetreat:
    def __init__(self):
        self.history = deque(maxlen=100)
        self.active = False
        self.done = False
        self.reason = None
        self.targets = deque()

    def record(self, now, pos, *, safe):
        if self.active:
            return
        if not safe:
            self.history.clear()  # never interpolate back through an unsafe gap
            return
        if self.history and math.dist(self.history[-1][1], pos) < 0.03:
            self.history[-1] = (now, self.history[-1][1])
            return
        self.history.append((now, tuple(pos)))

    def begin(self, now, pos, generation):
        self.targets.clear()
        self.reason, self.done = None, False
        self.generation = generation
        self.started = self.progress_at = now
        self.contact_since = None
        self.start = self.progress_pos = tuple(pos)
        previous, length = tuple(pos), 0.0
        for stamp, point in reversed(self.history):
            if now - stamp > 5.0:
                break
            distance = math.dist(previous, point)
            if distance > 0.5:  # no observed corridor across an odometry gap
                break
            if distance < 0.01:
                continue
            travel = min(distance, 1.0 - length)
            steps = max(1, math.ceil(travel / 0.2))
            for i in range(1, steps + 1):
                f = travel / distance * i / steps
                self.targets.append(
                    tuple(a + (b - a) * f for a, b in zip(previous, point))
                )
            length += travel
            previous = point
            if length >= 1.0 - 1e-6:
                break
        if length < 0.3:
            self._stop("no recent continuous collision-free corridor")
            return False
        self.active = True
        return True

    def _stop(self, reason=None):
        self.active, self.done, self.reason = False, True, reason
        self.history.clear()
        return None

    def tick(self, now, pos, generation, odom_at, contact):
        if not self.active:
            return None
        if generation != self.generation:
            return self._stop("new goal owner")
        if odom_at is None or now - odom_at > 0.5:
            return self._stop("stale odometry")
        if now - self.started > 8.0:
            return self._stop("retreat deadline")
        if contact:
            if self.contact_since is None:
                self.contact_since = now
            if now - self.contact_since > 1.0:
                return self._stop("persistent contact")
        else:
            self.contact_since = None
        if math.dist(pos, self.progress_pos) >= 0.05:
            self.progress_at, self.progress_pos = now, tuple(pos)
        if now - self.progress_at > 2.0:
            return self._stop("no retreat progress")
        if now - self.started < 0.3:
            return self.start
        while self.targets and math.dist(pos, self.targets[0]) < 0.06:
            self.targets.popleft()
        if not self.targets:
            return self._stop()
        # A tracking excursion is not permission to cut across unknown space.
        distance = math.dist(pos, self.targets[0])
        if distance > 0.3:
            return self._stop("left the recorded corridor")
        fraction = min(1.0, 0.2 / distance)
        return tuple(a + (b - a) * fraction for a, b in zip(pos, self.targets[0]))
