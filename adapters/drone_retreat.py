"""One bounded retreat along recent collision-free odometry breadcrumbs.

This is not a planner and cannot certify that a previously traversed corridor
is still clear. Missing/discontinuous history denies movement. New ownership,
stale odometry, persistent contact, no progress and a deadline all stop it.

At speed (diag-drone4 §2, run drone-r2): EGO reported occupied starts while
the drone flew at 1.2-2.4 m/s, and the drone overshot its hold by 0.3-0.5 m
before the retreat could act, so the next crumb was out of reach and the
retreat stopped within 0.5 s. A retreat now brakes first (`brake`): it holds
where the occupied start was reported, and goes on recording the crumbs the
drone actually flies (the overshoot), until the drone is slower than
BRAKED_MPS or BRAKE_MAX_S has passed. Its corridor then runs back from the
stopped pose along those crumbs.

At rest (the tunnel case), a 0.2 m carrot towards the next crumb crawled at
about 0.1 m/s and 1 m missed the 8 s deadline. The setpoint is now a carrot
up to RETREAT_LOOKAHEAD_M along the corridor, so 1 m takes about 3 s, and
the deadline scales with the corridor's length. The carrot is certified:
the straight motion from the drone to it stays within RETREAT_CORRIDOR_M
(0.06 m) of the recorded corridor, so it stops short of a bend instead of
cutting it through space the drone has not flown (review r0 #1); a drone
farther than that from the corridor is not retraced at all (review r1 #1).

A vertical escape (`begin_vertical`) is the same motion along a corridor
straight up from the hover, and a horizontal one (`begin_escape`) along a
corridor straight away from the walls round it; whether the space allows
either is the caller's decision.
"""

from collections import deque
import math

# Braked: slower than this, or braking for this long, whichever comes first.
BRAKED_MPS = 0.2
BRAKE_MAX_S = 2.0
# The corridor retraced, at most; one shorter than RETREAT_MIN_M is denied.
RETREAT_MAX_M = 1.0
RETREAT_MIN_M = 0.3
# The carrot's distance along the corridor ahead of the drone's projection
# onto it: the sim's position loop (1 /s) flies about this many m/s.
RETREAT_LOOKAHEAD_M = 0.5
# The one, fixed tolerance around the recorded corridor (review r1 #1, the
# controller's ruling: at most 0.06 m, never widened to the drone's
# offset). The straight motion from the drone to its setpoint keeps within
# it, so the carrot stops short of a bend rather than cut it; and a drone
# farther than this from the corridor has left it: it is not retraced, and
# the caller falls back (a checked climb, or a replan from the hover).
RETREAT_CORRIDOR_M = 0.06
# Within this of the corridor's end, the retreat is complete.
RETREAT_END_M = 0.08
# The deadline: this, plus this per metre of corridor (1 m: 6 s).
RETREAT_DEADLINE_BASE_S = 2.0
RETREAT_DEADLINE_S_PER_M = 4.0
BREADCRUMBS = "breadcrumbs"
VERTICAL = "vertical"
ESCAPE = "escape"


def _interpolated(previous, point, travel, distance):
    """Points every 0.2 m at most from `previous` towards `point`, `travel`
    of its `distance` along."""
    steps = max(1, math.ceil(travel / 0.2))
    return [
        tuple(
            a + (b - a) * (travel / distance * i / steps)
            for a, b in zip(previous, point)
        )
        for i in range(1, steps + 1)
    ]


def _closest_on_segment(pos, a, b):
    ab = [bb - aa for aa, bb in zip(a, b)]
    length2 = sum(v * v for v in ab)
    if length2 <= 1e-12:
        return 0.0, tuple(a)
    t = sum((p - aa) * v for p, aa, v in zip(pos, a, ab)) / length2
    t = min(1.0, max(0.0, t))
    return t, tuple(aa + v * t for aa, v in zip(a, ab))


class BreadcrumbRetreat:
    def __init__(self):
        self.history = deque(maxlen=100)
        self.active = False
        self.braking = False
        self.done = False
        self.reason = None
        self.kind = None
        self.targets = deque()
        self.length_m = 0.0

    def record(self, now, pos, *, safe):
        if self.active and not self.braking:
            return
        if not safe:
            self.history.clear()  # never interpolate back through an unsafe gap
            return
        if self.history and math.dist(self.history[-1][1], pos) < 0.03:
            self.history[-1] = (now, self.history[-1][1])
            return
        self.history.append((now, tuple(pos)))

    def brake(self, now, pos, generation):
        """Hold at `pos` until the drone has stopped, recording on; then
        retreat from where it stopped (tick)."""
        self.targets.clear()
        self.reason, self.done = None, False
        self.kind = BREADCRUMBS
        self.generation = generation
        self.brake_since = now
        self.contact_since = None
        self.hold = tuple(pos)
        self.active = self.braking = True

    def begin(self, now, pos, generation):
        self.braking = False
        self.targets.clear()
        self.reason, self.done = None, False
        self.kind = BREADCRUMBS
        previous, length = tuple(pos), 0.0
        targets = []
        for stamp, point in reversed(self.history):
            if now - stamp > 5.0:
                break
            distance = math.dist(previous, point)
            if distance > 0.5:  # no observed corridor across an odometry gap
                break
            if distance < 0.01:
                continue
            travel = min(distance, RETREAT_MAX_M - length)
            targets += _interpolated(previous, point, travel, distance)
            length += travel
            previous = point
            if length >= RETREAT_MAX_M - 1e-6:
                break
        if length < RETREAT_MIN_M:
            self.generation = generation
            self._stop("no recent continuous collision-free corridor")
            return False
        self._start_corridor(now, pos, generation, targets, length)
        return True

    def begin_vertical(self, now, pos, top_z, generation):
        """Climb straight up from `pos` to `top_z`: the caller has checked
        the space above and the height band."""
        self._begin_line(now, pos, (pos[0], pos[1], float(top_z)), generation, VERTICAL)

    def begin_escape(self, now, pos, end, generation):
        """Fly straight from `pos` to `end`, away from the walls round an
        occupied start: the caller has checked it (drone_clearance.wall_escape)."""
        self._begin_line(now, pos, tuple(end), generation, ESCAPE)

    def _begin_line(self, now, pos, end, generation, kind):
        self.braking = False
        self.reason, self.done = None, False
        self.kind = kind
        length = math.dist(pos, end)
        self._start_corridor(
            now, pos, generation, _interpolated(tuple(pos), end, length, length), length
        )

    def _start_corridor(self, now, pos, generation, targets, length):
        self.generation = generation
        self.started = self.progress_at = now
        self.contact_since = None
        self.start = self.progress_pos = tuple(pos)
        self.targets = deque(targets)
        self.length_m = length
        self.deadline_s = RETREAT_DEADLINE_BASE_S + RETREAT_DEADLINE_S_PER_M * length
        self._corridor = [self.start, *targets]
        self._arc = [0.0]
        for a, b in zip(self._corridor, self._corridor[1:]):
            self._arc.append(self._arc[-1] + math.dist(a, b))
        self._segment = 0
        self.active = True

    def abort(self, reason):
        """Stop now, for a reason the caller judged (a climb without fresh
        scans, say): the next tick reports it."""
        if self.active:
            self._stop(reason)

    def _stop(self, reason=None):
        self.active = self.braking = False
        self.done, self.reason = True, reason
        self.history.clear()
        return None

    def tick(self, now, pos, generation, odom_at, contact, speed=None):
        """The setpoint to fly to, or None once stopped (`reason` None: the
        retreat is complete). `speed`: the drone's, None when unknown."""
        if not self.active:
            return None
        if generation != self.generation:
            return self._stop("new goal owner")
        if odom_at is None or now - odom_at > 0.5:
            return self._stop("stale odometry")
        if contact:
            if self.contact_since is None:
                self.contact_since = now
            if now - self.contact_since > 1.0:
                return self._stop("persistent contact")
        else:
            self.contact_since = None
        if self.braking:
            stopped = speed is not None and speed < BRAKED_MPS
            if not stopped and now - self.brake_since < BRAKE_MAX_S:
                return self.hold
            since = self.contact_since
            if not self.begin(now, pos, generation):
                return None
            self.contact_since = since
        if now - self.started > self.deadline_s:
            return self._stop("retreat deadline")
        if math.dist(pos, self.progress_pos) >= 0.05:
            self.progress_at, self.progress_pos = now, tuple(pos)
        if now - self.progress_at > 2.0:
            return self._stop("no retreat progress")
        end = self._corridor[-1]
        if math.dist(pos, end) <= RETREAT_END_M:
            return self._stop()
        # A tracking excursion is not permission to cut across unknown space.
        offset, along = self._project(pos)
        if offset > RETREAT_CORRIDOR_M:
            return self._stop("left the recorded corridor")
        return self._certified_carrot(pos, along)

    def _certified_carrot(self, pos, along):
        """The farthest corridor point up to RETREAT_LOOKAHEAD_M ahead whose
        straight motion from `pos` (within RETREAT_CORRIDOR_M of the
        corridor) stays within RETREAT_CORRIDOR_M of it: short of a bend it
        would cut. The projection itself always qualifies (the motion to it
        only comes closer)."""
        allowed = RETREAT_CORRIDOR_M
        step = 0.02
        reach = RETREAT_LOOKAHEAD_M
        while reach > 0.0:
            target = self._carrot(along + reach)
            if self._motion_on_corridor(pos, target, allowed):
                return target
            reach -= step
        return self._carrot(along)

    def _motion_on_corridor(self, start, end, allowed, spacing=0.01):
        """Every point of the straight motion start -> end is within
        `allowed` of the corridor. The distance changes by at most the
        spacing along the motion, so samples within `allowed` less half the
        spacing certify the points between them."""
        steps = max(1, math.ceil(math.dist(start, end) / spacing))
        bound = allowed - 0.5 * math.dist(start, end) / steps
        for k in range(1, steps + 1):
            q = tuple(a + (b - a) * k / steps for a, b in zip(start, end))
            if self._from_corridor(q) > bound:
                return False
        return True

    def _from_corridor(self, point):
        """`point`'s distance from the corridor, near the drone's segment."""
        corridor = self._corridor
        first = max(0, self._segment - 1)
        best = math.inf
        for i in range(first, len(corridor) - 1):
            if self._arc[i] - self._arc[self._segment] > 2.0 * RETREAT_LOOKAHEAD_M:
                break
            _t, closest = _closest_on_segment(point, corridor[i], corridor[i + 1])
            best = min(best, math.dist(point, closest))
        return best

    def _project(self, pos):
        """(distance from the corridor, arc length of the closest point),
        searching forward from the last segment: never back along it."""
        corridor, arc = self._corridor, self._arc
        best = None
        for i in range(self._segment, len(corridor) - 1):
            if best is not None and arc[i] - best[1] > 2.0 * RETREAT_LOOKAHEAD_M:
                break
            t, point = _closest_on_segment(pos, corridor[i], corridor[i + 1])
            offset = math.dist(pos, point)
            if best is None or offset < best[0] - 1e-9:
                best = (offset, arc[i] + t * (arc[i + 1] - arc[i]), i)
        if best is None:
            return math.dist(pos, corridor[-1]), arc[-1]
        self._segment = best[2]
        return best[0], best[1]

    def _carrot(self, along):
        """The corridor's point `along` metres from its start."""
        corridor, arc = self._corridor, self._arc
        for i in range(len(corridor) - 1):
            step = arc[i + 1] - arc[i]
            if arc[i + 1] >= along and step > 0.0:
                f = (along - arc[i]) / step
                a, b = corridor[i], corridor[i + 1]
                return tuple(aa + (bb - aa) * f for aa, bb in zip(a, b))
        return corridor[-1]
