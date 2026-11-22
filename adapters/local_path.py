"""ROS-free local-path validation and acknowledgement-driven splice lineage."""

from __future__ import annotations

from dataclasses import dataclass, replace
import math
from types import SimpleNamespace

from adapters.exploration import PlannerPath, PlannerPose, planner_path
from adapters.route_progress import RouteProgress, advance_route_progress

START, EXTEND, BREAK = 0, 1, 2
# Paired with mgg_ros/local_planning_core.h kMaxRetained. Older ancestors
# cannot be re-certified/invalidated by MGG; the current whole-path certificate
# covers any geometry inherited from them.
RETAINED_PATHS = 8


@dataclass(frozen=True)
class LocalPath:
    session_id: str
    request_id: str
    epoch: int
    sequence_id: int
    extends_sequence_id: int
    map_revision: int
    guidance_sequence_id: int
    kind: int
    prefix_length: int
    commit_length_m: float
    # Keep wire geometry too: quaternion normalization must not hide a changed prefix.
    poses: tuple[PlannerPose, ...]
    reverse: tuple[bool, ...]
    reaches_goal: bool
    plan: PlannerPath
    # The highest speed MGG admits on this path, m/s, from speed_cap_from_m
    # (arc length, as commit_length_m) on: 0.4 over a crest; 0: no cap. An
    # MGG whose LocalPath has no such fields caps nothing.
    speed_cap_mps: float = 0.0
    speed_cap_from_m: float = 0.0


@dataclass(frozen=True)
class SpliceDecision:
    accepted: bool
    reason: str


def _arcs(poses, *, planar=False):
    result = [0.0]
    for a, b in zip(poses, poses[1:]):
        delta = (b.x - a.x, b.y - a.y) if planar else (b.x - a.x, b.y - a.y, b.z - a.z)
        result.append(result[-1] + math.hypot(*delta))
    return result


def _uint(value, name, bits=64):
    if type(value) is not int or not 0 <= value < 2**bits:
        raise ValueError(f"invalid {name}")
    return value


def local_path(msg, expected_frame: str) -> LocalPath:
    """Copy and validate Task 5's Pose[] wire without importing ROS."""
    try:
        plan = planner_path(
            SimpleNamespace(
                header=msg.header,
                poses=[SimpleNamespace(pose=p) for p in msg.poses],
            ),
            expected_frame,
        )
        poses = tuple(
            PlannerPose(
                float(p.position.x),
                float(p.position.y),
                float(p.position.z),
                float(p.orientation.x),
                float(p.orientation.y),
                float(p.orientation.z),
                float(p.orientation.w),
            )
            for p in msg.poses
        )
        for name in ("session_id", "request_id"):
            if not isinstance(getattr(msg, name), str) or not getattr(msg, name):
                raise ValueError(f"{name} is required")
        identity = {
            name: _uint(getattr(msg, name), name)
            for name in (
                "epoch",
                "sequence_id",
                "extends_sequence_id",
                "map_revision",
                "guidance_sequence_id",
            )
        }
        kind = _uint(msg.kind, "kind", 8)
        prefix = _uint(msg.prefix_length, "prefix_length", 32)
        if kind not in (START, EXTEND, BREAK) or not 1 <= prefix <= len(poses):
            raise ValueError("invalid kind or prefix length")
        if identity["sequence_id"] == 0:
            raise ValueError("sequence_id must be positive")
        parent = identity["extends_sequence_id"]
        if (kind == START and parent != 0) or (
            kind != START and not 0 < parent < identity["sequence_id"]
        ):
            raise ValueError("invalid parent identity")
        reverse = tuple(msg.reverse)
        if len(reverse) != len(poses) or any(type(v) is not bool for v in reverse):
            raise ValueError("reverse must contain one boolean per pose")
        if type(msg.reaches_goal) is not bool:
            raise ValueError("invalid reaches_goal")
        commit = float(msg.commit_length_m)
        arcs = _arcs(poses)
        if not math.isfinite(commit) or not 0 <= commit <= arcs[-1] + 1e-9:
            raise ValueError("invalid commitment length")
        if kind == EXTEND and commit + 1e-9 < arcs[prefix - 1]:
            raise ValueError("commitment does not cover retained prefix")
        speed_cap = float(getattr(msg, "speed_cap_mps", 0.0))
        if not math.isfinite(speed_cap) or speed_cap < 0:
            raise ValueError("invalid speed cap")
        cap_from = float(getattr(msg, "speed_cap_from_m", 0.0))
        if not math.isfinite(cap_from) or cap_from < 0:
            raise ValueError("invalid speed cap start")
        return LocalPath(
            session_id=msg.session_id,
            request_id=msg.request_id,
            **identity,
            kind=kind,
            prefix_length=prefix,
            commit_length_m=commit,
            poses=poses,
            reverse=reverse,
            reaches_goal=msg.reaches_goal,
            plan=plan,
            speed_cap_mps=speed_cap,
            speed_cap_from_m=cap_from,
        )
    except (AttributeError, TypeError, OverflowError) as exc:
        raise ValueError("malformed local path") from exc


def committed_route(path: LocalPath) -> PlannerPath:
    """The path's plan cut at its commitment, rounded out to the next pose:
    what a controller the motion fence cannot cap may follow to a stop
    before a newer path extends it."""
    arcs = _arcs(path.plan.poses)
    end = next(
        (i for i, arc in enumerate(arcs) if arc >= path.commit_length_m - 1e-9),
        len(arcs) - 1,
    )
    return replace(path.plan, poses=path.plan.poses[: end + 1])


class LocalPathSplicer:
    """Offers do not change execution; accept only after the bridge's dispatch ack.

    Keep ancestors within MGG's retention window, even after their geometry
    is retired. Pruned tombstones fold into a session watermark per epoch
    (map revisions restart with the planner process).
    """

    def __init__(self, session_id: str):
        if not session_id:
            raise ValueError("session_id is required")
        self.session_id = session_id
        self._executing: LocalPath | None = None
        self._offered: LocalPath | None = None
        self._epoch = -1
        self._sequence = 0
        self._parents: dict[tuple[int, int], tuple[int, int] | None] = {}
        self._invalidations: dict[tuple[int, int], int] = {}
        self._watermarks: dict[int, int] = {}
        self._progress: RouteProgress | None = None
        self._robot_xy = None

    @staticmethod
    def _key(path):
        return path.epoch, path.sequence_id

    def _outside_retention(self, key):
        return key[0] == self._epoch and key[1] < self._sequence - RETAINED_PATHS

    def _revision(self, key):
        revision = self._watermarks.get(key[0], 0)
        while key is not None:
            revision = max(revision, self._invalidations.get(key, 0))
            key = self._parents.get(key)
        return revision

    @property
    def executing_invalidated(self) -> bool:
        path = self._executing
        return path is not None and self._revision(self._key(path)) > path.map_revision

    def note_invalidation(self, session_id, epoch, sequence_id, map_revision) -> None:
        if session_id != self.session_id:
            return
        key = (_uint(epoch, "epoch"), _uint(sequence_id, "sequence_id"))
        revision = _uint(map_revision, "map_revision")
        if self._outside_retention(key):
            return
        if key not in self._parents and (
            epoch < self._epoch
            or (epoch == self._epoch and sequence_id <= self._sequence)
        ):
            # Its descendants have retired and the chain has been pruned.
            self._watermarks[epoch] = max(self._watermarks.get(epoch, 0), revision)
        else:
            self._invalidations[key] = max(self._invalidations.get(key, 0), revision)

    def _distance(self):
        if self._executing is None or self._progress is None:
            return 0.0
        poses = self._executing.poses
        planar, spatial = _arcs(poses, planar=True), _arcs(poses)
        index = self._progress.index
        length = planar[index + 1] - planar[index]
        fraction = (self._progress.distance_m - planar[index]) / length if length else 0
        return spatial[index] + fraction * (spatial[index + 1] - spatial[index])

    def observe(self, robot_xy, *, reject_ambiguous=True) -> float:
        if self._executing is not None:
            points = tuple((p.x, p.y) for p in self._executing.poses)
            progress = advance_route_progress(
                points, robot_xy, self._progress, reject_ambiguous=reject_ambiguous
            )
            if progress is not None:
                self._progress = progress
        return self._distance()

    def _prefix_offset(self, path):
        current = self._executing
        arcs = _arcs(current.poses)
        progress = self._distance()
        size = path.prefix_length
        for start in range(len(current.poses) - size + 1):
            end = start + size
            if (
                current.poses[start:end] != path.poses[:size]
                or current.reverse[start:end] != path.reverse[:size]
            ):
                continue
            if arcs[start] > progress + 1e-9:
                continue
            if arcs[end - 1] + 1e-9 < current.commit_length_m:
                continue
            if progress >= arcs[end - 1] - 1e-9:
                continue
            return arcs[start]
        return None

    def _decision(self, path):
        if path.session_id != self.session_id:
            return SpliceDecision(False, "session mismatch")
        if path.epoch < self._epoch:
            return SpliceDecision(False, "stale epoch")
        if path.epoch == self._epoch and path.sequence_id <= self._sequence:
            return SpliceDecision(False, "stale sequence")
        current = self._executing
        if path.kind == START:
            # An invalidated path is already fenced: a fresh start replaces it
            # (MGG restarts once the path it extended left its retention).
            if (
                current is not None
                and path.epoch <= self._epoch
                and not self.executing_invalidated
            ):
                return SpliceDecision(False, "start requires idle or newer epoch")
        elif (
            current is None
            or path.epoch != current.epoch
            or path.extends_sequence_id != current.sequence_id
        ):
            return SpliceDecision(False, "wrong parent")
        revision = self._revision(self._key(path))
        if path.kind != START:
            revision = max(revision, self._revision(self._key(current)))
        if path.map_revision < revision:
            return SpliceDecision(False, "stale map revision")
        if path.kind == EXTEND and (
            path.plan.frame_id != current.plan.frame_id
            or self._prefix_offset(path) is None
        ):
            return SpliceDecision(False, "changed or passed prefix")
        return SpliceDecision(True, "accepted")

    def offer(self, path: LocalPath, robot_xy) -> SpliceDecision:
        # A foreign session must not even advance the current path's progress.
        if path.session_id != self.session_id:
            return SpliceDecision(False, "session mismatch")
        try:
            xy = tuple(float(v) for v in robot_xy)
            if len(xy) != 2 or not all(math.isfinite(v) for v in xy):
                raise ValueError
        except (TypeError, ValueError, OverflowError):
            return SpliceDecision(False, "invalid robot position")
        self._robot_xy = xy
        self.observe(xy)
        decision = self._decision(path)
        if decision.accepted:
            self._offered = path
        return decision

    def accept(self, path: LocalPath) -> None:
        if path != self._offered:
            raise ValueError("path has no accepted offer")
        decision = self._decision(path)
        if not decision.accepted:
            self._offered = None
            raise ValueError(decision.reason)
        progress = 0.0
        if path.kind == EXTEND:
            progress = max(0.0, self._distance() - self._prefix_offset(path))
        key = self._key(path)
        self._parents[key] = self._key(self._executing) if path.kind != START else None
        self._executing = path
        self._epoch, self._sequence = key
        self._offered = None
        self._progress = None
        # Transfer the monotone distance to the trimmed path's new origin.
        spatial, planar = _arcs(path.poses), _arcs(path.poses, planar=True)
        for index in range(len(spatial) - 1):
            if spatial[index + 1] >= progress and spatial[index + 1] > spatial[index]:
                fraction = (progress - spatial[index]) / (
                    spatial[index + 1] - spatial[index]
                )
                self._progress = RouteProgress(
                    index,
                    planar[index] + fraction * (planar[index + 1] - planar[index]),
                    0.0,
                )
                break
        self.observe(self._robot_xy, reject_ambiguous=path.kind != START)
        self._prune()

    def _prune(self):
        live = set()
        key = self._key(self._executing) if self._executing is not None else None
        while key is not None:
            live.add(key)
            parent = self._parents.get(key)
            if parent is not None and self._outside_retention(parent):
                self._parents[key] = None
                break
            key = parent
        for key in self._parents.keys() - live:
            del self._parents[key]
            self._watermarks[key[0]] = max(
                self._watermarks.get(key[0], 0), self._invalidations.pop(key, 0)
            )
        for key in list(self._invalidations):
            if self._outside_retention(key):
                del self._invalidations[key]

    def clear(self, reason: str) -> None:
        """Retire execution, not identity fences or invalidation tombstones."""
        self._executing = None
        self._offered = None
        self._progress = None
        self._robot_xy = None
        self._prune()
