"""Replay a growing fleet map and print what each map stage costs per keyframe.

    PYTHONPATH=server:. python server/benchmarks/replica_stream_bench.py \
        --robots 4 --submaps 4000 --mode plain|correction [--latency]

``--robots`` robots publish ``--submaps`` submaps each (two XYZ chunks of 400
points per submap), placed in the deployment composite. Then the robots take
turns publishing deltas: one new submap each (``plain``), and with
``correction`` every other submap of that robot moved by less than 5 mm, as a
SLAM re-optimisation sends. The script prints the median process CPU time of
each stage (ingest, index refresh, stream page, live registration, raster
tick), leaving out each robot's first keyframe, which warms per-owner caches.
It publishes deltas as decoded objects: the publish route's request JSON
decoding is not measured. ``--latency`` also samples scheduling latency (see
``LatencyProbe``). Nothing here is asserted; the cost tests pin the counters.
"""

from __future__ import annotations

import argparse
import gc
import hashlib
import json
import resource
import statistics
import tempfile
import threading
import time
from pathlib import Path
from uuid import uuid4

import numpy as np

from autonomy.contracts import (
    IDENTITY_SE3,
    ChunkRef,
    ComponentRevision,
    KeyframeId,
    MapManifest,
    MapSnapshot,
    SubmapId,
    SubmapRevision,
    component_id_for_anchor,
)
from autonomy.map_epochs import robot_run_id
from autonomy.mapping import _encode_points
from autonomy.replication import ReplicaClient, ReplicaStore, canonical
from swarmdeck_server.api import deployment_raster, replica_index, replica_views
from swarmdeck_server.api.replica_components import _geometry_digest

XYZ = "application/vnd.swarmdeck.xyz-f32.v1"


class Robot:
    def __init__(self, store, robot_id, session, x0):
        self.store, self.robot_id, self.session, self.x0 = store, robot_id, session, x0
        self.run = robot_run_id(session, robot_id, 0)
        self.component = component_id_for_anchor(KeyframeId(robot_id, self.run, 0))
        self.submaps: dict[int, tuple[SubmapRevision, list]] = {}
        self.revision = 0
        self.previous = None
        self.rng = np.random.default_rng(len(robot_id) + int(x0))

    def add(self, seq):
        chunks = []
        for _ in range(2):
            points = self.rng.uniform(0, 1, (400, 3)) * (1.0, 1.0, 0.3)
            payload = _encode_points(points)
            digest = hashlib.sha256(payload).hexdigest()
            self.store.put_chunk(digest, payload)
            box = [[0.0, 0.0, 0.0], [1.0, 1.0, 0.3]]
            chunks.append(ChunkRef(digest, XYZ, len(payload), box, len(points)))
        T = [[1.0, 0, 0, self.x0 + (seq % 50) * 1.5], [0, 1.0, 0, (seq // 50) * 1.5]]
        T += [[0, 0, 1.0, 0], [0, 0, 0, 1.0]]
        self.submaps[seq] = (tuple(chunks), T)

    def jitter(self):
        for chunks, T in self.submaps.values():
            T[0][3] += float(self.rng.uniform(-0.005, 0.005))

    def envelope(self):
        self.revision += 1
        graph = ComponentRevision(self.component, 0, self.revision)
        submaps = tuple(
            SubmapRevision(
                SubmapId(self.robot_id, self.run, seq),
                1,
                graph,
                [list(map(float, row)) for row in T],
                (KeyframeId(self.robot_id, self.run, seq),),
                chunks,
                [[0.0, 0.0, 0.0], [1.0, 1.0, 0.3]],
                0.2,
                observed_at_ns=seq,
            )
            # The mapper's lexical stable-id order, which deltas preserve.
            for seq, (chunks, T) in sorted(
                self.submaps.items(), key=lambda item: str(item[0])
            )
        )
        table = {c.sha256: c for s in submaps for c in s.chunks}
        manifest = MapManifest(
            "map",
            "points",
            self.component.replace(":", "_"),
            graph,
            _geometry_digest(submaps),
            submaps,
            tuple(table[name] for name in sorted(table)),
            (),
        )
        content = canonical([manifest.to_dict()])
        snapshot = MapSnapshot(hashlib.sha256(content).hexdigest(), 1, (manifest,))
        return {
            "version": 1,
            "robot_id": self.robot_id,
            "session_id": self.session,
            "map_epoch": 0,
            "run_id": self.run,
            "robot_map_epochs": {self.robot_id: 0},
            "participant_robot_ids": [self.robot_id],
            "anchor": {"robot_id": self.robot_id, "session_id": self.run, "seq": 0},
            "revision": self.revision,
            "solution_order": [1, 0],
            "snapshot": snapshot.to_dict(),
            "chunks": [
                {"sha256": name, "size": table[name].size_bytes}
                for name in sorted(table)
            ],
        }

    def wire(self):
        """The next publication as a robot sends it: a delta when it can."""
        current = self.envelope()
        delta = None
        if self.previous is not None:
            delta = ReplicaClient._delta(self.previous, current)
        self.previous = current
        return delta or current

    def publish(self):
        self.store.publish(self.wire())


class LatencyProbe:
    """Sampled scheduling latency: the longest gaps between a thread's wake-ups.

    The probe thread sleeps 1 ms at a time and records how late each wake-up
    is. A gap is time it could not run: another thread held the GIL, the
    garbage collector ran, or the OS scheduled something else. It is a
    sample of the latency an event loop would see, not an exact GIL hold and
    not an upper bound. Each gap is kept under every stage that was active
    at any point during it (``a + b`` when it spans a boundary), or as
    ``(outside any stage)``.
    """

    OUTSIDE = "(outside any stage)"

    def __init__(self):
        self.stage = None
        self._touched: set = set()
        self.worst: dict[str, float] = {}
        # The longest cyclic garbage collection, with the same attribution.
        self.gc_worst: dict[str, float] = {}
        self._gc_started, self._gc_touched = 0.0, set()
        gc.callbacks.append(self._gc)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def enter(self, name):
        self.stage = name
        self._touched.add(name)
        self._gc_touched.add(name)

    def leave(self):
        self.stage = None

    def _label(self, touched):
        return " + ".join(sorted(touched)) if touched else self.OUTSIDE

    def _run(self):
        last = time.perf_counter()
        while not self._stop.is_set():
            time.sleep(0.001)
            now = time.perf_counter()
            touched = self._touched
            self._touched = {self.stage} if self.stage is not None else set()
            label = self._label(touched)
            gap = (now - last) * 1e3
            self.worst[label] = max(self.worst.get(label, 0.0), gap)
            last = now

    def _gc(self, phase, info):
        if phase == "start":
            self._gc_started = time.perf_counter()
            self._gc_touched = {self.stage} if self.stage is not None else set()
        else:
            took = (time.perf_counter() - self._gc_started) * 1e3
            label = self._label(self._gc_touched)
            self.gc_worst[label] = max(self.gc_worst.get(label, 0.0), took)

    def close(self):
        self._stop.set()
        self._thread.join()
        gc.callbacks.remove(self._gc)


def placement(robot, x):
    world = [[1.0, 0, 0, x], [0, 1.0, 0, 0], [0, 0, 1.0, 0], [0, 0, 0, 1.0]]
    return {
        "robot_id": robot.robot_id,
        "component_id": robot.component,
        "solution_order": (1, 0),
        "T_world_navigation": world,
        "T_component_navigation": IDENTITY_SE3,
        "T_world_component": world,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--submaps", type=int, default=500, help="per robot")
    parser.add_argument("--robots", type=int, default=4)
    parser.add_argument("--keyframes", type=int, default=5)
    parser.add_argument(
        "--mode",
        choices=("plain", "correction"),
        default="plain",
        help="plain: one new submap; correction: also move every submap <5 mm",
    )
    parser.add_argument(
        "--latency",
        action="store_true",
        help="also sample scheduling latency (a probe thread's late wake-ups)",
    )
    args = parser.parse_args()
    probe = LatencyProbe() if args.latency else None
    session = str(uuid4())
    with tempfile.TemporaryDirectory() as root:
        store = ReplicaStore(Path(root) / "replicas", max_bytes=16 * 1024**3)
        replica_views.store = lambda: store
        robots = [
            Robot(store, f"robot_{i}", session, 100.0 * i) for i in range(args.robots)
        ]
        started = time.perf_counter()
        for robot in robots:
            for seq in range(args.submaps):
                robot.add(seq)
            robot.publish()
        total = args.robots * args.submaps
        print(f"setup: {total} submaps in {time.perf_counter() - started:.1f} s")
        placements = {r.robot_id: placement(r, r.x0) for r in robots}
        frames = {r.robot_id: (r.component, IDENTITY_SE3) for r in robots}
        component = replica_views.deployment_component_id(session)
        index = replica_index.index_for(store)
        refresher = deployment_raster.DeploymentRasterRefresher()
        replica_views.current_catalogue(session)
        refresher.refresh(session, placements, frames)
        page = index.stream_page(session, component, placements=placements)
        cursor = json.loads(page.body)["cursor"]
        while not json.loads(page.body)["complete"]:
            page = index.stream_page(
                session, component, placements=placements, cursor=cursor
            )
            cursor = json.loads(page.body)["cursor"]
        stages: dict[str, list[float]] = {}

        warm = len(robots)

        def timed(name, function):
            """CPU time of this process, not wall time: the host may be busy.

            The first keyframe of each robot warms the server's per-owner
            caches (a server that has run for a while has them) and is not
            counted.
            """
            if probe is not None:
                probe.enter(name)
            begin = time.process_time()
            result = function()
            if probe is not None:
                probe.leave()
            if keyframe >= warm:
                elapsed = (time.process_time() - begin) * 1e3
                stages.setdefault(name, []).append(elapsed)
            return result

        hashed = store.stats["ingest_bytes_hashed"]
        for keyframe in range(warm + args.keyframes):
            robot = robots[keyframe % len(robots)]
            robot.add(args.submaps + keyframe)
            if args.mode == "correction":
                robot.jitter()
            wire = robot.wire()
            assert wire.get("kind") == "delta"
            timed("ingest (store publish)", lambda: store.publish(wire))
            timed(
                "index refresh",
                lambda: index.refresh_stream(session, component, placements=placements),
            )
            page = timed(
                "stream page",
                lambda: index.stream_page(
                    session, component, placements=placements, cursor=cursor
                ),
            )
            cursor = json.loads(page.body)["cursor"]
            timed(
                "live registration",
                lambda: index.registration(session, component, placements),
            )
            report = timed(
                "raster tick", lambda: refresher.refresh(session, placements, frames)
            )
        per = (store.stats["ingest_bytes_hashed"] - hashed) / (warm + args.keyframes)
        medians = {name: statistics.median(v) for name, v in stages.items()}
        for name, value in medians.items():
            print(f"{name:24s} median {value:8.1f} ms CPU")
        print(f"{'total':24s}        {sum(medians.values()):8.1f} ms CPU")
        if probe is not None:
            probe.close()
            print(
                "sampled scheduling latency (a probe thread's longest late wake-up;"
                " not an exact GIL hold, not an upper bound; request JSON decoding"
                " is not part of this benchmark, which publishes decoded deltas):"
            )
            for name, gap in sorted(probe.worst.items()):
                collected = probe.gc_worst.get(name, 0.0)
                print(
                    f"  {name:48s} {gap:8.1f} ms"
                    f" (longest garbage collection {collected:.1f} ms)"
                )
            for name, collected in sorted(probe.gc_worst.items()):
                if name not in probe.worst:
                    print(f"  {name:48s} garbage collection {collected:.1f} ms")
        print(f"last page: {page.entries} entries, {len(page.body)} bytes")
        print(
            f"last raster tick: {report.get('status')}, "
            f"{report.get('contributions')} contributions"
        )
        print(f"E1 ingest bytes hashed per publication: {per:.0f}")
        peak = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024
        print(f"peak resident memory: {peak:.0f} MB")
        store.close()


if __name__ == "__main__":
    main()
