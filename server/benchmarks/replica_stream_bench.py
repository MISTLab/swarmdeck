"""Replay a growing two-robot map and print what each map stage costs.

    PYTHONPATH=server:. python server/benchmarks/replica_stream_bench.py --submaps 2000

Two robots publish ``--submaps`` submaps each (two XYZ chunks of 400 points
per submap), placed in the deployment composite. Then robot_0 publishes
``--keyframes`` deltas, each adding one submap and moving every other one by
at most 5 mm, as SLAM does. For each keyframe the script times the store
publication, the catalogue (normalisation and assembly), one stream page
from the previous cursor, and one raster tick, and prints the medians with
the store's linear-work counters and the process's peak resident memory.
Nothing here is asserted; the cost tests pin the counters.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import resource
import statistics
import tempfile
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
    parser.add_argument("--submaps", type=int, default=500)
    parser.add_argument("--keyframes", type=int, default=5)
    args = parser.parse_args()
    session = str(uuid4())
    with tempfile.TemporaryDirectory() as root:
        store = ReplicaStore(Path(root) / "replicas", max_bytes=8 * 1024**3)
        replica_views.store = lambda: store
        robots = [Robot(store, f"robot_{i}", session, 100.0 * i) for i in range(2)]
        started = time.perf_counter()
        for robot in robots:
            for seq in range(args.submaps):
                robot.add(seq)
            robot.publish()
        print(
            f"setup: {2 * args.submaps} submaps in {time.perf_counter() - started:.1f} s"
        )
        placements = {r.robot_id: placement(r, r.x0) for r in robots}
        component = replica_views.deployment_component_id(session)
        index = replica_index.index_for(store)
        refresher = deployment_raster.DeploymentRasterRefresher()
        replica_views.current_catalogue(session)
        refresher.refresh(session, placements)
        page = index.stream_page(session, component, placements=placements)
        cursor = json.loads(page.body)["cursor"]
        while not json.loads(page.body)["complete"]:
            page = index.stream_page(
                session, component, placements=placements, cursor=cursor
            )
            cursor = json.loads(page.body)["cursor"]
        stages: dict[str, list[float]] = {}

        def timed(name, function):
            begin = time.perf_counter()
            result = function()
            stages.setdefault(name, []).append((time.perf_counter() - begin) * 1e3)
            return result

        hashed = store.stats["ingest_bytes_hashed"]
        for keyframe in range(args.keyframes):
            robot = robots[0]
            robot.add(args.submaps + keyframe)
            robot.jitter()
            wire = robot.wire()
            assert wire.get("kind") == "delta"
            timed("store publish (delta)", lambda: store.publish(wire))
            timed("catalogue", lambda: replica_views.current_catalogue(session))
            page = timed(
                "stream page",
                lambda: index.stream_page(
                    session, component, placements=placements, cursor=cursor
                ),
            )
            cursor = json.loads(page.body)["cursor"]
            report = timed(
                "raster tick", lambda: refresher.refresh(session, placements)
            )
        per = (store.stats["ingest_bytes_hashed"] - hashed) / args.keyframes
        for name, values in stages.items():
            print(f"{name:24s} median {statistics.median(values):8.1f} ms")
        print(f"last page: {page.entries} entries, {len(page.body)} bytes")
        print(
            f"last raster tick: {report.get('status')}, {report.get('contributions')}"
        )
        print(f"E1 ingest bytes hashed per publication: {per:.0f}")
        peak = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024
        print(f"peak resident memory: {peak:.0f} MB")
        store.close()


if __name__ == "__main__":
    main()
