#!/usr/bin/env python3
"""Cold worker/native product build on tiled floor scans; never runs a simulation.

Run once per process for independent native peak RSS, e.g. inside mapping image:
  python3 benchmark_metric_compaction.py 2000
Each keyframe adds a disjoint 2x2 m floor patch with 1600 5 cm returns and
qualified rays. This stresses the old 2M metric-cell limit, not overlapping raw
history. Numbers are synthetic capacity evidence, not a SubT latency claim.
"""

import hashlib
import json
from pathlib import Path
import resource
import struct
import sys
import tempfile
import time

from swarmdeck_peer.mola_worker import MolaWorker

MISSION = "12345678-1234-5678-9234-567812345678"


def fixture(peer, count):
    chunks = peer / "geometry/chunks"
    chunks.mkdir(parents=True)
    points = [
        (0.025 + x * 0.05, 0.025 + y * 0.05, 0.0) for x in range(40) for y in range(40)
    ]
    raw = b"SDXYZ1\0\0" + struct.pack("<Q", len(points))
    raw += b"".join(struct.pack("<fff", *point) for point in points)
    sha = hashlib.sha256(raw).hexdigest()
    (chunks / sha).write_bytes(raw)
    chunk = dict(
        sha256=sha,
        encoding="application/vnd.swarmdeck.xyz-f32.v1",
        size_bytes=len(raw),
        point_count=len(points),
        bounds=[[0, 0, 0], [2, 2, 0]],
    )
    graph = dict(component_id="component:test", epoch=0, revision=count)
    frames, members = [], []
    for i in range(count):
        members.append([f"robot_0/session/submap/{i}", 0, [sha]])
        frames.append(
            dict(
                submap_id=dict(robot_id="robot_0", session_id="session", seq=i),
                geometry_revision=0,
                pose_revision=graph,
                T_component_submap=[
                    [1, 0, 0, (i % 50) * 2],
                    [0, 1, 0, (i // 50) * 2],
                    [0, 0, 1, 0],
                    [0, 0, 0, 1],
                ],
                keyframes=[f"robot_0/session/keyframe/{i}"],
                chunks=[chunk],
                bounds=[[0, 0, 0], [2, 2, 0]],
                resolution_m=0.05,
                observed_at_ns=100 + i,
                sensor_origins=[[1, 1, 1]],
                ray_evidence=dict(
                    return_semantics="first_return",
                    deskew="deskewed",
                    origin_association="single_capture",
                ),
            )
        )
    geometry = hashlib.sha256(
        json.dumps(sorted(members), separators=(",", ":")).encode()
    ).hexdigest()
    manifest = dict(
        map_id="onboard",
        layer_id="persistent_geometry",
        frame_id="component_test",
        graph_revision=graph,
        geometry_revision=geometry,
        submaps=frames,
        chunks=[chunk],
        tombstones=[],
    )
    snapshot = dict(
        schema="swarmdeck.autonomy.v1",
        snapshot_id="a" * 64,
        generated_at_ns=100 + count,
        manifests=[manifest],
    )
    (peer / "snapshot.json").write_text(json.dumps(snapshot))


def main():
    count = int(sys.argv[1])
    with tempfile.TemporaryDirectory(prefix="metric-compaction-") as directory:
        root = Path(directory)
        peer = root / MISSION / "robot_0"
        fixture(peer, count)
        worker = MolaWorker(root, mission_id=MISSION, planner_maps=True)
        start = time.monotonic()
        try:
            errors = worker.run_once()
        finally:
            worker.close()
        result = dict(
            keyframes=count,
            raw_points=1600 * count,
            build_s=round(time.monotonic() - start, 3),
            native_peak_rss_kib=resource.getrusage(resource.RUSAGE_CHILDREN).ru_maxrss,
            errors=list(errors.values()),
        )
        if not errors:
            artifact = json.loads((peer / "mola/index.json").read_text())["artifacts"][
                0
            ]
            grid = peer / "mola" / artifact["planner"]["path"]
            with grid.open("rb") as stream:
                assert stream.read(8) == b"SDMGRID1"
                size = struct.unpack("<I", stream.read(4))[0]
                metadata = json.loads(stream.read(size))
            assert metadata["source_point_count"] == count * 1600
            result.update(
                metric_resolution_m=artifact.get("metric_resolution_m", 0.05),
                metric_bytes=artifact["size_bytes"],
                planner_bytes=artifact["planner"]["size_bytes"],
                planner_points=metadata["point_count"],
            )
        print(json.dumps(result, sort_keys=True), flush=True)
        if errors:
            sys.exit(1)


if __name__ == "__main__":
    main()
