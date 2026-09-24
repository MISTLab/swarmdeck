"""One new keyframe costs one submap, whatever the size of the map (design 6.4).

Two robots with n submaps of two chunks each are placed in the deployment
composite; the index is warm, a stream cursor is at head and the raster is
built. robot_0 then publishes a delta: one new submap, and every other
submap moved by at most 5 mm. One stream request and one raster tick follow.
The counters below must be the same at both map sizes. The linear work that
remains (design 0.2: E1 ingest hashing, E6 pose validation, and this lane's
interim index diff and normalisation walk) is printed and asserted at its
exact linear count, so any growth is deliberate.
"""

from __future__ import annotations

import base64
import json
import struct

import numpy as np
import pytest

from autonomy.replication import ReplicaClient
from swarmdeck_server.api import (
    deployment_raster,
    replica_index,
    replica_owner,
    replica_views,
)
from tests.test_deployment_raster import RasterRobot, placements, submap_points


class TwoChunkRobot(RasterRobot):
    """Each submap's points split over two chunks."""

    def put(self, seq, points, revision=1):
        first = super().put(seq, points[: len(points) // 2], revision)
        geometry, T = self.robot.submaps[self.sid(seq)]
        second = super().put(seq, points[len(points) // 2 :], revision)
        extra = self.robot.submaps[self.sid(seq)][0]["chunks"][0]
        geometry = dict(geometry, chunks=geometry["chunks"] + [extra])
        low = np.minimum(geometry["bounds"][0], extra["bounds"][0]).tolist()
        high = np.maximum(geometry["bounds"][1], extra["bounds"][1]).tolist()
        geometry["bounds"] = [low, high]
        self.robot.submaps[self.sid(seq)] = (geometry, T)
        return first, second


def measure(size, tmp_path, monkeypatch):
    from tests import test_deployment_raster as rasters

    monkeypatch.setattr(rasters, "RasterRobot", TwoChunkRobot)
    fleet_fixture = rasters.fleet.__wrapped__(tmp_path, monkeypatch)
    # The fixture builds 6 submaps; grow both robots to ``size`` first.
    fleet = next(fleet_fixture)
    store, refresher, session = fleet["store"], fleet["refresher"], fleet["session"]
    for robot in fleet["robots"].values():
        for seq in range(6, size):
            robot.put(seq, submap_points(seq))
            robot.move(seq, 0.0)
        robot.publish()
    fleet["now"][0] = 1.0
    refresher.refresh(
        session, placements(session), deployment_raster.component_frames(session)
    )
    index = replica_index.index_for(store)
    placed = replica_views.deployment_placements(session)
    component = replica_views.deployment_component_id(session)
    head = index.stream_page(session, component, placements=placed, max_records=4096)
    while json.loads(head.body)["complete"] is False:
        cursor = json.loads(head.body)["cursor"]
        head = index.stream_page(
            session, component, placements=placed, cursor=cursor, max_records=4096
        )
    cursor = json.loads(head.body)["cursor"]

    robot = fleet["robots"]["robot_0"]
    previous = robot.robot.envelope(robot.revision, _identity(robot))
    robot.put(size, submap_points(size + 17))
    robot.move(size, 0.0)
    for seq in range(size):
        robot.move(seq, 0.004 * ((seq % 3) - 1))
    robot.revision += 1
    current = robot.robot.envelope(robot.revision, _identity(robot))

    calls = []
    original = replica_owner._submap
    monkeypatch.setattr(
        replica_owner, "_submap", lambda value: calls.append(1) or original(value)
    )
    before = dict(store.stats)

    def visited():
        streams = list(index._streams.values())
        owners = replica_views._state(store).owners.values()
        return (
            sum(stream.log.stats.diff_visited for stream in streams),
            sum(stream.log.stats.records_visited for stream in streams),
            sum(state.stats["submaps_visited"] for state in owners),
        )

    diff_before, pages_before, normalised_before = visited()
    assert store.publish(ReplicaClient._delta(previous, current))
    page = index.stream_page(
        session, component, placements=placed, cursor=cursor, if_none_match=cursor
    )
    body = json.loads(page.body)
    fleet["now"][0] = 2.0
    report = refresher.refresh(
        session, placements(session), deployment_raster.component_frames(session)
    )
    diff_after, pages_after, normalised_after = visited()
    counted = {
        "page selection records visited": pages_after - pages_before,
        "stored bodies decoded": store.stats["stored_bodies_decoded"]
        - before["stored_bodies_decoded"],
        "chunk stats": store.stats["chunks_statted"] - before["chunks_statted"],
        "submaps through the schema": len(calls),
        "page entries": page.entries,
        "page records": len(body["submaps"]),
        "page transforms": len(decode_transforms(body["transforms"])),
        "page bytes": len(page.body),
        "raster contributions": report["contributions"],
        "raster chunk reads": report["chunk_reads"],
        "raster rebuilt": report["rebuilt"],
        "raster status": report["status"],
    }
    linear = {
        "E1 ingest bytes hashed": store.stats["ingest_bytes_hashed"]
        - before["ingest_bytes_hashed"],
        "E6 pose updates checked": sum(
            state.stats["pose_updates_checked"]
            for state in replica_views._state(store).owners.values()
        ),
        "interim index diff (records visited)": diff_after - diff_before,
        "normalisation submaps visited": normalised_after - normalised_before,
    }
    next(fleet_fixture, None)
    return counted, linear


def decode_transforms(text):
    raw = base64.b64decode(text)
    return [
        struct.unpack_from("<I", raw, offset)[0] for offset in range(0, len(raw), 52)
    ]


def _identity(robot):
    return {
        chunk["sha256"]: chunk["sha256"]
        for geometry, _ in robot.robot.submaps.values()
        for chunk in geometry["chunks"]
    }


@pytest.mark.parametrize("sizes", [(60, 240)])
def test_one_keyframe_costs_one_submap(sizes, tmp_path, monkeypatch):
    small, small_linear = measure(sizes[0], tmp_path / "small", monkeypatch)
    large, large_linear = measure(sizes[1], tmp_path / "large", monkeypatch)
    print(f"\nper-keyframe counters at {sizes}: {small}")
    print(f"linear work (stated exceptions), small: {small_linear}")
    print(f"linear work (stated exceptions), large: {large_linear}")
    # The linear work, asserted exactly so any growth is deliberate. The
    # index diff compares robot_0's records in the composite stream (n held,
    # n + 1 desired) and in its owner stream (the same): 4n + 2. robot_1's
    # member and owner stream are not visited. Normalisation walks robot_0's
    # n + 1 submaps.
    for n, linear in ((sizes[0], small_linear), (sizes[1], large_linear)):
        assert linear["interim index diff (records visited)"] == 4 * n + 2
        assert linear["normalisation submaps visited"] == n + 1
        assert linear["E6 pose updates checked"] == 2 * n // 3
    small_bytes, large_bytes = small.pop("page bytes"), large.pop("page bytes")
    assert small == large
    assert small_bytes < 2048 and large_bytes < 2048
    assert small["stored bodies decoded"] == 0
    assert small["chunk stats"] == 2
    assert small["submaps through the schema"] == 1
    assert small["page entries"] == 1 and small["page records"] == 1
    assert small["page selection records visited"] <= 2
    assert small["page transforms"] == 1  # the new submap's; 4 mm moves are not sent
    assert small["raster contributions"] == 2  # component and world frame
    assert small["raster rebuilt"] == 0 and small["raster status"] == "built"
