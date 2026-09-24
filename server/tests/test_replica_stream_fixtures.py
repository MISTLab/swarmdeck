"""The golden replica stream fixtures (contract C0), served by the real pipeline.

``scenario.json`` lists index-level batches. Each batch becomes one full
publication per robot it touches, through the real ``ReplicaStore``, with
real chunks; the placements are injected where ``deployment_placements``
reads them. Each ``request`` event is then served by the stream route and
compared with its fixture, normalising only what the fixture README allows:
chunk hashes (by label) and snapshot ids (opaque 64-hex values).
"""

from __future__ import annotations

import hashlib
import json
import re
from pathlib import Path

import pytest
from fastapi import FastAPI
from fastapi.testclient import TestClient

from autonomy.contracts import (
    IDENTITY_SE3,
    ChunkRef,
    ComponentRevision,
    KeyframeId,
    MapManifest,
    MapSnapshot,
    SubmapId,
    SubmapRevision,
)
from autonomy.replication import ReplicaStore
from swarmdeck_server.api import autonomy_routes, replica_index, replica_views
from swarmdeck_server.api.replica_components import _geometry_digest

FIXTURES = Path(__file__).resolve().parent / "fixtures" / "replica_stream"
HEX64 = re.compile(r"[0-9a-f]{64}\Z")


def payload(label: str) -> bytes:
    """An 80-byte xyzrgba chunk, distinct per fixture label."""
    return f"SDXYZRGBA:{label}".encode().ljust(80, b"\0")


class Robot:
    """One robot's publication, rebuilt in full after each batch that touches it."""

    def __init__(self, robot_id, session_id):
        self.robot_id, self.session_id = robot_id, session_id
        self.run_id = self.component_id = None
        self.map_epoch = -1
        self.order = None
        self.submaps = {}  # submap_id -> (geometry, T)

    def place(self, op):
        if op["run_id"] != self.run_id:
            self.run_id, self.map_epoch = op["run_id"], self.map_epoch + 1
            self.submaps = {}
        self.component_id, self.order = op["component_id"], op["solution_order"]

    def envelope(self, revision, labels):
        graph = ComponentRevision(self.component_id, 0, revision)
        submaps = []
        for submap_id, (geometry, T) in sorted(self.submaps.items()):
            robot, run, _, seq = submap_id.split("/")
            chunks = tuple(
                ChunkRef(
                    labels[chunk["sha256"]],
                    chunk["encoding"],
                    chunk["size_bytes"],
                    chunk["bounds"],
                    chunk["point_count"],
                )
                for chunk in geometry["chunks"]
            )
            submaps.append(
                SubmapRevision(
                    submap_id=SubmapId(robot, run, int(seq)),
                    geometry_revision=geometry["geometry_revision"],
                    pose_revision=graph,
                    T_component_submap=T,
                    keyframes=(KeyframeId(robot, run, int(seq)),),
                    chunks=chunks,
                    bounds=geometry["bounds"],
                    resolution_m=geometry["resolution_m"],
                    observed_at_ns=geometry["observed_at_ns"],
                )
            )
        table = {chunk.sha256: chunk for s in submaps for chunk in s.chunks}
        manifest = MapManifest(
            map_id="map",
            layer_id="points",
            frame_id=self.component_id.replace(":", "_"),
            graph_revision=graph,
            geometry_revision=_geometry_digest(tuple(submaps)),
            submaps=tuple(submaps),
            chunks=tuple(table[name] for name in sorted(table)),
            tombstones=(),
        )
        content = json.dumps(
            [manifest.to_dict()], sort_keys=True, separators=(",", ":")
        ).encode()
        snapshot = MapSnapshot(
            hashlib.sha256(content).hexdigest(), revision, (manifest,)
        )
        return {
            "version": 1,
            "robot_id": self.robot_id,
            "session_id": self.session_id,
            "map_epoch": self.map_epoch,
            "run_id": self.run_id,
            "robot_map_epochs": {self.robot_id: self.map_epoch},
            "participant_robot_ids": [self.robot_id],
            "anchor": {"robot_id": self.robot_id, "session_id": self.run_id, "seq": 0},
            "revision": revision,
            "solution_order": self.order,
            "snapshot": snapshot.to_dict(),
            "chunks": [
                {"sha256": name, "size": table[name].size_bytes}
                for name in sorted(table)
            ],
        }


class Scenario:
    """Replays ``scenario.json`` into a store, an index and the stream route."""

    def __init__(self, tmp_path, monkeypatch):
        self.spec = json.loads((FIXTURES / "scenario.json").read_text())
        self.session = self.spec["session_id"]
        placeholders = self.spec["hash_placeholders"]
        # placeholder -> real hash, and back, fixed by label.
        self.real = {
            placeholder: hashlib.sha256(payload(label)).hexdigest()
            for label, placeholder in placeholders.items()
        }
        self.placeholder = {real: ph for ph, real in self.real.items()}
        self.store = ReplicaStore(tmp_path / "replicas")
        for label, placeholder in placeholders.items():
            self.store.put_chunk(self.real[placeholder], payload(label))
        self.robots = {}
        self.placements = {}
        self.epochs = iter(["E1", "E2"])
        self.restart()
        monkeypatch.setenv("SWARMDECK_MISSION_ID", self.session)
        monkeypatch.setattr(replica_views, "store", lambda: self.store)
        monkeypatch.setattr(autonomy_routes, "store", lambda: self.store)
        monkeypatch.setattr(
            replica_views, "deployment_placements", lambda _session: self.placements
        )

    def restart(self):
        epoch = next(self.epochs)
        self.index = replica_index.install(
            self.store,
            replica_index.ReplicaIndex(self.store, epoch_factory=lambda *_: epoch),
        )

    def robot(self, robot_id):
        return self.robots.setdefault(robot_id, Robot(robot_id, self.session))

    def batch(self, event):
        touched = set()
        for op in event["ops"]:
            kind = op["op"]
            if kind == "place":
                robot = self.robot(op["robot_id"])
                robot.place(op)
                self.placements[op["robot_id"]] = {
                    "robot_id": op["robot_id"],
                    "component_id": op["component_id"],
                    "solution_order": tuple(op["solution_order"]),
                    "T_world_navigation": op["T_world_component"],
                    "T_component_navigation": IDENTITY_SE3,
                    "T_world_component": op["T_world_component"],
                }
            elif kind == "unplace":
                self.placements.pop(op["robot_id"], None)
                continue
            elif kind == "upsert":
                robot = self.robot(op["robot_id"])
                robot.submaps[op["submap"]["submap_id"]] = (
                    op["submap"],
                    op["T_component_submap"],
                )
            else:
                robot = self.robot(op["submap_id"].split("/")[0])
                if kind == "pose":
                    geometry, _ = robot.submaps[op["submap_id"]]
                    robot.submaps[op["submap_id"]] = (
                        geometry,
                        op["T_component_submap"],
                    )
                else:
                    del robot.submaps[op["submap_id"]]
            touched.add(robot.robot_id)
        for source in event["header"]["sources"]:
            robot = self.robots[source["robot_id"]]
            envelope = robot.envelope(source["revision"], self.real)
            current = self.store.get(robot.robot_id, self.session)
            if (
                robot.robot_id in touched
                or current is None
                or (
                    current["revision"],
                    current["map_epoch"],
                )
                != (source["revision"], robot.map_epoch)
            ):
                self.store.publish(envelope)
        # One index refresh per batch, so each batch is exactly one seq.
        self.index.refresh_stream(
            self.session, self.spec["component_id"], placements=self.placements
        )
        assert self.stream().head == event["seq"]
        assert self.stream().epoch == event["epoch"]

    def stream(self):
        return self.index._streams[(self.session, self.spec["component_id"], None)].log

    def normalise(self, body):
        """Chunk hashes back to their placeholders; snapshot ids checked, then fixed."""
        if body is None:
            return None
        header = body["header"]
        for holder in (header, *header["sources"]):
            assert HEX64.match(holder["snapshot_id"])
            holder["snapshot_id"] = "opaque"
        for record in body["submaps"]:
            for chunk in record["chunks"]:
                chunk["sha256"] = self.placeholder[chunk["sha256"]]
        return body


def expected_body(fixture):
    body = fixture["response"]["body"]
    if body is None:
        return None
    header = body["header"]
    for holder in (header, *header["sources"]):
        holder["snapshot_id"] = "opaque"
    return body


def test_server_serves_every_golden_page(tmp_path, monkeypatch):
    scenario = Scenario(tmp_path, monkeypatch)
    app = FastAPI()
    app.include_router(replica_views.router)
    served = []
    with TestClient(app) as client:
        for event in scenario.spec["events"]:
            if event["event"] == "batch":
                scenario.batch(event)
                continue
            if event["event"] == "restart":
                scenario.restart()
                served.append("restart")
                continue
            fixture = json.loads((FIXTURES / f"{event['step']}.json").read_text())
            request = fixture["request"]
            response = client.get(
                request["path"], params=request["query"], headers=request["headers"]
            )
            expected = fixture["response"]
            assert response.status_code == expected["status"], event["step"]
            for name, value in expected["headers"].items():
                assert response.headers.get(name) == value, (event["step"], name)
            body = response.json() if response.status_code == 200 else None
            assert scenario.normalise(body) == expected_body(fixture), event["step"]
            served.append(event["step"])
    assert len([step for step in served if step != "restart"]) == 12
    scenario.store.close()
