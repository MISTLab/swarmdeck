from __future__ import annotations

import copy
import math
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
from threading import Event
from unittest.mock import Mock
from uuid import uuid4

import pytest
from fastapi import FastAPI
from fastapi.testclient import TestClient

from autonomy.contracts import (
    ComponentRevision,
    GraphSolution,
    IDENTITY_SE3,
    KeyframeId,
    SubmapId,
    component_id_for_anchor,
)
from autonomy.mapping import SubmapStore
from autonomy.replication import ReplicaStore
from autonomy.map_epochs import robot_run_id
from swarmdeck_server.api import autonomy_routes, replica_views
from swarmdeck_server.api.replica_components import ComponentCatalogue, _chunk


def hashed(value):
    return hashlib.sha256(
        json.dumps(value, sort_keys=True, separators=(",", ":")).encode()
    ).hexdigest()


def stable_id(value):
    return SubmapId.from_dict(value).stable_id


def reseal(envelope):
    """Rebuild the exact producer hashes after a semantically valid test edit."""
    all_chunks = {}
    canonical_manifests = []
    for manifest in envelope["snapshot"]["manifests"]:
        manifest["geometry_revision"] = hashed(
            [
                (
                    stable_id(submap["submap_id"]),
                    submap["geometry_revision"],
                    [chunk["sha256"] for chunk in submap["chunks"]],
                )
                for submap in sorted(
                    manifest["submaps"], key=lambda item: stable_id(item["submap_id"])
                )
            ]
        )
        chunks = {
            chunk["sha256"]: copy.deepcopy(chunk)
            for submap in manifest["submaps"]
            for chunk in submap["chunks"]
        }
        manifest["chunks"] = [chunks[name] for name in sorted(chunks)]
        all_chunks.update(chunks)
        canonical_manifests.append({"schema": "swarmdeck.autonomy.v1", **manifest})
    envelope["snapshot"]["snapshot_id"] = hashed(canonical_manifests)
    envelope["chunks"] = [
        {"sha256": name, "size": all_chunks[name]["size_bytes"]}
        for name in sorted(all_chunks)
    ]
    return envelope


def peer(
    tmp_path,
    robot,
    session,
    *,
    anchor_robot=None,
    order=None,
    revision=1,
    epoch=0,
    map_epoch=0,
    anchor_epoch=0,
    points=((1.0, 0.0, 0.0),),
):
    store = SubmapStore(tmp_path / f"{robot}-{uuid4()}")
    key = KeyframeId(robot, robot_run_id(session, robot, map_epoch), 0)
    anchor_robot = anchor_robot or robot
    if anchor_robot == robot:
        anchor_epoch = map_epoch
    anchor = KeyframeId(
        anchor_robot, robot_run_id(session, anchor_robot, anchor_epoch), 0
    )
    store.add_submap(
        SubmapId.from_keyframe(key),
        [list(point) for point in points],
        keyframe_poses_local={key: IDENTITY_SE3},
        sensor_origins_local=(),
        observed_at_ns=100,
        resolution_m=0.2,
    )
    component = component_id_for_anchor(anchor)
    poses = {anchor: IDENTITY_SE3, key: IDENTITY_SE3}
    store.apply_solution(
        GraphSolution(
            ComponentRevision(component, epoch, revision), anchor, tuple(poses), poses
        )
    )
    snapshot = store.snapshot().to_dict()
    chunks = {
        c["sha256"]: store.get_chunk(c["sha256"])
        for m in snapshot["manifests"]
        for c in m["chunks"]
    }
    store.close()
    return {
        "version": 1,
        "robot_id": robot,
        "session_id": session,
        "map_epoch": map_epoch,
        "run_id": robot_run_id(session, robot, map_epoch),
        "robot_map_epochs": {anchor_robot: anchor_epoch, robot: map_epoch},
        "participant_robot_ids": sorted({anchor_robot, robot}),
        "anchor": {
            "robot_id": anchor.robot_id,
            "session_id": anchor.session_id,
            "seq": 0,
        },
        "revision": revision,
        "solution_order": order or [0, -1],
        "snapshot": snapshot,
        "chunks": [{"sha256": h, "size": len(data)} for h, data in chunks.items()],
    }, chunks


def selected(envelope):
    return envelope["snapshot"]["manifests"][0]


def test_component_catalogue_accepts_versioned_colored_geometry(tmp_path):
    value = {
        "sha256": "a" * 64,
        "encoding": "application/vnd.swarmdeck.xyzrgba-f32-u8.v1",
        "size_bytes": 32,
        "point_count": 1,
        "bounds": ((0, 0, 0), (0, 0, 0)),
    }
    assert _chunk(value).encoding.endswith("xyzrgba-f32-u8.v1")


def test_unclosed_components_remain_visible_and_separate(tmp_path):
    session = str(uuid4())
    first, _ = peer(tmp_path, "robot_0", session)
    second, _ = peer(tmp_path, "robot_1", session)
    result = ComponentCatalogue([first, second]).index()["components"]
    assert len(result) == 2
    assert all(c["available"] and c["source_count"] == 1 for c in result)
    assert all(c["solution_order"] is None for c in result)
    assert all(c["solution_order_known"] is True for c in result)


def test_legacy_missing_order_remains_readable_but_is_marked_noninteractive(tmp_path):
    session = str(uuid4())
    source, _ = peer(tmp_path, "robot_0", session)
    del source["solution_order"]
    component_id = selected(source)["graph_revision"]["component_id"]

    direct = replica_views.build_view(source, component_id=component_id)
    assembled = ComponentCatalogue([source]).view(session, component_id)

    assert direct["selected"] is not None
    assert direct["solution_order"] is None
    assert direct["solution_order_known"] is False
    assert assembled["selected"] is not None
    assert assembled["solution_order"] is None
    assert assembled["solution_order_known"] is False


def test_explicit_initial_order_is_known_in_direct_and_assembled_views(tmp_path):
    session = str(uuid4())
    source, _ = peer(tmp_path, "robot_0", session)
    component_id = selected(source)["graph_revision"]["component_id"]

    direct = replica_views.build_view(source, component_id=component_id)
    assembled = ComponentCatalogue([source]).view(session, component_id)

    assert direct["solution_order"] == [0, -1]
    assert direct["solution_order_known"] is True
    assert assembled["solution_order"] is None
    assert assembled["solution_order_known"] is True


def test_merge_uses_common_solution_not_local_epochs_or_revisions(tmp_path):
    session = str(uuid4())
    first, _ = peer(tmp_path, "robot_0", session, order=[7, 0], revision=140)
    second, _ = peer(
        tmp_path,
        "robot_1",
        session,
        anchor_robot="robot_0",
        order=[7, 0],
        revision=22,
        epoch=1,
    )
    catalogue = ComponentCatalogue([first, second])
    (entry,) = catalogue.index()["components"]
    assert entry["robot_ids"] == ["robot_0", "robot_1"]
    assert entry["point_count"] == 2
    view = catalogue.view(session, entry["component_id"])
    assert view["selected"]["graph_revision"] is None
    assert view["revision"] is None
    assert len(view["selected"]["submaps"]) == 2
    assert len(view["chunks"]) == 1  # Same immutable XYZ bytes, distinct observations.
    assert view["solution_order"] == (7, 0)


def test_publishers_lagging_by_solver_reports_still_assemble_one_view(tmp_path):
    # robot_1 replicated solution 8 of optimizer 0 while robot_0 still
    # carries 7: the same frame a report apart. The view assembles, reports
    # the newest order, and keeps each publisher's own order for its fence.
    session = str(uuid4())
    first, _ = peer(tmp_path, "robot_0", session, order=[7, 0], revision=140)
    second, _ = peer(
        tmp_path,
        "robot_1",
        session,
        anchor_robot="robot_0",
        order=[8, 0],
        revision=22,
    )
    catalogue = ComponentCatalogue([first, second])
    (entry,) = catalogue.index()["components"]
    assert entry["available"] and entry["status"] == "ready"
    view = catalogue.view(session, entry["component_id"])
    assert view["solution_order"] == (8, 0)
    assert view["solution_order_known"] is True
    assert view["solution_agreed"] is False
    assert view["solution_orders"] == {"robot_0": (7, 0), "robot_1": (8, 0)}
    assert len(view["selected"]["submaps"]) == 2


@pytest.mark.parametrize("order", [[7, 1], [0, -1], None])
def test_incompatible_or_unknown_solution_keeps_merged_view_unavailable(
    tmp_path, order
):
    session = str(uuid4())
    first, _ = peer(tmp_path, "robot_0", session, order=[7, 0], revision=140)
    second, _ = peer(
        tmp_path,
        "robot_1",
        session,
        anchor_robot="robot_0",
        order=order,
        revision=22,
    )
    catalogue = ComponentCatalogue([first, second])
    (entry,) = catalogue.index()["components"]
    assert not entry["available"] and entry["status"] == "syncing"
    assert entry["source_count"] == len(entry["sources"]) == 2
    assert {source["robot_id"]: source["revision"] for source in entry["sources"]} == {
        "robot_0": 140,
        "robot_1": 22,
    }
    with pytest.raises(LookupError, match="common accepted"):
        catalogue.view(session, entry["component_id"])


def test_missions_never_share_components(tmp_path):
    first, _ = peer(tmp_path, "robot_0", str(uuid4()), order=[7, 0])
    second, _ = peer(tmp_path, "robot_0", str(uuid4()), order=[7, 0])
    source = selected(first)
    target = selected(second)
    target["graph_revision"]["component_id"] = source["graph_revision"]["component_id"]
    target["frame_id"] = source["frame_id"]
    for submap in target["submaps"]:
        submap["pose_revision"] = copy.deepcopy(target["graph_revision"])
    reseal(second)
    entries = ComponentCatalogue([first, second]).index()["components"]
    assert len(entries) == 2
    assert all(e["source_count"] == 1 for e in entries)


def add_relay(destination, source):
    destination["robot_map_epochs"].update(source["robot_map_epochs"])
    destination["participant_robot_ids"] = sorted(
        set(destination["participant_robot_ids"]) | set(source["participant_robot_ids"])
    )
    selected(destination)["submaps"].extend(copy.deepcopy(selected(source)["submaps"]))
    for submap in selected(destination)["submaps"]:
        submap["pose_revision"] = selected(destination)["graph_revision"]
    reseal(destination)


def test_owner_retraction_prevents_relay_resurrection(tmp_path):
    session = str(uuid4())
    first, _ = peer(tmp_path, "robot_0", session, order=[7, 0])
    second, _ = peer(tmp_path, "robot_1", session, anchor_robot="robot_0", order=[7, 0])
    add_relay(second, first)
    component = selected(first)["graph_revision"]["component_id"]
    initial = ComponentCatalogue([first, second]).view(session, component)
    assert len(initial["selected"]["submaps"]) == 2
    selected(first)["submaps"] = []
    reseal(first)
    view = ComponentCatalogue([first, second]).view(session, component)
    assert len(view["selected"]["submaps"]) == 1
    assert view["selected"]["submaps"][0]["submap_id"].startswith("robot_1/")


def test_absent_owner_conflicting_relay_copies_are_rejected(tmp_path):
    session = str(uuid4())
    original, _ = peer(tmp_path, "robot_0", session, order=[7, 0])
    first, _ = peer(tmp_path, "robot_1", session, anchor_robot="robot_0", order=[7, 0])
    second, _ = peer(tmp_path, "robot_2", session, anchor_robot="robot_0", order=[7, 0])
    add_relay(first, original)
    add_relay(second, original)
    selected(second)["submaps"][-1]["T_component_submap"][0][3] = 2.0
    reseal(second)
    (entry,) = ComponentCatalogue([first, second]).index()["components"]
    assert not entry["available"] and entry["status"] == "conflict"


def test_pose_updates_change_publication_without_geometry_or_chunk_changes(tmp_path):
    session = str(uuid4())
    source, _ = peer(tmp_path, "robot_0", session)
    component = selected(source)["graph_revision"]["component_id"]
    first = ComponentCatalogue([source]).view(session, component)
    selected(source)["submaps"][0]["T_component_submap"][0][3] = 2.0
    source["revision"] += 1
    reseal(source)
    second = ComponentCatalogue([source]).view(session, component)
    assert second["snapshot_id"] != first["snapshot_id"]
    assert (
        second["selected"]["geometry_revision"]
        == first["selected"]["geometry_revision"]
    )
    assert second["chunks"] == first["chunks"]


def test_catalogue_routes_use_real_committed_metadata_without_chunk_reads(
    tmp_path, monkeypatch
):
    session = str(uuid4())
    source, chunks = peer(tmp_path, "robot_0", session)
    store = ReplicaStore(tmp_path / "replicas")
    for h, raw in chunks.items():
        store.put_chunk(h, raw)
    store.publish(source)
    monkeypatch.setattr(replica_views, "store", lambda: store)
    monkeypatch.setattr(autonomy_routes, "store", lambda: store)
    monkeypatch.setattr(
        store, "read_chunk", lambda *args: pytest.fail("Catalogue read XYZ payloads")
    )
    app = FastAPI()
    app.include_router(autonomy_routes.router)  # Production registration order.
    app.include_router(replica_views.router)
    with TestClient(app) as client:
        monkeypatch.delenv("SWARMDECK_MISSION_ID", raising=False)
        assert (
            client.get("/api/autonomy/replicas/components").json()["active_session_id"]
            is None
        )
        monkeypatch.setenv("SWARMDECK_MISSION_ID", session)
        response = client.get(
            "/api/autonomy/replicas/components", params={"session_id": session}
        )
        assert response.status_code == 200
        assert response.json()["active_session_id"] == session
        (entry,) = response.json()["components"]
        response = client.get(
            f"/api/autonomy/replicas/components/view/{session}",
            params={"component_id": entry["component_id"]},
        )
        assert response.status_code == 200
        assert response.json()["scope"] == "fleet"
        assert (
            client.get("/api/autonomy/replicas/components?session_id=bad").status_code
            == 400
        )
        assert (
            client.get(
                f"/api/autonomy/replicas/components/view/{session}?component_id=absent"
            ).status_code
            == 404
        )


def test_unscoped_catalogue_overflow_falls_back_to_active_mission(monkeypatch):
    active = str(uuid4())
    catalogue = Mock()
    catalogue.index.return_value = {"components": [{"session_id": active}]}

    def current(session_id):
        if session_id is None:
            raise OverflowError("Replica catalogue exceeds its source budget")
        assert session_id == active
        return catalogue

    monkeypatch.setenv("SWARMDECK_MISSION_ID", active)
    monkeypatch.setattr(replica_views, "current_catalogue", Mock(side_effect=current))
    app = FastAPI()
    app.include_router(replica_views.router)
    with TestClient(app) as client:
        response = client.get("/api/autonomy/replicas/components")

    assert response.status_code == 200
    assert response.json() == {
        "components": [{"session_id": active}],
        "active_session_id": active,
    }
    assert replica_views.current_catalogue.call_args_list == [
        ((None,),),
        ((active,),),
    ]


@pytest.mark.parametrize("configured_active", [False, True])
def test_unscoped_catalogue_overflow_stays_bounded_without_readable_active_mission(
    monkeypatch, configured_active
):
    active = str(uuid4())
    if configured_active:
        monkeypatch.setenv("SWARMDECK_MISSION_ID", active)
    else:
        monkeypatch.delenv("SWARMDECK_MISSION_ID", raising=False)
    current = Mock(side_effect=OverflowError("source budget"))
    monkeypatch.setattr(replica_views, "current_catalogue", current)
    app = FastAPI()
    app.include_router(replica_views.router)
    with TestClient(app) as client:
        response = client.get("/api/autonomy/replicas/components")

    assert response.status_code == 413
    expected = [((None,),)]
    if configured_active:
        expected.append(((active,),))
    assert current.call_args_list == expected


def test_explicit_catalogue_overflow_does_not_fall_back(monkeypatch):
    requested = str(uuid4())
    monkeypatch.setenv("SWARMDECK_MISSION_ID", str(uuid4()))
    current = Mock(side_effect=OverflowError("source budget"))
    monkeypatch.setattr(replica_views, "current_catalogue", current)
    app = FastAPI()
    app.include_router(replica_views.router)
    with TestClient(app) as client:
        response = client.get(
            "/api/autonomy/replicas/components", params={"session_id": requested}
        )

    assert response.status_code == 413
    assert current.call_args_list == [((requested,),)]


def test_unscoped_catalogue_keeps_complete_history_below_budget(monkeypatch):
    active = str(uuid4())
    historical = str(uuid4())
    catalogue = Mock()
    catalogue.index.return_value = {"components": [{"session_id": historical}]}
    current = Mock(return_value=catalogue)
    monkeypatch.setenv("SWARMDECK_MISSION_ID", active)
    monkeypatch.setattr(replica_views, "current_catalogue", current)
    app = FastAPI()
    app.include_router(replica_views.router)
    with TestClient(app) as client:
        response = client.get("/api/autonomy/replicas/components")

    assert response.status_code == 200
    assert response.json() == {
        "components": [{"session_id": historical}],
        "active_session_id": active,
    }
    assert current.call_args_list == [((None,),)]


def test_replica_snapshot_read_has_metadata_budget(tmp_path):
    store = ReplicaStore(tmp_path / "replicas")
    session = str(uuid4())
    for i in range(129):
        store.db.execute(
            "INSERT INTO manifests VALUES (?, ?, ?, ?)", (f"r{i}", session, 0, b"{}")
        )
    store.db.commit()
    with pytest.raises(OverflowError, match="budget"):
        store.snapshots(session)
    assert store.snapshots(str(uuid4())) == []


def test_historical_tombstone_manifests_are_normalized_per_component(tmp_path):
    session = str(uuid4())
    source, _ = peer(tmp_path, "robot_0", session, order=[3, 0], revision=3, epoch=1)
    head = selected(source)
    component = head["graph_revision"]["component_id"]
    historical = copy.deepcopy(head)
    historical["graph_revision"]["revision"] = 2
    historical["submaps"] = []
    historical["chunks"] = []
    historical["tombstones"] = [f"robot_0/{session}/submap/9:keyframe_retracted"]
    source["snapshot"]["manifests"].insert(0, historical)
    reseal(source)

    assert len(source["snapshot"]["manifests"]) == 2
    assert {
        manifest["graph_revision"]["component_id"]
        for manifest in source["snapshot"]["manifests"]
    } == {component}
    view = ComponentCatalogue([source]).view(session, component)
    assert len(view["selected"]["submaps"]) == 1
    assert len(view["selected"]["tombstones"]) == 1
    assert len(view["sources"]) == 1


def test_filtered_catalogue_cache_tracks_only_its_coherent_source_versions(
    tmp_path, monkeypatch
):
    session = str(uuid4())
    source, chunks = peer(tmp_path, "robot_0", session, order=[3, 0])
    replica = ReplicaStore(tmp_path / "cache")
    for name, payload in chunks.items():
        replica.put_chunk(name, payload)
    replica.publish(source)
    # A mission-scoped catalogue reads the store's cached publications.
    snapshots = Mock(wraps=replica.current_snapshots)
    monkeypatch.setattr(replica, "current_snapshots", snapshots)
    monkeypatch.setattr(replica_views, "store", lambda: replica)

    first = replica_views.current_catalogue(session)
    assert replica_views.current_catalogue(session) is first
    assert snapshots.call_count == 1

    other, other_chunks = peer(tmp_path, "robot_9", str(uuid4()), order=[3, 0])
    for name, payload in other_chunks.items():
        replica.put_chunk(name, payload)
    replica.publish(other)
    assert replica_views.current_catalogue(session) is first
    assert snapshots.call_count == 1

    source["revision"] = 2
    selected(source)["submaps"][0]["T_component_submap"][0][3] = 2.0
    reseal(source)
    replica.publish(source)
    replacement = replica_views.current_catalogue(session)
    assert replacement is not first
    assert snapshots.call_count == 2
    assert replica_views.current_catalogue(session) is replacement
    assert snapshots.call_count == 2
    replica.close()


def test_catalogue_renormalizes_only_the_owner_whose_revision_advanced(
    tmp_path, monkeypatch
):
    session = str(uuid4())
    replica = ReplicaStore(tmp_path / "incremental-cache")
    sources = []
    for index in range(2):
        source, chunks = peer(tmp_path, f"robot_{index}", session, order=[3, 0])
        for name, payload in chunks.items():
            replica.put_chunk(name, payload)
        replica.publish(source)
        sources.append(source)
    normalize = Mock(wraps=replica_views._normalize_owner)
    monkeypatch.setattr(replica_views, "_normalize_owner", normalize)
    monkeypatch.setattr(replica_views, "store", lambda: replica)

    replica_views.current_catalogue(session)
    assert normalize.call_count == 2
    sources[0]["revision"] = 2
    selected(sources[0])["submaps"][0]["T_component_submap"][0][3] = 2.0
    reseal(sources[0])
    replica.publish(sources[0])

    replica_views.current_catalogue(session)
    assert normalize.call_count == 3
    replica.close()


def test_catalogue_invalid_replacement_does_not_reuse_normalized_owner(
    tmp_path, monkeypatch
):
    session = str(uuid4())
    source, chunks = peer(tmp_path, "robot_0", session, order=[3, 0])
    replica = ReplicaStore(tmp_path / "invalid-cache")
    for name, payload in chunks.items():
        replica.put_chunk(name, payload)
    replica.publish(source)
    monkeypatch.setattr(replica_views, "store", lambda: replica)
    first = replica_views.current_catalogue(session)
    assert first.index()["source_errors"] == []

    source["revision"] = 2
    selected(source)["submaps"][0]["T_component_submap"] = [[1.0]]
    reseal(source)
    assert replica.publish(source)
    replacement = replica_views.current_catalogue(session)

    assert replacement is not first
    assert replacement.index()["components"] == []
    assert replacement.index()["source_errors"][0]["robot_id"] == "robot_0"
    owner = (session, "robot_0")
    assert owner not in replica_views._state(replica).normalized
    for index in range(2):
        other_session = str(uuid4())
        other, other_chunks = peer(
            tmp_path, f"other_{index}", other_session, order=[3, 0]
        )
        for name, payload in other_chunks.items():
            replica.put_chunk(name, payload)
        replica.publish(other)
        replica_views.current_catalogue(other_session)
    assert owner not in replica_views._state(replica).normalized
    replica.close()


def test_concurrent_catalogue_miss_builds_one_snapshot(tmp_path, monkeypatch):
    session = str(uuid4())
    source, chunks = peer(tmp_path, "robot_0", session, order=[3, 0])
    replica = ReplicaStore(tmp_path / "single-flight")
    for name, payload in chunks.items():
        replica.put_chunk(name, payload)
    replica.publish(source)
    snapshots = Mock(wraps=replica.current_snapshots)
    entered, release = Event(), Event()
    normalize_source = replica_views._normalize_owner

    def normalize(*args):
        entered.set()
        assert release.wait(2.0)
        return normalize_source(*args)

    monkeypatch.setattr(replica, "current_snapshots", snapshots)
    monkeypatch.setattr(replica_views, "_normalize_owner", normalize)
    monkeypatch.setattr(replica_views, "store", lambda: replica)
    with ThreadPoolExecutor(max_workers=2) as executor:
        first = executor.submit(replica_views.current_catalogue, session)
        assert entered.wait(2.0)
        second = executor.submit(replica_views.current_catalogue, session)
        release.set()
        assert first.result() is second.result()
    assert snapshots.call_count == 1
    replica.close()


def test_catalogue_is_built_without_holding_the_catalogue_lock(tmp_path, monkeypatch):
    session = str(uuid4())
    source, chunks = peer(tmp_path, "robot_0", session, order=[3, 0])
    replica = ReplicaStore(tmp_path / "lock-boundary")
    for name, payload in chunks.items():
        replica.put_chunk(name, payload)
    replica.publish(source)
    entered, release = Event(), Event()
    normalize_source = replica_views._normalize_owner

    def normalize(*args):
        entered.set()
        assert release.wait(5.0)
        return normalize_source(*args)

    monkeypatch.setattr(replica_views, "_normalize_owner", normalize)
    monkeypatch.setattr(replica_views, "store", lambda: replica)
    lock = replica_views._state(replica).lock
    with ThreadPoolExecutor(max_workers=1) as executor:
        building = executor.submit(replica_views.current_catalogue, session)
        try:
            assert entered.wait(5.0)
            # Every other reader of this store's catalogues takes this lock;
            # normalizing manifests must not hold it.
            assert lock.acquire(timeout=0.5), "the catalogue lock is held by a build"
            lock.release()
        finally:
            release.set()
        catalogue = building.result()
    assert replica_views.current_catalogue(session) is catalogue
    replica.close()


def test_unsealed_snapshot_mutation_is_rejected_atomically(tmp_path):
    session = str(uuid4())
    source, _ = peer(tmp_path, "robot_0", session)
    selected(source)["submaps"][0]["T_component_submap"][0][3] = 4.0

    catalogue = ComponentCatalogue([source])

    assert catalogue.index()["components"] == []
    assert catalogue.index()["source_errors"][0]["robot_id"] == "robot_0"


def test_invalid_direct_owner_blocks_relay_instead_of_looking_retracted(tmp_path):
    session = str(uuid4())
    owner, _ = peer(tmp_path, "robot_0", session, order=[7, 0])
    relay, _ = peer(tmp_path, "robot_1", session, anchor_robot="robot_0", order=[7, 0])
    add_relay(relay, owner)
    owner["snapshot"]["snapshot_id"] = "0" * 64

    (entry,) = ComponentCatalogue([owner, relay]).index()["components"]

    assert not entry["available"]
    assert entry["status"] == "conflict"
    assert "owner's direct publication is invalid" in entry["detail"]


def test_direct_owner_active_state_overrides_relayed_tombstone(tmp_path):
    session = str(uuid4())
    owner, _ = peer(tmp_path, "robot_0", session, order=[7, 0])
    relay, _ = peer(tmp_path, "robot_1", session, anchor_robot="robot_0", order=[7, 0])
    add_relay(relay, owner)
    owned_id = stable_id(selected(owner)["submaps"][0]["submap_id"])
    selected(relay)["tombstones"].append(f"{owned_id}:stale_relay")
    reseal(relay)

    component = selected(owner)["graph_revision"]["component_id"]
    view = ComponentCatalogue([owner, relay]).view(session, component)

    assert any(
        submap["submap_id"] == owned_id for submap in view["selected"]["submaps"]
    )
    assert view["selected"]["tombstones"] == []


def test_same_chunk_hash_with_conflicting_descriptors_is_rejected(tmp_path):
    session = str(uuid4())
    first, _ = peer(tmp_path, "robot_0", session, order=[7, 0])
    second, _ = peer(tmp_path, "robot_1", session, anchor_robot="robot_0", order=[7, 0])
    selected(second)["submaps"][0]["chunks"][0]["bounds"][0][0] = -2.0
    reseal(second)

    (entry,) = ComponentCatalogue([first, second]).index()["components"]

    assert not entry["available"]
    assert "conflicting descriptors" in entry["detail"]


def test_component_source_work_is_bounded(tmp_path, monkeypatch):
    from swarmdeck_server.api import replica_components

    session = str(uuid4())
    first, _ = peer(tmp_path, "robot_0", session, order=[7, 0])
    second, _ = peer(tmp_path, "robot_1", session, anchor_robot="robot_0", order=[7, 0])
    monkeypatch.setattr(replica_components, "MAX_SOURCE_SUBMAPS", 1)

    (entry,) = ComponentCatalogue([first, second]).index()["components"]

    assert not entry["available"]
    assert "source record budget" in entry["detail"]


def test_reset_tombstone_hides_relay_geometry_without_removing_other_robot(
    tmp_path, monkeypatch
):
    session = str(uuid4())
    owner, owner_chunks = peer(tmp_path, "robot_0", session, order=[7, 0])
    relay, relay_chunks = peer(
        tmp_path, "robot_1", session, anchor_robot="robot_0", order=[7, 0]
    )
    add_relay(relay, owner)
    replica = ReplicaStore(tmp_path / "replicas")
    for name, body in (owner_chunks | relay_chunks).items():
        replica.put_chunk(name, body)
    replica.publish(owner)
    replica.publish(relay)
    monkeypatch.setattr(replica_views, "store", lambda: replica)
    component = selected(owner)["graph_revision"]["component_id"]
    original = replica_views.current_catalogue(session).view(session, component)
    assert len(original["selected"]["submaps"]) == 2
    replica.reserve_map_epoch("robot_0", session, 1)
    remaining = replica_views.current_catalogue(session).view(session, component)
    assert [item["submap_id"] for item in remaining["selected"]["submaps"]] == [
        stable_id(selected(relay)["submaps"][0]["submap_id"])
    ]
    assert replica.get("robot_1", session) == relay
    replica.close()


def test_restarted_robot_revision_does_not_reuse_cached_snapshot(tmp_path, monkeypatch):
    session = str(uuid4())
    old, chunks = peer(tmp_path, "robot_0", session, revision=1)
    fresh, fresh_chunks = peer(tmp_path, "robot_0", session, revision=1, map_epoch=1)
    replica = ReplicaStore(tmp_path / "replicas")
    for name, body in (chunks | fresh_chunks).items():
        replica.put_chunk(name, body)
    replica.publish(old)
    monkeypatch.setattr(replica_views, "store", lambda: replica)
    before = replica_views.current_catalogue(session)
    replica.publish(fresh)
    after = replica_views.current_catalogue(session)
    assert (
        before.index()["components"][0]["component_id"]
        != after.index()["components"][0]["component_id"]
    )
    assert after.index()["source_errors"] == []
    replica.close()


def _owner_envelopes(seed, steps=40):
    """A random publication history of one robot, with invalid mutations mixed in.

    Yields ``(envelope, valid_by_construction)``; invalid ones are resealed so
    only the intended defect differs.
    """
    import random

    from swarmdeck_server.api.replica_components import digest
    from tests.test_replica_stream_fixtures import Robot, payload

    rng = random.Random(seed)
    session = str(uuid4())
    robot = Robot("robot_0", session)
    run = robot_run_id(session, "robot_0", 0)
    robot.start_run(run)
    component = component_id_for_anchor(KeyframeId("robot_0", run, 0))
    robot.place(run, component, [1, 0], {component: ("robot_0", run, 0)})
    labels = {}
    next_seq = 0

    def geometry(seq, revision):
        label = f"{seq}-{revision}-{rng.random()}"
        labels[label] = hashlib.sha256(payload(label)).hexdigest()
        _PAYLOADS[labels[label]] = payload(label)
        x0 = float(seq)
        box = [[x0, 0.0, 0.0], [x0 + 1.0, 1.0, 0.5]]
        return {
            "submap_id": f"robot_0/{run}/submap/{seq}",
            "geometry_revision": revision,
            "observed_at_ns": seq,
            "resolution_m": 0.2,
            "bounds": box,
            "chunks": [
                {
                    "sha256": label,
                    "encoding": "application/vnd.swarmdeck.xyzrgba-f32-u8.v1",
                    "size_bytes": 80,
                    "point_count": 4,
                    "bounds": box,
                }
            ],
        }

    def T(x, yaw=0.0):
        c, s = math.cos(yaw), math.sin(yaw)
        return [
            [c, -s, 0.0, x],
            [s, c, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ]

    for revision in range(1, steps + 1):
        ids = sorted(robot.submaps)
        choice = rng.random()
        if choice < 0.3 or not ids:
            robot.submaps[f"robot_0/{run}/submap/{next_seq}"] = (
                geometry(next_seq, 1),
                T(float(next_seq)),
            )
            next_seq += 1
        elif choice < 0.7:
            for sid in rng.sample(ids, min(len(ids), rng.randint(1, 5))):
                g, _ = robot.submaps[sid]
                robot.submaps[sid] = (g, T(rng.uniform(0, 9), rng.uniform(-1, 1)))
        elif choice < 0.85:
            sid = rng.choice(ids)
            g, t = robot.submaps[sid]
            robot.submaps[sid] = (
                geometry(int(sid.rsplit("/", 1)[1]), g["geometry_revision"] + 1),
                t,
            )
        else:
            del robot.submaps[rng.choice(ids)]
        envelope = robot.envelope(revision, labels)
        yield envelope, True
        if rng.random() < 0.5:
            yield _mutated(envelope, rng, digest), False


def _mutated(envelope, rng, digest):
    bad = copy.deepcopy(envelope)
    manifest = bad["snapshot"]["manifests"][0]
    submaps = manifest["submaps"]
    kind = rng.randrange(11)
    if submaps and kind == 0:
        rng.choice(submaps)["T_component_submap"][0][0] = 2.0  # not rigid
    elif submaps and kind == 1:
        target = rng.choice(submaps)
        target["chunks"].append(copy.deepcopy(target["chunks"][0]))
    elif submaps and kind == 2:
        manifest["tombstones"].append(f"{stable_id(submaps[0]['submap_id'])}:gone")
    elif kind == 3:
        manifest["geometry_revision"] = "0" * 64
    elif submaps and kind == 4:
        rng.choice(submaps)["submap_id"]["session_id"] = str(uuid4())
    elif kind == 5:
        bad["snapshot"]["snapshot_id"] = "f" * 64
        return bad
    elif submaps and kind == 6:
        rng.choice(submaps)["T_component_submap"][0][3] = 1  # an int
    elif submaps and kind == 8:
        # Equal by value, not by type (review #3): True == 1, 1.0 == 1.
        target = rng.choice(submaps)
        target["geometry_revision"] = target["geometry_revision"] == 1 or 2.0
    elif submaps and kind == 9:
        target = rng.choice(submaps)
        target["observed_at_ns"] = float(target["observed_at_ns"])
    elif submaps and kind == 10:
        bounds = rng.choice(submaps)["chunks"][0]["bounds"]
        bounds[0] = [int(v) if v == int(v) else v for v in bounds[0]]
    elif submaps:
        rng.choice(submaps)["unexpected"] = True
    bad["snapshot"]["snapshot_id"] = hashed(
        [{"schema": "swarmdeck.autonomy.v1", **m} for m in bad["snapshot"]["manifests"]]
    )
    return bad


def _outcome(normalize, envelope):
    try:
        return ("ok", normalize(copy.deepcopy(envelope)))
    except (KeyError, TypeError, ValueError) as exc:
        return (type(exc).__name__, str(exc))


def test_incremental_owner_state_equals_normalize_envelope():
    from swarmdeck_server.api.replica_components import _normalize_envelope
    from swarmdeck_server.api.replica_owner import OwnerState

    accepted = rejected = reference_parses = 0
    for seed in range(12):
        state = OwnerState()
        for envelope, valid in _owner_envelopes(seed):
            expected = _outcome(_normalize_envelope, envelope)
            assert _outcome(state.normalize, envelope) == expected
            accepted += expected[0] == "ok"
            rejected += expected[0] != "ok"
            assert valid is False or expected[0] == "ok"
        reference_parses += state.stats["reference_parses"]
    assert accepted > 300 and rejected > 100
    # Valid publications take the incremental path after the first one.
    assert reference_parses <= 12 + rejected


def _grown(envelope_count, *, move=False):
    """Two consecutive publications of one robot: one more submap, or all moved."""
    from tests.test_replica_stream_fixtures import Robot

    session = str(uuid4())
    robot = Robot("robot_0", session)
    run = robot_run_id(session, "robot_0", 0)
    robot.start_run(run)
    component = component_id_for_anchor(KeyframeId("robot_0", run, 0))
    robot.place(run, component, [1, 0], {component: ("robot_0", run, 0)})
    box = [[0.0, 0.0, 0.0], [1.0, 1.0, 0.5]]

    def add(seq):
        robot.submaps[f"robot_0/{run}/submap/{seq}"] = (
            {
                "submap_id": f"robot_0/{run}/submap/{seq}",
                "geometry_revision": 1,
                "observed_at_ns": seq,
                "resolution_m": 0.2,
                "bounds": box,
                "chunks": [
                    {
                        "sha256": f"{seq:064x}",
                        "encoding": "application/vnd.swarmdeck.xyzrgba-f32-u8.v1",
                        "size_bytes": 80,
                        "point_count": 4,
                        "bounds": box,
                    }
                ],
            },
            [
                [1.0, 0.0, 0.0, float(seq)],
                [0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ],
        )

    labels = {f"{seq:064x}": f"{seq:064x}" for seq in range(envelope_count + 1)}
    for seq in range(envelope_count):
        add(seq)
    first = robot.envelope(1, labels)
    if move:
        for sid, (g, T) in list(robot.submaps.items()):
            robot.submaps[sid] = (g, [[*T[0][:3], T[0][3] + 0.01], *T[1:]])
    else:
        add(envelope_count)
    return first, robot.envelope(2, labels)


def test_publication_adding_one_submap_normalizes_one_submap(monkeypatch):
    from swarmdeck_server.api import replica_owner
    from swarmdeck_server.api.replica_components import _normalize_envelope

    first, second = _grown(200)
    state = replica_owner.OwnerState()
    state.normalize(first)
    calls = []
    original = replica_owner._submap
    monkeypatch.setattr(
        replica_owner, "_submap", lambda value: calls.append(value) or original(value)
    )
    assert state.normalize(second) == _normalize_envelope(second)
    assert len(calls) == 1 and state.stats["reference_parses"] == 0


def test_pose_only_publication_normalizes_no_submap(monkeypatch):
    from swarmdeck_server.api import replica_owner
    from swarmdeck_server.api.replica_components import _normalize_envelope

    first, second = _grown(200, move=True)
    state = replica_owner.OwnerState()
    state.normalize(first)
    calls = []
    monkeypatch.setattr(replica_owner, "_submap", lambda value: calls.append(value))
    assert state.normalize(second) == _normalize_envelope(second)
    assert calls == [] and state.stats["pose_updates_checked"] == 200


def test_cached_geometry_is_compared_by_type_as_well_as_value():
    """Review #3: a cached ``geometry_revision: 1`` must not accept ``True``."""
    from swarmdeck_server.api.replica_components import _normalize_envelope
    from swarmdeck_server.api.replica_owner import OwnerState

    first, _ = _grown(3)
    state = OwnerState()
    state.normalize(first)
    bad = copy.deepcopy(first)
    bad["revision"] = 2
    bad["snapshot"]["manifests"][0]["submaps"][0]["geometry_revision"] = True
    bad["snapshot"]["snapshot_id"] = hashed(
        [{"schema": "swarmdeck.autonomy.v1", **m} for m in bad["snapshot"]["manifests"]]
    )
    expected = _outcome(_normalize_envelope, bad)
    assert expected[0] == "ValueError"
    assert _outcome(state.normalize, bad) == expected


def test_journal_normalisation_equals_normalize_envelope(tmp_path):
    """Deltas through the store: the journal path, with invalid mutations."""
    import random

    from autonomy.replication import ReplicaClient
    from swarmdeck_server.api.replica_components import _normalize_envelope
    from swarmdeck_server.api.replica_owner import OwnerState

    journal = rejected = 0
    for seed in range(20):
        rng = random.Random(seed)
        store = ReplicaStore(tmp_path / f"journal-{seed}")
        state = OwnerState()
        previous = None
        for envelope, _valid in _owner_envelopes(seed, steps=30):
            if previous is not None and rng.random() < 0.3:
                envelope = _aliased(envelope, rng)
            wire = envelope
            if previous is not None:
                wire = ReplicaClient._delta(previous, envelope) or envelope
            for chunk in envelope["chunks"]:
                store.put_chunk(*_payload_of(chunk))
            try:
                store.publish(wire)
            except (KeyError, TypeError, ValueError):
                continue
            revision, stored = store.current("robot_0", envelope["session_id"])
            changes = None
            if state.basis is not None and state.basis[0] == stored["run_id"]:
                changes = store.changes("robot_0", stored["session_id"], state.basis[1])
            verified = store.snapshot_verified(
                "robot_0",
                stored["session_id"],
                revision,
                stored["snapshot"]["snapshot_id"],
            )
            expected = _outcome(_normalize_envelope, stored)
            got = _outcome(
                lambda value: state.normalize(
                    value, snapshot_verified=verified, changes=changes
                ),
                stored,
            )
            assert got == expected
            rejected += expected[0] != "ok"
            previous = envelope if expected[0] == "ok" else previous
            if expected[0] != "ok":
                break  # the robot resyncs; the history ends here
        journal += state.stats["journal_parses"]
        store.close()
    assert journal >= 60 and rejected >= 10


def _aliased(envelope, rng):
    """A resealed publication differing from a valid one only by value types."""
    bad = copy.deepcopy(envelope)
    submaps = bad["snapshot"]["manifests"][0]["submaps"]
    if not submaps:
        return envelope
    target = rng.choice(submaps)
    kind = rng.randrange(3)
    if kind == 0:
        target["geometry_revision"] = target["geometry_revision"] == 1 or 2.0
    elif kind == 1:
        target["T_component_submap"][0][3] = int(target["T_component_submap"][0][3])
    else:
        target["observed_at_ns"] = float(target["observed_at_ns"])
    bad["snapshot"]["snapshot_id"] = hashed(
        [{"schema": "swarmdeck.autonomy.v1", **m} for m in bad["snapshot"]["manifests"]]
    )
    return bad


_PAYLOADS: dict[str, bytes] = {}


def _payload_of(chunk):
    """The stored bytes of a chunk ``_owner_envelopes`` made."""
    return chunk["sha256"], _PAYLOADS[chunk["sha256"]]


def test_batch_transform_validation_matches_validate_se3():
    """E6: the vectorised check accepts and rejects exactly as validate_se3."""
    import numpy as np

    from autonomy.contracts import validate_se3
    from swarmdeck_server.api.replica_owner import _validated_se3

    rng = np.random.default_rng(11)
    cases = []
    for _ in range(3000):
        q = rng.normal(size=4)
        q /= np.linalg.norm(q)
        w, x, y, z = q
        R = np.array(
            [
                [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
            ]
        )
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = R, rng.uniform(-50, 50, 3)
        kind = rng.integers(8)
        scale = 10.0 ** rng.uniform(-8, -3)
        if kind == 1:  # near the orthonormality tolerance
            T[rng.integers(3), rng.integers(3)] += (
                rng.choice([-1, 1]) * 5e-6 * rng.uniform(0.9, 1.1)
            )
        elif kind == 2:
            T[:3, :3] += rng.normal(scale=scale, size=(3, 3))
        elif kind == 3:  # a reflection
            T[:3, 0] *= -1
        elif kind == 4:  # the homogeneous row, near its tolerance
            T[3, rng.integers(4)] += rng.choice([-1, 1]) * 1e-9 * rng.uniform(0.5, 1.5)
        elif kind == 5:
            T[rng.integers(4), rng.integers(4)] = rng.choice([np.nan, np.inf])
        elif kind == 6:
            T[:3, :3] *= 1 + rng.choice([-1, 1]) * 5e-6 * rng.uniform(0.5, 1.5)
        cases.append([[float(v) for v in row] for row in T])

    def reference(raw):
        try:
            return validate_se3(raw, "T_component_submap")
        except ValueError as exc:
            return str(exc)

    def batched(raw):
        try:
            return _validated_se3([raw])[0]
        except ValueError as exc:
            return str(exc)

    outcomes = [reference(raw) for raw in cases]
    assert [batched(raw) for raw in cases] == outcomes
    accepted = [raw for raw, out in zip(cases, outcomes) if not isinstance(out, str)]
    assert _validated_se3(accepted) == [o for o in outcomes if not isinstance(o, str)]
    assert 500 < len(accepted) < len(cases)


def test_journal_normalisation_with_two_writers_equals_the_reference(tmp_path):
    """Round 2 #3: a pose update written by another store process between
    this process's deltas must not be missed by the journal path."""
    from autonomy.replication import ReplicaClient
    from swarmdeck_server.api.replica_components import _normalize_envelope
    from swarmdeck_server.api.replica_owner import OwnerState
    from tests.test_replica_stream_fixtures import Robot, payload

    session = str(uuid4())
    robot = Robot("robot_0", session)
    run = robot_run_id(session, "robot_0", 0)
    robot.start_run(run)
    component = component_id_for_anchor(KeyframeId("robot_0", run, 0))
    robot.place(run, component, [1, 0], {component: ("robot_0", run, 0)})
    labels, box = {}, [[0.0, 0.0, 0.0], [1.0, 1.0, 0.5]]

    def add(seq):
        label = f"two-writers-{seq}"
        labels[label] = hashlib.sha256(payload(label)).hexdigest()
        _PAYLOADS[labels[label]] = payload(label)
        robot.submaps[f"robot_0/{run}/submap/{seq}"] = (
            {
                "submap_id": f"robot_0/{run}/submap/{seq}",
                "geometry_revision": 1,
                "observed_at_ns": seq,
                "resolution_m": 0.2,
                "bounds": box,
                "chunks": [
                    {
                        "sha256": label,
                        "encoding": "application/vnd.swarmdeck.xyzrgba-f32-u8.v1",
                        "size_bytes": 80,
                        "point_count": 4,
                        "bounds": box,
                    }
                ],
            },
            [
                [1.0, 0.0, 0.0, float(seq)],
                [0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ],
        )

    first, second = ReplicaStore(tmp_path / "s"), ReplicaStore(tmp_path / "s")
    try:
        add(0)
        add(1)
        envelopes = [robot.envelope(1, labels)]
        for chunk in envelopes[0]["chunks"]:
            first.put_chunk(*_payload_of(chunk))
        assert first.publish(envelopes[0])
        state = OwnerState()
        state.normalize(first.current("robot_0", session)[1])
        writers = [first, second, first]
        for revision, writer in zip((2, 3, 4), writers):
            if revision == 3:  # the other process moves submap 0
                geometry, _ = robot.submaps[f"robot_0/{run}/submap/0"]
                robot.submaps[f"robot_0/{run}/submap/0"] = (
                    geometry,
                    [
                        [1.0, 0.0, 0.0, 7.0],
                        [0.0, 1.0, 0.0, 0.0],
                        [0.0, 0.0, 1.0, 0.0],
                        [0.0, 0.0, 0.0, 1.0],
                    ],
                )
            else:
                add(revision)
            envelopes.append(robot.envelope(revision, labels))
            for chunk in envelopes[-1]["chunks"]:
                writer.put_chunk(*_payload_of(chunk))
            assert writer.publish(ReplicaClient._delta(envelopes[-2], envelopes[-1]))
        stored = first.current("robot_0", session)[1]
        changes = first.changes("robot_0", session, state.basis[1])
        got = state.normalize(stored, changes=changes)
        assert got == _normalize_envelope(copy.deepcopy(stored))
        (moved,) = [
            value
            for _, value in got["components"][component]["submaps"]
            if value["submap_id"].endswith("/submap/0")
        ]
        assert moved["T_component_submap"][0][3] == 7.0
    finally:
        first.close()
        second.close()
