"""The replica stream protocol (design section 1.3), against its reference model."""

from __future__ import annotations

import importlib.util
import json
from pathlib import Path
from uuid import uuid4

import pytest
from fastapi import FastAPI
from fastapi.testclient import TestClient

from autonomy.replication import ReplicaStore
from swarmdeck_server.api import map_routes, replica_views

from swarmdeck_server.api.replica_stream import (
    CursorError,
    RecordSource,
    StreamLog,
    parse_cursor,
)

from tests.test_replica_deployment_composite import setup  # noqa: F401 (fixture)

FIXTURES = Path(__file__).resolve().parent / "fixtures" / "replica_stream"


def reference_model():
    spec = importlib.util.spec_from_file_location(
        "replica_stream_reference", FIXTURES / "make_fixtures.py"
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class ReferenceDriven:
    """Two ``StreamLog``s fed the reference model's batches.

    ``log`` takes the index-level ops as they are (``StreamLog.apply``), so its
    pages must equal the model's. ``diffed`` only sees the desired state after
    each batch (``StreamLog.update``, the index's path), so a client following
    it must converge on that state.
    """

    def __init__(self, epoch="E1", session="s", component_id="deployment:s"):
        self.log = StreamLog(epoch, session_id=session, component_id=component_id)
        self.diffed = StreamLog(epoch, session_id=session, component_id=component_id)
        self.placements = {}
        self.records = {}

    def batch(self, header, ops):
        converted = []
        for op in ops:
            kind = op[0]
            if kind == "place":
                _, robot, run, component, order, T = op
                value = {
                    "robot_id": robot,
                    "run_id": run,
                    "component_id": component,
                    "solution_order": order,
                    "T_world_component": T,
                    "T_world_navigation": T,
                }
                self.placements[(robot, run)] = value
                converted.append(("place", (robot, run), value))
            elif kind == "unplace":
                del self.placements[(op[1], op[2])]
                self.records = {
                    sid: source
                    for sid, source in self.records.items()
                    if source.placement != (op[1], op[2])
                }
                converted.append(("unplace", (op[1], op[2])))
            elif kind == "upsert":
                _, robot, run, geometry, T, _radius = op
                source = RecordSource((robot, run), robot, geometry, T)
                self.records[geometry["submap_id"]] = source
                converted.append(("upsert", geometry["submap_id"], source))
            elif kind == "pose":
                source = self.records[op[1]]
                self.records[op[1]] = RecordSource(
                    source.placement, source.owner, source.value, op[2]
                )
                converted.append(("pose", op[1], op[2]))
            else:
                del self.records[op[1]]
                converted.append(("remove", op[1]))
        assert self.log.apply(header, converted)
        assert self.diffed.update(header, self.placements, self.records)

    def serve(self, cursor, max_records, if_none_match=None, log=None):
        page = (log or self.log).serve(cursor, max_records, if_none_match)
        body = None if page.body is None else json.loads(page.body)
        return page.status, page.cursor, body


class Recording:
    """Wraps the reference server so every batch also drives the real log."""

    def __init__(self, model, driven):
        self.model, self.driven = model, driven

    def __getattr__(self, name):
        return getattr(self.model, name)

    def batch(self, header, ops):
        self.model.batch(header, ops)
        self.driven.batch(header, ops)


def test_stream_matches_the_reference_model_on_random_histories(monkeypatch):
    model = reference_model()
    original_serve = model.serve
    compared = [0]
    driven = []

    def serve_both(server, cursor=None, max_records=512, if_none_match=None):
        expected = original_serve(server.model, cursor, max_records, if_none_match)
        got = server.driven.serve(cursor, max_records, if_none_match)
        assert got == expected
        compared[0] += 1
        return expected

    real_server = model.StreamServer

    def recording_server(epoch, *, session, component_id):
        driven.append(ReferenceDriven(epoch, session, component_id))
        return Recording(
            real_server(epoch, session=session, component_id=component_id),
            driven[-1],
        )

    monkeypatch.setattr(model, "serve", serve_both)
    monkeypatch.setattr(model, "StreamServer", recording_server)
    for seed in range(60):
        model.random_check(seed, steps=250)
        assert_diffed_log_converges(model, driven[-1])
    assert compared[0] > 5000


def assert_diffed_log_converges(model, driven):
    """A client of the state-diffing log ends holding the desired state."""
    client = model.StreamClient()
    for _ in range(10_000):
        status, _, page = driven.serve(client.cursor, 2, client.cursor, driven.diffed)
        if status == 304:
            break
        client.apply(page)
    assert status == 304
    assert {p["run_id"] for p in client.placements.values()} == {
        run for _, run in driven.placements
    }
    assert {v["submap_id"]: v["chunks"] for v in client.slots.values()} == {
        sid: source.value["chunks"] for sid, source in driven.records.items()
    }
    for value in client.slots.values():
        T = driven.records[value["submap_id"]].T
        assert abs(value["T"][3] - T[0][3]) < 0.02 + 1e-6


def test_reference_model_property_check():
    """``make_fixtures.py --check``: 300 random histories converge."""
    model = reference_model()
    for seed in range(300):
        model.random_check(seed)


@pytest.mark.parametrize(
    "cursor",
    [
        "",
        "E1",
        "E1.",
        "E1.01",
        "E1.x",
        "E-1.3",
        "E1.d2.5.2.4",
        "E1.b1.2",
        "E1." + "9" * 130,
    ],
)
def test_malformed_cursors_are_rejected(cursor):
    if cursor == "":
        assert parse_cursor(cursor) is None
        return
    with pytest.raises(CursorError):
        parse_cursor(cursor)


def test_cursor_from_another_epoch_gets_a_reset_bootstrap():
    driven = ReferenceDriven()
    model = reference_model()
    T = model.translation()
    geometry = {
        "submap_id": "robot_0/run/submap/0",
        "geometry_revision": 1,
        "observed_at_ns": 1,
        "resolution_m": 0.2,
        "bounds": [[0.0, 0.0, 0.0], [1.0, 1.0, 1.0]],
        "chunks": [],
    }
    driven.batch(
        {"n": 1},
        [
            ("place", "robot_0", "run", "c", [0, -1], T),
            ("upsert", "robot_0", "run", geometry, T, 1.0),
        ],
    )
    status, cursor, page = driven.serve("E0.7", 8)
    assert (status, page["reset"], page["complete"], cursor) == (
        200,
        True,
        True,
        "E1.1",
    )
    assert [record["slot"] for record in page["submaps"]] == [0]
    # A cursor ahead of the head cannot be served either: it bootstraps again.
    assert driven.serve("E1.9", 8)[2]["reset"] is True
    # Resumption: the new cursor is an ordinary delta cursor afterwards.
    assert driven.serve(cursor, 8, cursor)[0] == 304


def translation(x=0.0, y=0.0, z=0.0):
    return (
        (1.0, 0.0, 0.0, x),
        (0.0, 1.0, 0.0, y),
        (0.0, 0.0, 1.0, z),
        (0.0, 0.0, 0.0, 1.0),
    )


def geometry(n, *, observed=None, revision=1, chunk=None):
    return {
        "submap_id": f"robot_0/run/submap/{n}",
        "geometry_revision": revision,
        "observed_at_ns": n if observed is None else observed,
        "resolution_m": 0.2,
        "bounds": [[0.0, 0.0, 0.0], [1.0, 1.0, 1.0]],
        "chunks": [
            {
                "sha256": chunk or f"{n:064x}",
                "encoding": "application/vnd.swarmdeck.xyzrgba-f32-u8.v1",
                "size_bytes": 80,
                "point_count": 4,
                "bounds": [[0.0, 0.0, 0.0], [1.0, 1.0, 1.0]],
            }
        ],
    }


PLACE = ("robot_0", "run", "c")
PLACEMENT = {
    "robot_id": "robot_0",
    "run_id": "run",
    "component_id": "c",
    "solution_order": [1, 0],
    "T_world_component": translation(),
    "T_world_navigation": translation(),
}


class Desired:
    """The desired state of one stream, applied with ``StreamLog.update``."""

    def __init__(self):
        self.log = StreamLog("E1", session_id="s", component_id="c")
        self.placements = {PLACE: PLACEMENT}
        self.records = {}
        self.n = 0

    def set(self, n, T=None, **kwargs):
        value = geometry(n, **kwargs)
        self.records[value["submap_id"]] = RecordSource(
            PLACE, "robot_0", value, T or translation(float(n))
        )

    def move(self, n, T):
        source = self.records[f"robot_0/run/submap/{n}"]
        self.records[source.value["submap_id"]] = RecordSource(
            PLACE, "robot_0", source.value, T
        )

    def commit(self):
        self.n += 1
        return self.log.update({"n": self.n}, self.placements, self.records)

    def page(self, cursor=None, max_records=512, if_none_match=None):
        page = self.log.serve(cursor, max_records, if_none_match)
        return page, None if page.body is None else json.loads(page.body)


def catch_up(desired, client, max_records=512):
    bodies = []
    for _ in range(10_000):
        page, body = desired.page(client.cursor, max_records, client.cursor)
        if page.status == 304:
            return bodies
        client.apply(body)
        bodies.append(body)
    raise AssertionError("the stream never reached its head")


def test_delta_since_cursor_returns_only_the_changes():
    desired = Desired()
    for n in range(20):
        desired.set(n)
    desired.commit()
    _, first = desired.page()
    assert first["complete"] and len(first["submaps"]) == 20
    desired.set(20)
    desired.move(3, translation(3.5))
    desired.move(4, translation(4.001))  # below the tolerance
    del desired.records["robot_0/run/submap/7"]
    desired.commit()
    _, delta = desired.page(first["cursor"])
    model = reference_model()
    slot = {r["submap_id"].rsplit("/", 1)[1]: r["slot"] for r in first["submaps"]}
    assert [r["submap_id"] for r in delta["submaps"]] == ["robot_0/run/submap/20"]
    assert [r["slot"] for r in delta["submaps"]] == [20]
    assert sorted(model.decode_transforms(delta["transforms"])) == [slot["3"], 20]
    assert delta["removed"] == [slot["7"]] and delta["placements"] == []
    assert delta["cursor"] == "E1.2" and delta["complete"] and not delta["reset"]


def test_unchanged_stream_answers_304_without_encoding(monkeypatch):
    desired = Desired()
    for n in range(50):
        desired.set(n)
    desired.commit()
    _, body = desired.page()
    renders = []
    original = StreamLog._render
    monkeypatch.setattr(
        StreamLog, "_render", lambda *args: renders.append(args) or original(*args)
    )
    for _ in range(10):
        # The same desired state again: no batch, no new head.
        assert not desired.log.update({"n": 1}, desired.placements, desired.records)
        page, _ = desired.page(body["cursor"], 512, body["cursor"])
        assert (page.status, page.cursor, page.body) == (304, "E1.1", None)
    assert renders == []
    # Without If-None-Match the same cursor gets an empty 200.
    page, empty = desired.page(body["cursor"])
    assert page.status == 200 and empty["submaps"] == [] and empty["complete"]


def test_record_fragments_equal_canonical_json():
    desired = Desired()
    for n in range(5):
        desired.set(n)
    desired.commit()
    _, body = desired.page()
    for record in body["submaps"]:
        fragment = desired.log._fragment(record["slot"])
        assert fragment == json.dumps(record, separators=(",", ":")).encode()


def test_bootstrap_is_newest_first_and_loses_nothing_under_concurrent_publications():
    import random

    model = reference_model()
    for seed in range(40):
        rng = random.Random(seed)
        desired = Desired()
        for n in range(30):
            desired.set(n, observed=rng.randint(0, 50))
        desired.commit()
        client = model.StreamClient()
        page, body = desired.page(None, 4)
        observed = [(r["observed_at_ns"], r["slot"]) for r in body["submaps"]]
        assert observed == sorted(observed, reverse=True)
        client.apply(body)
        next_n = 30
        while not body["complete"] or body["cursor"] != f"E1.{desired.log.head}":
            for _ in range(rng.randint(0, 3)):
                choice = rng.random()
                ids = sorted(desired.records)
                if choice < 0.3:
                    desired.set(next_n, observed=rng.randint(0, 80))
                    next_n += 1
                elif choice < 0.5 and ids:
                    n = int(rng.choice(ids).rsplit("/", 1)[1])
                    desired.set(n, observed=rng.randint(0, 80), revision=2, chunk=None)
                elif choice < 0.8 and ids:
                    n = int(rng.choice(ids).rsplit("/", 1)[1])
                    desired.move(n, translation(rng.uniform(0, 40)))
                elif ids:
                    del desired.records[rng.choice(ids)]
            desired.commit()
            page, body = desired.page(client.cursor, rng.randint(1, 5), client.cursor)
            if page.status == 304:
                break
            client.apply(body)
        catch_up(desired, client, 3)
        assert {v["submap_id"] for v in client.slots.values()} == set(desired.records)
        for value in client.slots.values():
            source = desired.records[value["submap_id"]]
            assert value["observed_at_ns"] == source.value["observed_at_ns"]
            assert abs(value["T"][3] - source.T[0][3]) < 0.02 + 1e-5


def test_a_paged_pass_keeps_its_base_so_no_record_arrives_transform_only_unseen():
    model = reference_model()
    desired = Desired()
    desired.set(0)
    desired.commit()
    client = model.StreamClient()
    catch_up(desired, client)
    desired.set(1)  # A, slot 1
    desired.commit()
    desired.set(2)  # B, slot 2
    desired.commit()
    desired.move(1, translation(1.5))  # A moves after B was added
    desired.commit()
    page, body = desired.page(client.cursor, 1, client.cursor)
    assert [r["slot"] for r in body["submaps"]] == [1]  # A arrives in full
    client.apply(body)
    # Mid-pass: B's geometry is replaced and A moves again.
    desired.set(2, revision=2, chunk="f" * 64)
    desired.move(1, translation(1.9))
    desired.commit()
    seen = []
    while True:
        page, body = desired.page(client.cursor, 1, client.cursor)
        if page.status == 304:
            break
        # StreamClient.apply raises on I1-I3: a transform for a slot it does
        # not hold after the page's records is a protocol error.
        client.apply(body)
        seen.append(body)
    assert client.slots[2]["chunks"][0]["sha256"] == "f" * 64
    assert abs(client.slots[1]["T"][3] - 1.9) < 1e-6
    assert all(
        page["transforms"] or page["submaps"] or page["complete"] for page in seen
    )


def big_geometry(n, chunks=40):
    value = geometry(n)
    value["chunks"] = [
        dict(value["chunks"][0], sha256=f"{n:032x}{c:032x}") for c in range(chunks)
    ]
    return value


def entries_of(body, model):
    carried = {r["placement"] for r in body["submaps"]}
    pose_only = set(model.decode_transforms(body["transforms"])) - {
        r["slot"] for r in body["submaps"]
    }
    upserts = [p for p in body["placements"] if p["index"] not in carried]
    return (
        len(upserts)
        + len(body["removed_placements"])
        + len(body["removed"])
        + len(body["submaps"])
        + len(pose_only)
    )


def test_every_entry_kind_counts_toward_max_records_and_the_byte_cap():
    model = reference_model()
    log = StreamLog("E1", session_id="s", component_id="c")
    placements = {
        (f"robot_{i}", "run", "c"): dict(PLACEMENT, robot_id=f"robot_{i}")
        for i in range(3)
    }
    records = {}
    for n in range(2000):
        value = big_geometry(n, chunks=1 if n % 2 else 40)
        records[value["submap_id"]] = RecordSource(
            (f"robot_{n % 3}", "run", "c"), "robot_0", value, translation(float(n))
        )
    log.update({"n": 1}, placements, records)
    # A bootstrap of large records is cut by the byte cap before max_records.
    client = model.StreamClient()
    page = log.serve(None, 4096)
    assert (
        len(page.body) <= 256 * 1024 + 8 * 1024
        and not json.loads(page.body)["complete"]
    )
    while page.status == 200:
        client.apply(json.loads(page.body))
        page = log.serve(client.cursor, 4096, client.cursor)
    # Reconnect after a mass retirement and three placement moves.
    cursor = client.cursor
    moved = {
        key: dict(value, T_world_component=translation(9.0))
        for key, value in placements.items()
    }
    log.update({"n": 2}, moved, {})
    pages = 0
    while True:
        page = log.serve(cursor, 7, cursor)
        if page.status == 304:
            break
        body = json.loads(page.body)
        assert entries_of(body, model) <= 7 and len(page.body) <= 256 * 1024
        client.apply(body)
        cursor, pages = body["cursor"], pages + 1
    assert pages == (2000 + 3 + 6) // 7
    assert client.slots == {} and len(client.placements) == 3


def test_page_selection_visits_only_changed_keys():
    desired = Desired()
    for n in range(10_000):
        desired.set(n)
    desired.commit()
    client = reference_model().StreamClient()
    catch_up(desired, client, 4096)
    for n in (5, 500, 5000):
        desired.move(n, translation(n + 1.0))
    desired.commit()
    stats = desired.log.stats
    visited = stats.records_visited
    page, body = desired.page(client.cursor, 1, client.cursor)
    plan = desired.log._plans[1]
    while page.status == 200:
        assert stats.records_visited - visited <= 3
        visited = stats.records_visited
        client.apply(body)
        page, body = desired.page(client.cursor, 1, client.cursor)
    # The pass was planned once and extended, not re-sorted per page.
    assert desired.log._plans[1][1] is plan[1]


def test_pose_changes_below_tolerance_are_not_sent_and_drift_stays_bounded():
    import random

    from swarmdeck_server.api.replica_stream import displacement_bound

    rng = random.Random(3)
    desired = Desired()
    for n in range(20):
        desired.set(n, T=translation())
    desired.commit()
    client = reference_model().StreamClient()
    catch_up(desired, client)
    walk = {n: [0.0, 0.0, 0.0] for n in range(20)}
    model, sent = reference_model(), 0
    for _ in range(200):
        for n in rng.sample(range(20), 5):
            walk[n] = [v + rng.uniform(-0.008, 0.008) for v in walk[n]]
            desired.move(n, translation(*walk[n]))
        desired.commit()
        for record in desired.log.records.values():
            bound = displacement_bound(record.pub, record.src, record.radius)
            assert bound < 0.02
        for body in catch_up(desired, client):
            sent += len(model.decode_transforms(body["transforms"]))
        for value in client.slots.values():
            assert (
                abs(value["T"][3] - walk[int(value["submap_id"].rsplit("/", 1)[1])][0])
                < 0.02
            )
    # 1000 moves of at most 8 mm; only those that crossed 2 cm were sent.
    assert 0 < sent < 400


STREAM = "/api/autonomy/replicas/components/stream/{session}"


def stream_get(client, session, component_id, cursor=None, **params):
    headers = {"If-None-Match": f'"{cursor}"'} if cursor else {}
    if cursor:
        params["cursor"] = cursor
    return client.get(
        STREAM.format(session=session),
        params={"component_id": component_id, **params},
        headers=headers,
    )


def test_member_run_reset_removes_its_placement_without_a_reset(setup, tmp_path):
    from tests.test_replica_components import peer
    from tests.test_replica_deployment_composite import composite_id, live_payload

    client, session, store = setup["client"], setup["session"], setup["store"]
    first = stream_get(client, session, composite_id(session)).json()
    assert first["reset"] and first["complete"]
    by_robot = {p["robot_id"]: p["index"] for p in first["placements"]}
    assert sorted(by_robot) == ["robot_0", "robot_1"]
    # robot_1 resets its map: a new run, a new component.
    source, chunks = peer(tmp_path, "robot_1", session, map_epoch=1)
    for name, raw in chunks.items():
        store.put_chunk(name, raw)
    assert store.publish(source)
    component = source["snapshot"]["manifests"][0]["graph_revision"]["component_id"]
    setup["registry"].update_state(
        dict(
            robot_id="robot_1",
            live_mapping=live_payload("robot_1", component, session),
        )
    )
    delta = stream_get(client, session, composite_id(session), first["cursor"]).json()
    assert delta["reset"] is False
    assert delta["removed_placements"] == [by_robot["robot_1"]]
    (placement,) = delta["placements"]
    assert placement["robot_id"] == "robot_1" and placement["component_id"] == component
    assert placement["index"] == 2
    assert {r["owner"] for r in delta["submaps"]} == {"robot_1"}
    assert delta["removed"] == []  # implied by the placement removal


def test_syncing_merge_answers_409_and_keeps_the_cursor(tmp_path, monkeypatch):
    from tests.test_replica_components import peer, selected

    session = str(uuid4())
    store = ReplicaStore(tmp_path / "replicas")
    monkeypatch.setattr(replica_views, "store", lambda: store)

    def publish(robot, order, revision):
        source, chunks = peer(
            tmp_path,
            robot,
            session,
            anchor_robot="robot_0",
            order=order,
            revision=revision,
        )
        for name, raw in chunks.items():
            store.put_chunk(name, raw)
        assert store.publish(source)
        return selected(source)["graph_revision"]["component_id"]

    component = publish("robot_0", [1, 0], 1)
    app = FastAPI()
    app.include_router(replica_views.router)
    with TestClient(app) as client:
        first = stream_get(client, session, component).json()
        assert first["header"]["solution_order"] == [1, 0]
        (placement,) = first["placements"]
        assert placement["robot_id"] is None and placement["run_id"] is None
        publish("robot_1", [1, 1], 1)  # another optimizer: syncing
        response = stream_get(client, session, component, first["cursor"])
        assert response.status_code == 409
        assert response.json()["retry_ms"] == 2000
        publish("robot_1", [2, 0], 2)  # the same optimizer again
        response = stream_get(client, session, component, first["cursor"])
        assert response.status_code == 200
        body = response.json()
        assert body["reset"] is False and body["epoch"] == first["epoch"]
        assert {r["owner"] for r in body["submaps"]} == {"robot_1"}
        assert body["header"]["solution_orders"] == {
            "robot_0": [1, 0],
            "robot_1": [2, 0],
        }
    store.close()


def test_frame_change_of_a_real_component_starts_a_new_epoch(tmp_path, monkeypatch):
    from tests.test_replica_components import peer, selected

    session = str(uuid4())
    store = ReplicaStore(tmp_path / "replicas")
    monkeypatch.setattr(replica_views, "store", lambda: store)

    def publish(order, revision):
        source, chunks = peer(
            tmp_path, "robot_0", session, order=order, revision=revision
        )
        for name, raw in chunks.items():
            store.put_chunk(name, raw)
        assert store.publish(source)
        return selected(source)["graph_revision"]["component_id"]

    component = publish(None, 1)
    app = FastAPI()
    app.include_router(replica_views.router)
    with TestClient(app) as client:
        first = stream_get(client, session, component).json()
        assert first["header"]["solution_order"] is None
        publish([3, 0], 2)  # the pre-optimizer sentinel becomes a solution
        second = stream_get(client, session, component, first["cursor"]).json()
        assert second["reset"] and second["epoch"] != first["epoch"]
        assert second["header"]["frame_revision"] != first["header"]["frame_revision"]
        publish([4, 0], 3)  # the same optimizer's clock: header only
        third = stream_get(client, session, component, second["cursor"]).json()
        assert not third["reset"] and third["epoch"] == second["epoch"]
        assert third["header"]["solution_order"] == [4, 0]
        publish([5, 1], 4)  # another optimizer: a new frame
        fourth = stream_get(client, session, component, third["cursor"]).json()
        assert fourth["reset"] and fourth["epoch"] != third["epoch"]
        # reset_optimized_maps (a simulation reset) starts a new epoch too.
        map_routes.reset_optimized_maps()
        fifth = stream_get(client, session, component, fourth["cursor"]).json()
        assert fifth["reset"] and fifth["epoch"] != fourth["epoch"]
        # Owner scope: the robot's own submaps, on a placement it names.
        owner = stream_get(client, session, component, robot_id="robot_0").json()
        (placement,) = owner["placements"]
        assert placement["robot_id"] == "robot_0" and placement["run_id"]
        assert owner["robot_id"] == "robot_0" and len(owner["submaps"]) == 1
    store.close()


def test_status_stays_fast_while_stream_view_and_catalogue_render(setup, monkeypatch):
    import threading
    import time

    from swarmdeck_server.api import replica_stream
    from swarmdeck_server.api.app import app
    from tests.test_replica_deployment_composite import composite_id

    session = setup["session"]
    started = threading.Barrier(4)
    encode_json, render = replica_views.encode_json, replica_stream.StreamLog._render

    def slow(function):
        def wrapper(*args):
            try:
                started.wait(timeout=5)
            except threading.BrokenBarrierError:
                pass
            time.sleep(0.5)
            return function(*args)

        return wrapper

    monkeypatch.setattr(replica_views, "encode_json", slow(encode_json))
    monkeypatch.setattr(replica_stream.StreamLog, "_render", slow(render))
    with TestClient(app) as client:
        assert client.get("/api/map/status").status_code == 200  # warm
        requests = [
            lambda: stream_get(client, session, composite_id(session)),
            lambda: client.get(
                f"/api/autonomy/replicas/components/view/{session}",
                params={"component_id": composite_id(session)},
            ),
            lambda: client.get("/api/autonomy/replicas/components"),
        ]
        threads = [threading.Thread(target=request) for request in requests]
        for thread in threads:
            thread.start()
        started.wait(timeout=5)  # all three encoders are now sleeping
        elapsed = []
        for _ in range(5):
            begin = time.perf_counter()
            assert client.get("/api/map/status").status_code == 200
            elapsed.append(time.perf_counter() - begin)
        for thread in threads:
            thread.join()
    assert max(elapsed) < 0.05, elapsed


def test_a_cached_gzip_page_is_not_sent_to_an_identity_client(tmp_path, monkeypatch):
    """Review #10: gzip, then identity (and gzip;q=0), for the same page."""
    from tests.test_replica_components import peer, selected

    session = str(uuid4())
    store = ReplicaStore(tmp_path / "replicas")
    monkeypatch.setattr(replica_views, "store", lambda: store)
    source, chunks = peer(tmp_path, "robot_0", session, order=[1, 0])
    for name, raw in chunks.items():
        store.put_chunk(name, raw)
    assert store.publish(source)  # one record: a page over the 1 KB gzip floor
    component = selected(source)["graph_revision"]["component_id"]
    app = FastAPI()
    app.include_router(replica_views.router)
    path = STREAM.format(session=session)
    params = {"component_id": component}
    with TestClient(app) as client:
        zipped = client.get(path, params=params, headers={"Accept-Encoding": "gzip"})
        assert zipped.headers.get("Content-Encoding") == "gzip"
        for encoding in ("identity", "gzip;q=0", "br"):
            plain = client.get(
                path, params=params, headers={"Accept-Encoding": encoding}
            )
            assert "Content-Encoding" not in plain.headers, encoding
            assert plain.json() == zipped.json()
    store.close()


def test_composite_stream_rejects_conflicting_chunk_descriptors_like_the_view(
    setup, tmp_path
):
    """Review #9: members valid alone, one chunk hash with two descriptors."""
    from tests.test_replica_components import peer, reseal, selected
    from tests.test_replica_deployment_composite import composite_id

    client, session, store = setup["client"], setup["session"], setup["store"]
    view_path = f"/api/autonomy/replicas/components/view/{session}"
    params = {"component_id": composite_id(session)}
    assert stream_get(client, session, composite_id(session)).status_code == 200
    source, chunks = peer(tmp_path, "robot_1", session, revision=2)
    selected(source)["submaps"][0]["T_component_submap"][0][3] = -1.0
    selected(source)["submaps"][0]["chunks"][0]["bounds"][0][0] = -2.0
    reseal(source)
    for name, raw in chunks.items():
        store.put_chunk(name, raw)
    assert store.publish(source)
    view = client.get(view_path, params=params)
    stream = stream_get(client, session, composite_id(session))
    assert view.status_code == 409 and "conflicting descriptors" in view.json()["error"]
    assert stream.status_code == 409 and stream.json()["error"] == view.json()["error"]
