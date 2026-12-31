"""The replica index follows owner authority across components (review C2)."""

from __future__ import annotations

import copy
import json
from uuid import uuid4

import pytest

from autonomy.replication import ReplicaStore
from swarmdeck_server.api import replica_index, replica_views
from swarmdeck_server.api.replica_components import ComponentCatalogue
from tests.test_replica_components import add_relay, peer, reseal, selected, stable_id


def test_owner_authority_transitions_update_every_consuming_assembly(
    tmp_path, monkeypatch
):
    """B relays A's submap in X; each change of A's authority reaches X's stream.

    After every step the stream client holds exactly the submaps the
    reference ``ComponentCatalogue`` assembles for X from the same store, and a
    group the reference cannot assemble answers 409 with the cursor kept.
    """
    from tests.test_replica_stream import reference_model

    session = str(uuid4())
    store = ReplicaStore(tmp_path / "replicas")
    monkeypatch.setattr(replica_views, "store", lambda: store)
    owner, owner_chunks = peer(tmp_path, "robot_0", session, order=[7, 0])
    relay, relay_chunks = peer(tmp_path, "robot_1", session, order=[7, 0])
    for name, body in (owner_chunks | relay_chunks).items():
        store.put_chunk(name, body)
    add_relay(relay, owner)
    relayed = stable_id(selected(owner)["submaps"][0]["submap_id"])
    component = selected(relay)["graph_revision"]["component_id"]
    index = replica_index.index_for(store)
    client = reference_model().StreamClient()

    def publish(envelope, revision):
        envelope = copy.deepcopy(envelope)
        envelope["revision"] = revision
        assert store.publish(envelope)

    def follow():
        """Catch the client up; the ids it holds, or the reference's error."""
        try:
            while True:
                page = index.stream_page(
                    session,
                    component,
                    cursor=client.cursor,
                    if_none_match=client.cursor,
                )
                if page.body is None:
                    break
                client.apply(json.loads(page.body))
        except (LookupError, ValueError) as exc:
            return type(exc).__name__
        return sorted(slot["submap_id"] for slot in client.slots.values())

    def reference():
        catalogue = ComponentCatalogue(
            store.snapshots(session), tombstones=store.tombstones(session)
        )
        try:
            group = catalogue.resolved(session, component)
        except (LookupError, ValueError) as exc:
            return type(exc).__name__
        return sorted(submap["submap_id"] for submap in group["submaps"])

    steps = []
    # 1. Only B publishes: its relay of A's submap is visible in X.
    publish(relay, 1)
    steps.append(("relay only", follow(), reference()))
    # 2. A publishes the submap directly in its own component Y: X hides it.
    publish(owner, 1)
    steps.append(("direct elsewhere", follow(), reference()))
    # 3. A's publication becomes invalid: X cannot vouch for the relay.
    broken = copy.deepcopy(owner)
    broken["snapshot"]["snapshot_id"] = "0" * 64
    publish(broken, 2)
    steps.append(("owner invalid", follow(), reference()))
    # 4. Valid again, still direct in Y: X recovers without the relay.
    publish(owner, 3)
    steps.append(("owner valid", follow(), reference()))
    # 5. A retracts the submap: the relay stays hidden (no resurrection).
    retracted = copy.deepcopy(owner)
    selected(retracted)["submaps"] = []
    reseal(retracted)
    publish(retracted, 4)
    steps.append(("owner retracted", follow(), reference()))
    # 6. A's run is retired: the relay of the retired run stays hidden.
    store.reserve_map_epoch("robot_0", session, 1)
    steps.append(("run retired", follow(), reference()))
    for name, got, want in steps:
        assert got == want, name
    visible = {name: relayed in got for name, got, _ in steps if got != "ValueError"}
    assert visible == {
        "relay only": True,
        "direct elsewhere": False,
        "owner valid": False,
        "owner retracted": False,
        "run retired": False,
    }
    assert steps[2][1] == "ValueError"
    store.close()


def test_an_evicted_stream_never_reuses_its_epoch(tmp_path, monkeypatch):
    """Review #2: rebuilt after eviction, a stream restarts at seq 1; an old
    cursor must get a reset bootstrap, never a 304 for changed content."""
    session = str(uuid4())
    store = ReplicaStore(tmp_path / "replicas")
    monkeypatch.setattr(replica_views, "store", lambda: store)
    monkeypatch.setattr(replica_index, "MAX_STREAMS", 1)
    components = {}
    for robot in ("robot_0", "robot_1"):
        source, chunks = peer(tmp_path, robot, session, order=[7, 0])
        for name, body in chunks.items():
            store.put_chunk(name, body)
        assert store.publish(source)
        components[robot] = (source, chunks)
    first = selected(components["robot_0"][0])["graph_revision"]["component_id"]
    other = selected(components["robot_1"][0])["graph_revision"]["component_id"]
    index = replica_index.ReplicaIndex(store)
    page = json.loads(index.stream_page(session, first).body)
    cursor = page["cursor"]
    index.stream_page(session, other)  # evicts the first stream
    # The first component changes geometry while its log is gone.
    source = copy.deepcopy(components["robot_0"][0])
    source["revision"] = 2
    selected(source)["submaps"][0]["T_component_submap"][0][3] = 5.0
    reseal(source)
    assert store.publish(source)
    again = index.stream_page(session, first, cursor=cursor, if_none_match=cursor)
    assert again.status == 200
    body = json.loads(again.body)
    assert body["reset"] is True and body["epoch"] != page["epoch"]
    store.close()


def test_returning_to_a_frame_starts_a_fresh_epoch(tmp_path, monkeypatch):
    """Review #2: the same frame revision twice is two epochs, not one."""
    session = str(uuid4())
    store = ReplicaStore(tmp_path / "replicas")
    monkeypatch.setattr(replica_views, "store", lambda: store)
    epochs = []
    for revision, order in ((1, [3, 0]), (2, [4, 1]), (3, [5, 0])):
        source, chunks = peer(
            tmp_path, "robot_0", session, order=order, revision=revision
        )
        for name, body in chunks.items():
            store.put_chunk(name, body)
        assert store.publish(source)
        component = selected(source)["graph_revision"]["component_id"]
        page = replica_index.index_for(store).stream_page(session, component)
        epochs.append(json.loads(page.body)["epoch"])
    assert len(set(epochs)) == 3  # optimizer 0, then 1, then 0 again
    store.close()


def test_an_owner_stream_ignores_other_robots_publications(tmp_path, monkeypatch):
    """Fix round 1 (2): robot_1 publishing costs robot_0's owner stream nothing."""
    session = str(uuid4())
    store = ReplicaStore(tmp_path / "replicas")
    monkeypatch.setattr(replica_views, "store", lambda: store)
    sources = {}
    for robot in ("robot_0", "robot_1"):
        source, chunks = peer(tmp_path, robot, session, order=[7, 0])
        for name, body in chunks.items():
            store.put_chunk(name, body)
        assert store.publish(source)
        sources[robot] = source
    component = selected(sources["robot_0"])["graph_revision"]["component_id"]
    index = replica_index.ReplicaIndex(store)
    log = index.refresh_stream(session, component, robot_id="robot_0").log
    diffed = log.stats.diff_visited
    other = copy.deepcopy(sources["robot_1"])
    other["revision"] = 2
    selected(other)["submaps"][0]["T_component_submap"][0][3] = 3.0
    reseal(other)
    assert store.publish(other)
    assert index.refresh_stream(session, component, robot_id="robot_0").log is log
    assert log.stats.diff_visited == diffed
    mine = copy.deepcopy(sources["robot_0"])
    mine["revision"] = 2
    selected(mine)["submaps"][0]["T_component_submap"][0][3] = 3.0
    reseal(mine)
    assert store.publish(mine)
    index.refresh_stream(session, component, robot_id="robot_0")
    assert log.stats.diff_visited > diffed
    store.close()


def test_incremental_composite_equals_a_fresh_composite(tmp_path, monkeypatch):
    """Fix round 1 (3): a composite that reuses unchanged members holds what
    an index built from scratch holds, through appends, moves, relays and a
    relay's owner appearing, at every step."""
    import random

    from tests.test_replica_components import add_relay
    from tests.test_replica_deployment_composite import (
        MapServiceStub,
        live_payload,
    )
    from tests.test_replica_stream import reference_model
    from autonomy.contracts import IDENTITY_SE3
    from swarmdeck_server.fleet.registry import Registry
    from unittest.mock import AsyncMock

    rng = random.Random(5)
    session = str(uuid4())
    store = ReplicaStore(tmp_path / "replicas")
    monkeypatch.setattr(replica_views, "store", lambda: store)
    monkeypatch.setenv("SWARMDECK_MISSION_ID", session)
    registry = Registry()
    monkeypatch.setattr(replica_views, "registry", registry)
    monkeypatch.setattr(
        replica_views,
        "map_service",
        MapServiceStub({f"robot_{i}": (5.0 * i, 0.0, 0.0, 0.0) for i in range(3)}),
    )
    sources, points = {}, {}

    def publish(robot, revision, relay_of=None):
        source, chunks = peer(
            tmp_path,
            robot,
            session,
            revision=revision,
            points=[[rng.uniform(0, 3), rng.uniform(0, 3), 0.0]],
        )
        if relay_of is not None:
            add_relay(source, sources[relay_of])
        for name, body in chunks.items():
            store.put_chunk(name, body)
        for name, body in points.get(relay_of, {}).items():
            store.put_chunk(name, body)
        assert store.publish(source)
        sources[robot], points[robot] = source, chunks
        component = selected(source)["graph_revision"]["component_id"]
        registry.hello(dict(robot_id=robot, capabilities=["navigate"]), AsyncMock())
        registry.update_state(
            dict(
                robot_id=robot,
                pose=dict(x=0, y=0),
                live_mapping=live_payload(robot, component, session, IDENTITY_SE3),
            )
        )

    publish("robot_0", 1)
    publish("robot_1", 1)
    component = f"deployment:{session}"
    index = replica_index.ReplicaIndex(store)
    client = reference_model().StreamClient()
    revisions = {"robot_0": 1, "robot_1": 1, "robot_2": 0}
    outcomes = set()
    for step in range(16):
        robot = rng.choice(["robot_0", "robot_1"] + (["robot_2"] if step > 3 else []))
        revisions[robot] += 1
        relay = "robot_2" if robot == "robot_1" and "robot_2" in sources else None
        if step in (10, 14):
            robot, relay = "robot_1", "robot_2"
            revisions[robot] += 1
        publish(robot, revisions[robot], relay_of=relay)
        if step == 12:
            # The relayed owner's publication becomes invalid: robot_1's
            # member, whose relay was hidden, must be recomputed too.
            broken = copy.deepcopy(sources["robot_2"])
            broken["revision"] = revisions["robot_2"] = revisions["robot_2"] + 1
            broken["snapshot"]["snapshot_id"] = "0" * 64
            assert store.publish(broken)
        placements = replica_views.deployment_placements(session)

        def follow(which, reader):
            try:
                while True:
                    page = which.stream_page(
                        session,
                        component,
                        placements=placements,
                        cursor=reader.cursor,
                        if_none_match=reader.cursor,
                    )
                    if page.body is None:
                        break
                    reader.apply(json.loads(page.body))
            except (KeyError, LookupError, ValueError) as exc:
                return type(exc).__name__
            return (
                sorted(
                    (v["submap_id"], tuple(ch["sha256"] for ch in v["chunks"]))
                    for v in reader.slots.values()
                ),
                sorted(reader.placements),
            )

        got = follow(index, client)
        want = follow(
            replica_index.ReplicaIndex(store), reference_model().StreamClient()
        )
        assert got == want, step
        outcomes.add(got if isinstance(got, str) else "ok")
    assert outcomes == {"ok", "KeyError"}
    store.close()


def _placed_fleet(tmp_path, monkeypatch, robots):
    """Robots publishing their own components, all placed, and a follower."""
    from unittest.mock import AsyncMock

    from autonomy.contracts import IDENTITY_SE3
    from swarmdeck_server.fleet.registry import Registry
    from tests.test_replica_deployment_composite import MapServiceStub, live_payload

    session = str(uuid4())
    store = ReplicaStore(tmp_path / "replicas")
    monkeypatch.setattr(replica_views, "store", lambda: store)
    monkeypatch.setenv("SWARMDECK_MISSION_ID", session)
    registry = Registry()
    monkeypatch.setattr(replica_views, "registry", registry)
    monkeypatch.setattr(
        replica_views,
        "map_service",
        MapServiceStub(
            {robot: (5.0 * i, 0.0, 0.0, 0.0) for i, robot in enumerate(robots)}
        ),
    )
    for robot in robots:
        source, chunks = peer(tmp_path, robot, session, order=[1, 0])
        for name, body in chunks.items():
            store.put_chunk(name, body)
        assert store.publish(source)
        component = selected(source)["graph_revision"]["component_id"]
        registry.hello(dict(robot_id=robot, capabilities=["navigate"]), AsyncMock())
        registry.update_state(
            dict(
                robot_id=robot,
                pose=dict(x=0, y=0),
                live_mapping=live_payload(robot, component, session, IDENTITY_SE3),
            )
        )
    return session, store


def _follow_composite(index, session, client):
    """What a client of the composite holds after catching up, or the error."""
    placements = replica_views.deployment_placements(session)
    try:
        while True:
            page = index.stream_page(
                session,
                f"deployment:{session}",
                placements=placements,
                cursor=client.cursor,
                if_none_match=client.cursor,
            )
            if page.body is None:
                break
            client.apply(json.loads(page.body))
    except (KeyError, LookupError, ValueError) as exc:
        return type(exc).__name__
    return sorted(p["robot_id"] for p in client.placements.values()), sorted(
        v["submap_id"] for v in client.slots.values()
    )


def test_a_member_whose_component_gains_a_publisher_leaves_the_composite(
    tmp_path, monkeypatch
):
    """Round 2 #1: warm members A, B, C; D publishes into A's component
    without A changing, then D's run is retired. The warm composite follows
    a fresh one at each step."""
    from tests.test_replica_stream import reference_model

    robots = ["robot_0", "robot_1", "robot_2"]
    session, store = _placed_fleet(tmp_path, monkeypatch, robots)
    index = replica_index.ReplicaIndex(store)
    client = reference_model().StreamClient()
    seen = []

    def check():
        got = _follow_composite(index, session, client)
        fresh = replica_index.ReplicaIndex(store)
        want = _follow_composite(fresh, session, reference_model().StreamClient())
        assert got == want
        seen.append(got)

    check()
    joiner, chunks = peer(
        tmp_path, "robot_3", session, anchor_robot="robot_0", order=[1, 0]
    )
    for name, body in chunks.items():
        store.put_chunk(name, body)
    assert store.publish(joiner)
    check()
    store.reserve_map_epoch("robot_3", session, 1)
    check()
    assert [placed for placed, _ in seen] == [robots, robots[1:], robots]
    store.close()


def test_a_warm_owner_stream_fails_with_the_session(tmp_path, monkeypatch):
    """Round 2 #2: after robot_0's owner stream is warm, robot_1 publishing
    one active id in two components fails the whole session, robot_0's owner
    stream included, as the catalogue does."""
    session = str(uuid4())
    store = ReplicaStore(tmp_path / "replicas")
    monkeypatch.setattr(replica_views, "store", lambda: store)
    owner, chunks = peer(tmp_path, "robot_0", session, order=[7, 0])
    other, other_chunks = peer(tmp_path, "robot_1", session, order=[7, 0])
    for name, body in (chunks | other_chunks).items():
        store.put_chunk(name, body)
    assert store.publish(owner) and store.publish(other)
    component = selected(owner)["graph_revision"]["component_id"]
    index = replica_index.ReplicaIndex(store)
    page = index.stream_page(session, component, robot_id="robot_0")
    cursor = json.loads(page.body)["cursor"]
    assert (
        index.stream_page(
            session, component, robot_id="robot_0", cursor=cursor, if_none_match=cursor
        ).status
        == 304
    )
    # robot_1 also publishes its own active submap in a second component.
    duplicate = copy.deepcopy(other)
    manifest = copy.deepcopy(selected(duplicate))
    manifest["graph_revision"] = dict(
        manifest["graph_revision"], component_id="component:elsewhere"
    )
    manifest["frame_id"] = "component_elsewhere"
    for submap in manifest["submaps"]:
        submap["pose_revision"] = manifest["graph_revision"]
    duplicate["snapshot"]["manifests"].append(manifest)
    duplicate["revision"] = 2
    reseal(duplicate)
    assert store.publish(duplicate)
    with pytest.raises(ValueError, match="repeated an active submap"):
        replica_views.current_catalogue(session)
    with pytest.raises(ValueError, match="repeated an active submap"):
        index.stream_page(
            session, component, robot_id="robot_0", cursor=cursor, if_none_match=cursor
        )
    store.close()


def test_a_tombstone_two_members_share_counts_once_in_the_budget(tmp_path, monkeypatch):
    """Round 2 #6: the composite's source budget counts unique tombstones,
    as the legacy composite view does."""
    from autonomy.map_epochs import robot_run_id

    from tests.test_replica_stream import reference_model

    robots = ["robot_0", "robot_1"]
    session, store = _placed_fleet(tmp_path, monkeypatch, robots)
    gone = f"robot_9/{robot_run_id(session, 'robot_9', 0)}/submap/0:retired"
    for robot in robots:
        source = copy.deepcopy(store.get(robot, session))
        selected(source)["tombstones"].append(gone)
        source["revision"] = 2
        reseal(source)
        assert store.publish(source)
    # Two submaps and one unique tombstone fit; counting it twice would not.
    monkeypatch.setattr(replica_views, "MAX_SOURCE_SUBMAPS", 3)
    view = replica_views.deployment_view(
        replica_views.current_catalogue(session),
        session,
        replica_views.deployment_placements(session),
    )
    assert view is not None and view["selected"]["tombstones"] == [gone]
    held = _follow_composite(
        replica_index.ReplicaIndex(store), session, reference_model().StreamClient()
    )
    assert held[0] == robots and len(held[1]) == 2
    store.close()
