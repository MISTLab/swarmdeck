"""The deployment composite rasterized for the 2D map's optimized source."""

from __future__ import annotations

import asyncio
import hashlib
import json
import logging
import math
import threading
from io import BytesIO
from unittest.mock import AsyncMock
from uuid import uuid4

import numpy as np
import pytest
from fastapi.testclient import TestClient
from PIL import Image

from autonomy.contracts import IDENTITY_SE3
from autonomy.replication import ReplicaStore
from swarmdeck_server.api import (
    autonomy_routes,
    deployment_raster,
    map_routes,
    replica_live,
    replica_views,
)
from swarmdeck_server.fleet.registry import Registry
from swarmdeck_server.mapsvc import output
from swarmdeck_server.mapsvc.grid_meta import GridMeta
from tests.test_replica_components import peer
from tests.test_replica_deployment_composite import live_payload

# robot_0 sits at the world origin; robot_1's navigation frame is 10 m east,
# 5 m north and turned 90 degrees, so its floor patch along local +x must
# appear along world +y.
TRANSFORMS = {
    "robot_0": (0.0, 0.0, 0.0, 0.0),
    "robot_1": (10.0, 5.0, 0.0, math.pi / 2),
}


def floor_patch(x0, x1, y0, y1, step=0.05, z=0.0):
    xs = np.arange(x0, x1, step)
    ys = np.arange(y0, y1, step)
    grid = np.array([[x, y, z] for x in xs for y in ys])
    return grid


def wall(x, y, z0=0.3, z1=1.5):
    return np.array([[x, y, z] for z in np.arange(z0, z1, 0.1)])


ROBOT_0_POINTS = np.vstack([floor_patch(0.0, 1.0, 0.0, 1.0), wall(0.5, 0.5)])
ROBOT_1_POINTS = floor_patch(0.0, 1.0, 0.0, 0.2)


class MapServiceStub:
    def __init__(self, transforms):
        self._state_lock = threading.RLock()
        self.transforms = dict(transforms)


def publish_peer(store, tmp_path, robot_id, session, points, revision=1):
    source, chunks = peer(
        tmp_path, robot_id, session, revision=revision, points=points.tolist()
    )
    for name, raw in chunks.items():
        store.put_chunk(name, raw)
    assert store.publish(source)
    return source["snapshot"]["manifests"][0]["graph_revision"]["component_id"]


@pytest.fixture
def setup(tmp_path, monkeypatch):
    session = str(uuid4())
    store = ReplicaStore(tmp_path / "replicas")
    components = {
        "robot_0": publish_peer(store, tmp_path, "robot_0", session, ROBOT_0_POINTS),
        "robot_1": publish_peer(store, tmp_path, "robot_1", session, ROBOT_1_POINTS),
    }
    monkeypatch.setattr(replica_views, "store", lambda: store)
    monkeypatch.setattr(autonomy_routes, "store", lambda: store)

    monkeypatch.setenv("SWARMDECK_MISSION_ID", session)
    registry = Registry()
    sink = AsyncMock()
    for robot_id, component_id in components.items():
        registry.hello(
            dict(robot_id=robot_id, capabilities=["navigate", "plan_objective"]), sink
        )
        registry.update_state(
            dict(
                robot_id=robot_id,
                pose=dict(x=1, y=1),
                live_mapping=live_payload(
                    robot_id, component_id, session, IDENTITY_SE3
                ),
            )
        )
    monkeypatch.setattr(replica_views, "registry", registry)
    monkeypatch.setattr(replica_live, "registry", registry)
    map_service = MapServiceStub(TRANSFORMS)
    monkeypatch.setattr(replica_views, "map_service", map_service)
    monkeypatch.setattr(map_routes, "_optimized", {})

    refresher = deployment_raster.DeploymentRasterRefresher()
    yield dict(
        session=session,
        store=store,
        registry=registry,
        map_service=map_service,
        components=components,
        refresher=refresher,
        tmp_path=tmp_path,
    )
    store.close()


def scope_of(session):
    return f"deployment:{session}"


def placements(session):
    return replica_views.deployment_placements(session)


def cell_at(meta, cells, x, y):
    col = int(math.floor((x - meta.origin_x) / meta.resolution))
    row = int(math.floor((y - meta.origin_y) / meta.resolution))
    return int(cells[row, col])


def expected_transforms():
    return {
        robot_id: {"x": x, "y": y, "yaw": yaw}
        for robot_id, (x, y, _z, yaw) in TRANSFORMS.items()
    }


@pytest.mark.parametrize("catalogue_view", [False, True])
def test_replica_view_preserves_physical_sensor_ray_origin(tmp_path, catalogue_view):
    from autonomy.mapping import decode_chunk_points
    from swarmdeck_server.mapsvc.keyframe_raster import composite_world_points
    from tests.test_replica_components import reseal

    source, chunks = peer(tmp_path, "robot_0", str(uuid4()))
    submap = source["snapshot"]["manifests"][0]["submaps"][0]
    submap["sensor_origins"] = [[0.5, 0.0, 1.2]]
    submap["T_component_submap"] = [
        [0.0, -1.0, 0.0, 4.0],
        [1.0, 0.0, 0.0, 5.0],
        [0.0, 0.0, 1.0, -3.0],
        [0.0, 0.0, 0.0, 1.0],
    ]
    source = reseal(source)
    if catalogue_view:
        from swarmdeck_server.api.replica_components import ComponentCatalogue

        component_id = source["snapshot"]["manifests"][0]["graph_revision"][
            "component_id"
        ]
        view = ComponentCatalogue([source]).view(source["session_id"], component_id)
    else:
        view = replica_views.build_view(source)
    points, rays = composite_world_points(
        view,
        lambda chunk: decode_chunk_points(chunks[chunk["sha256"]], chunk["encoding"]),
        max_points=100,
    )
    np.testing.assert_allclose(points, [[4, 6, -3]])
    np.testing.assert_allclose(rays["origins"], [[4, 5.5, -1.8]])


def test_refresh_writes_the_scope_with_member_robots_and_world_navigation(setup):
    session, refresher = setup["session"], setup["refresher"]
    report = refresher.refresh(session, placements(session))
    assert report["status"] == "built"
    assert report["robots"] == ["robot_0", "robot_1"]
    assert report["missing_chunks"] == 0
    meta, cells, robots, transforms = map_routes._optimized[scope_of(session)]
    assert robots == ("robot_0", "robot_1")
    for robot_id, pose in expected_transforms().items():
        assert transforms[robot_id] == pytest.approx(pose)
    assert meta.resolution == 0.2
    assert cells.dtype == np.int8
    assert cells.shape == (meta.height, meta.width)
    # robot_0's floor is free, its wall occupied, the gap between robots unknown.
    assert cell_at(meta, cells, 0.1, 0.1) == 0
    assert cell_at(meta, cells, 0.5, 0.5) == 100
    assert cell_at(meta, cells, 5.0, 2.5) == -1
    # robot_1's floor along local +x lies along world +y from (10, 5): the
    # placement is T_world_navigation, the transform the 2D map applies to
    # that robot's telemetry.
    assert cell_at(meta, cells, 9.9, 5.5) == 0
    assert cell_at(meta, cells, 9.9, 5.9) == 0
    assert cell_at(meta, cells, 10.5, 5.1) == -1
    assert cell_at(meta, cells, 9.9, 4.5) == -1


def test_each_robot_own_component_is_rasterized_in_its_frame_beside_the_fleet(setup):
    # The 2D local view shows the map a robot navigates: its own component,
    # in its own frame, so a Bistro kerb it refused is where it saw it, not
    # where the surveyed placement puts it. The transform header is that
    # robot's live T_component_navigation; the fleet raster stays.
    session, refresher, registry = (
        setup["session"],
        setup["refresher"],
        setup["registry"],
    )
    shift = [
        [1.0, 0.0, 0.0, 2.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]
    registry.update_state(
        dict(
            robot_id="robot_1",
            pose=dict(x=1, y=1),
            live_mapping=live_payload(
                "robot_1", setup["components"]["robot_1"], session, shift
            ),
        )
    )
    frames = deployment_raster.component_frames(session)
    report = refresher.refresh(session, placements(session), frames)
    assert report["status"] == "built"
    assert report["robot_rasters"] == {"robot_0": "built", "robot_1": "built"}
    assert scope_of(session) in map_routes._optimized
    meta, cells, robots, transforms = map_routes._optimized["robot:robot_1"]
    assert robots == ("robot_1",)
    assert transforms == {"robot_1": {"x": 2.0, "y": 0.0, "yaw": 0.0}}
    # robot_1's 1 m by 0.2 m floor patch lies at its own origin, unplaced;
    # the margin above it is unknown.
    assert cell_at(meta, cells, 0.5, 0.1) == 0
    assert (
        cell_at(meta, cells, 0.5, meta.origin_y + meta.resolution * (meta.height - 1))
        == -1
    )
    # Unchanged sources are not rebuilt; a retired mission drops every scope.
    again = refresher.refresh(session, placements(session), frames)
    assert again["robot_rasters"] == {"robot_0": "unchanged", "robot_1": "unchanged"}
    assert set(refresher.refresh(None, {})["retired"]) >= {
        "robot:robot_0",
        "robot:robot_1",
        scope_of(session),
    }


def test_refresh_rebuilds_only_when_the_composite_changes(setup):
    session, refresher = setup["session"], setup["refresher"]
    assert refresher.refresh(session, placements(session))["status"] == "built"
    assert refresher.refresh(session, placements(session))["status"] == "unchanged"

    # A member republishes new geometry: the composite snapshot changes.
    publish_peer(
        setup["store"],
        setup["tmp_path"],
        "robot_1",
        session,
        floor_patch(0.0, 2.0, 0.0, 0.2),
        revision=2,
    )
    assert refresher.refresh(session, placements(session))["status"] == "built"
    meta, cells, _, _ = map_routes._optimized[scope_of(session)]
    assert cell_at(meta, cells, 9.9, 6.5) == 0

    # A member moves in the deployment frame: same geometry, new placement.
    setup["map_service"].transforms["robot_1"] = (10.0, 6.0, 0.0, math.pi / 2)
    assert refresher.refresh(session, placements(session))["status"] == "built"
    _, _, _, transforms = map_routes._optimized[scope_of(session)]
    assert transforms["robot_1"] == pytest.approx(
        {"x": 10.0, "y": 6.0, "yaw": math.pi / 2}
    )

    # A map reset cleared the store: rebuild although nothing changed.
    map_routes.reset_optimized_maps()
    assert refresher.refresh(session, placements(session))["status"] == "built"


def test_scope_survives_a_missing_composite_and_retires_with_the_mission(setup):
    session, refresher, registry = (
        setup["session"],
        setup["refresher"],
        setup["registry"],
    )
    assert refresher.refresh(session, placements(session))["status"] == "built"
    # A member without live authority leaves fewer than two placed robots.
    registry.update_state(dict(robot_id="robot_1", pose=dict(x=1, y=1)))
    report = refresher.refresh(session, placements(session))
    assert report["status"] == "no composite"
    assert scope_of(session) in map_routes._optimized

    other = str(uuid4())
    report = refresher.refresh(other, {})
    assert report["retired"] == [scope_of(session)]
    assert scope_of(session) not in map_routes._optimized
    assert refresher.refresh(None, {})["status"] == "no mission"


def test_a_verified_merge_is_rasterized_under_its_component_id(setup, tmp_path):
    # Inter-robot closures merged the two robots: both now publish one
    # component anchored at robot_0's first keyframe. That verified component
    # is the fleet map, under the back-end's own ``component:<id>`` name (the
    # 2D view ranks it first), placed in the component frame with each
    # robot's live T_component_navigation; the composite raster is retired.
    session, refresher, store = setup["session"], setup["refresher"], setup["store"]
    registry = setup["registry"]
    first = refresher.refresh(
        session, placements(session), deployment_raster.component_frames(session)
    )
    assert first["status"] == "built" and first["scope"] == scope_of(session)

    # Both robots republish one component anchored at robot_0's first
    # keyframe with the same accepted solution order, as a merge does.
    for robot_id, points, revision in (
        ("robot_0", ROBOT_0_POINTS, 2),
        ("robot_1", ROBOT_1_POINTS, 3),
    ):
        source, chunks = peer(
            tmp_path / f"merged-{robot_id}",
            robot_id,
            session,
            anchor_robot="robot_0",
            order=[7, 0],
            revision=revision,
            points=points.tolist(),
        )
        for name, raw in chunks.items():
            store.put_chunk(name, raw)
        assert store.publish(source)
    shared = source["snapshot"]["manifests"][0]["graph_revision"]["component_id"]
    assert shared == setup["components"]["robot_0"]
    shift = [
        [1.0, 0.0, 0.0, 4.0],
        [0.0, 1.0, 0.0, -1.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]
    for robot_id, transform in (("robot_0", IDENTITY_SE3), ("robot_1", shift)):
        payload = live_payload(robot_id, shared, session, transform)
        payload["solution_order"] = [7, 0]
        registry.update_state(
            dict(robot_id=robot_id, pose=dict(x=1, y=1), live_mapping=payload)
        )

    frames = deployment_raster.component_frames(session)
    assert frames["robot_1"][0] == shared
    report = refresher.refresh(session, placements(session), frames)
    assert report["status"] == "built"
    assert report["scope"] == shared and shared.startswith("component:")
    assert report["robots"] == ["robot_0", "robot_1"]
    assert report["retired"] == [scope_of(session)]
    meta, cells, robots, transforms = map_routes._optimized[shared]
    assert robots == ("robot_0", "robot_1")
    assert transforms["robot_0"] == {"x": 0.0, "y": 0.0, "yaw": 0.0}
    assert transforms["robot_1"] == {"x": 4.0, "y": -1.0, "yaw": 0.0}
    assert scope_of(session) not in map_routes._optimized
    # A verified shared frame does not make the Local view a fleet union.
    assert cell_at(meta, cells, 0.5, 0.5) == 100
    own_meta, own_cells, _, _ = map_routes._optimized["robot:robot_0"]
    assert cell_at(own_meta, own_cells, 0.5, 0.5) == 100
    own_meta, own_cells, _, _ = map_routes._optimized["robot:robot_1"]
    assert cell_at(own_meta, own_cells, 0.5, 0.5) == -1


def test_retire_server_scopes_keeps_only_selected_scope():
    meta = GridMeta(0.2, 2, 2, 0.0, 0.0)
    cells = np.zeros((2, 2), dtype=np.int8)
    scope = scope_of(str(uuid4()))
    map_routes.reset_optimized_maps()
    map_routes.publish_optimized_map(scope, meta, cells, ("robot_0",), None)
    map_routes.publish_optimized_map(
        "component:2", meta, cells, ("robot_1", "robot_2"), None
    )
    assert sorted(map_routes._optimized) == sorted([scope, "component:2"])
    assert map_routes.retire_server_scopes(keep="component:2") == [scope]
    assert map_routes.retire_server_scopes(keep=None) == ["component:2"]
    assert map_routes._optimized == {}
    assert map_routes.DEPLOYMENT_SCOPE_PREFIX == replica_views.DEPLOYMENT_PREFIX
    with pytest.raises(ValueError, match="outside"):
        map_routes.publish_optimized_map(
            scope, meta, cells, ("robot_0",), {"robot_9": {"x": 0, "y": 0, "yaw": 0}}
        )


def test_oversized_composite_is_skipped_with_one_warning(setup, caplog):
    session = setup["session"]
    refresher = deployment_raster.DeploymentRasterRefresher(max_points=1)
    with caplog.at_level(logging.WARNING, logger=deployment_raster.__name__):
        first = refresher.refresh(session, placements(session))
        second = refresher.refresh(session, placements(session))
    assert first["status"] == "skipped"
    assert "budget" in first["detail"]
    assert second["status"] == "skipped"
    assert scope_of(session) not in map_routes._optimized
    assert sum("skipped" in record.message for record in caplog.records) == 1


def test_tick_reads_placements_then_builds_off_loop(setup, caplog):
    session, refresher = setup["session"], setup["refresher"]
    with caplog.at_level(logging.INFO, logger=deployment_raster.__name__):
        report = asyncio.run(refresher.tick())
    assert report["status"] == "built"
    assert scope_of(session) in map_routes._optimized
    (line,) = [r.message for r in caplog.records if "Fleet raster" in r.message]
    assert "2 robots" in line and "cells" in line and "ms" in line


def test_observation_lag_is_timed_against_each_robot_clock(setup, caplog):
    # Run 9, Q5: robot_3 was reported outside the 2D map, but the lag could
    # not be timed. Each tick reports and logs, per robot, its newest
    # replicated observation against the clock the robot reports.
    session, refresher, registry = (
        setup["session"],
        setup["refresher"],
        setup["registry"],
    )
    # The peers' submaps were observed at 100 ns; robot_0 reports its clock
    # 12 s later, robot_1 2 s later.
    for robot_id, clock in (
        ("robot_0", 100 + 12 * 10**9),
        ("robot_1", 100 + 2 * 10**9),
    ):
        registry.update_state(
            dict(
                robot_id=robot_id,
                pose=dict(x=1, y=1),
                clock_ns=clock,
                live_mapping=live_payload(
                    robot_id, setup["components"][robot_id], session, IDENTITY_SE3
                ),
            )
        )
    clocks = deployment_raster.robot_clocks()
    assert clocks["robot_0"][0] == 100 + 12 * 10**9
    assert 0.0 <= clocks["robot_0"][1] < 5.0
    with caplog.at_level(logging.INFO, logger=deployment_raster.__name__):
        report = refresher.refresh(session, placements(session), None, clocks)
    assert report["status"] == "built"
    assert report["tick_ms"] >= 0.0
    lag = report["observation_lag"]
    assert set(lag) == {"robot_0", "robot_1"}
    assert lag["robot_0"]["newest_observed_ns"] == 100
    assert lag["robot_0"]["observed_lag_s"] == pytest.approx(12.0)
    assert lag["robot_1"]["observed_lag_s"] == pytest.approx(2.0)
    assert lag["robot_1"]["stale_slots"] == 0
    (record,) = [r for r in caplog.records if "observation lag" in r.message]
    assert record.levelno == logging.INFO
    assert "robot_0 observed 0.0, 12.0 s behind its clock" in record.message
    assert "tick" in record.message and "0 stale" in record.message

    def lag_lines():
        caplog.clear()
        with caplog.at_level(logging.INFO, logger=deployment_raster.__name__):
            refresher.refresh(session, placements(session), None, clocks)
        return [r.message for r in caplog.records if "observation lag" in r.message]

    # Within LAG_LOG_PERIOD_S nothing new is logged, however far a parked
    # robot's clock runs ahead of its last keyframe...
    assert lag_lines() == []
    # ...but a robot whose submaps turn stale is logged at once, and again
    # once they are corrected.
    refresher._correct = lambda state, now: None
    slots = refresher.streams[report["scope"]].slots.values()
    slot = next(s for s in slots if s.value["submap_id"].startswith("robot_1/"))
    slot.stale_since = 1.0
    (line,) = lag_lines()
    assert "robot_1 observed 0.0, 2.0 s behind its clock (" in line
    assert line.endswith("1 stale")
    assert lag_lines() == []
    slot.stale_since = None
    (line,) = lag_lines()
    assert "1 stale" not in line
    refresher._lag_logged_at = -math.inf
    assert len(lag_lines()) == 1  # the period elapsed

    # A robot without a reported clock is listed with an unknown lag.
    report = refresher.refresh(session, placements(session))
    assert report["observation_lag"]["robot_0"]["observed_lag_s"] is None


def test_registry_keeps_only_a_valid_reported_clock(setup):
    registry = setup["registry"]
    robot = registry.robots["robot_0"]
    assert robot.clock_ns is None
    registry.update_state(dict(robot_id="robot_0", clock_ns=5))
    assert robot.clock_ns == 5
    for invalid in (-1, 2**63, 5.5, "7", True):
        registry.update_state(dict(robot_id="robot_0", clock_ns=invalid))
        assert robot.clock_ns == 5


def test_routes_list_and_serve_the_deployment_scope(setup):
    from swarmdeck_server.api.app import app

    session, refresher = setup["session"], setup["refresher"]
    assert refresher.refresh(session, placements(session))["status"] == "built"
    meta, cells, _, _ = map_routes._optimized[scope_of(session)]
    with TestClient(app) as client:
        index = client.get("/api/map/optimized")
        assert index.status_code == 200
        (entry,) = [m for m in index.json()["maps"] if m["scope"] == scope_of(session)]
        assert entry == {
            "scope": scope_of(session),
            "robots": ["robot_0", "robot_1"],
            "resolution": meta.resolution,
            "width": meta.width,
            "height": meta.height,
            "origin": {"x": meta.origin_x, "y": meta.origin_y},
            "seq": 1,
            "stale_slots": 0,
            "oldest_stale_s": None,
        }
        response = client.get(f"/api/map/optimized/{scope_of(session)}")
        assert response.status_code == 200
        assert response.headers["content-type"] == "image/png"
        assert response.headers["X-Map-Seq"] == "1"
        assert response.headers["ETag"]
        cached = client.get(
            f"/api/map/optimized/{scope_of(session)}",
            headers={"If-None-Match": response.headers["ETag"]},
        )
        assert cached.status_code == 304
        assert int(response.headers["X-Map-Width"]) == meta.width
        assert int(response.headers["X-Map-Height"]) == meta.height
        assert float(response.headers["X-Map-Resolution"]) == meta.resolution
        published = json.loads(response.headers["X-Map-Transforms"])
        assert published.keys() == expected_transforms().keys()
        for robot_id, pose in expected_transforms().items():
            assert published[robot_id] == pytest.approx(pose)
        image = np.asarray(Image.open(BytesIO(response.content)).convert("RGB"))
        assert image.shape == (meta.height, meta.width, 3)

        def pixel(x, y):
            col = int(math.floor((x - meta.origin_x) / meta.resolution))
            row = int(math.floor((y - meta.origin_y) / meta.resolution))
            return tuple(int(v) for v in image[meta.height - 1 - row, col])

        assert pixel(0.1, 0.1) == output.FREE_RGB
        assert pixel(0.5, 0.5) == output.OCCUPIED_RGB
        assert pixel(5.0, 2.5) == output.UNKNOWN_RGB
        assert pixel(9.9, 5.5) == output.FREE_RGB
        assert cells[0, 0] == -1


def test_pose_only_jitter_inside_tolerance_does_not_rebuild_the_raster(setup):
    session, refresher = setup["session"], setup["refresher"]
    assert refresher.refresh(session, placements(session))["status"] == "built"
    setup["map_service"].transforms["robot_1"] = (10.01, 5.0, 0.0, math.pi / 2)
    report = refresher.refresh(session, placements(session))
    assert report["status"] == "unchanged"


def test_yaw_tolerance_is_the_translation_tolerance_at_the_map_edge(setup):
    # A yaw change moves a point by |yaw delta| x its distance from the
    # rotation centre, so the tolerance is set by the map's extent: a fixed
    # angle let the far edge of a large map drift by metres.
    session, refresher = setup["session"], setup["refresher"]
    assert refresher.refresh(session, placements(session))["status"] == "built"
    meta = map_routes._optimized[scope_of(session)][0]
    corners = [
        (
            meta.origin_x + dx * meta.width * meta.resolution,
            meta.origin_y + dy * meta.height * meta.resolution,
        )
        for dx in (0, 1)
        for dy in (0, 1)
    ]
    lever = max(math.hypot(x - 10.0, y - 5.0) for x, y in corners)
    tolerance = deployment_raster.POSE_REBUILD_TRANSLATION_M / lever
    assert tolerance < 0.01

    transforms = setup["map_service"].transforms
    transforms["robot_1"] = (10.0, 5.0, 0.0, math.pi / 2 + 0.8 * tolerance)
    assert refresher.refresh(session, placements(session))["status"] == "unchanged"
    transforms["robot_1"] = (10.0, 5.0, 0.0, math.pi / 2 + 1.2 * tolerance)
    assert refresher.refresh(session, placements(session))["status"] == "built"


def test_optimized_png_cache_insert_uses_the_optimized_lock(monkeypatch):
    entered = []

    class ObservedLock:
        def __enter__(self):
            entered.append("enter")

        def __exit__(self, exc_type, exc, tb):
            entered.append("exit")

    meta = GridMeta(0.2, 2, 2, 0.0, 0.0)
    cells = np.zeros((2, 2), dtype=np.int8)
    map_routes._optimized_png_cache.clear()
    monkeypatch.setattr(map_routes, "_optimized_png_cache_bytes", 0)
    monkeypatch.setattr(map_routes, "_optimized_lock", ObservedLock())

    _etag, body = map_routes._png_for_optimized_map("scope", 1, meta, cells)

    assert body.startswith(b"\x89PNG")
    assert entered == ["enter", "exit", "enter", "exit"]


def test_rebuilt_raster_advances_its_sequence(setup):
    """A rebuild keeps the scope's geometry; only ``seq`` tells the UI to refetch."""
    from swarmdeck_server.api.app import app

    session, refresher = setup["session"], setup["refresher"]
    assert refresher.refresh(session, placements(session))["status"] == "built"
    scope = scope_of(session)
    meta, cells, robots, transforms = map_routes._optimized[scope]
    map_routes.publish_optimized_map(scope, meta, cells, robots, transforms)
    with TestClient(app) as client:
        (entry,) = [
            m
            for m in client.get("/api/map/optimized").json()["maps"]
            if m["scope"] == scope
        ]
        assert entry["seq"] == 2
        assert client.get(f"/api/map/optimized/{scope}").headers["X-Map-Seq"] == "2"
    assert map_routes.retire_server_scopes(keep=None) == [scope]
    assert scope not in map_routes._optimized_seq


def test_reset_during_rasterization_cannot_publish_the_retired_source(
    setup, monkeypatch
):
    session = setup["session"]
    refresher = deployment_raster.DeploymentRasterRefresher()
    follow = refresher._follow

    def reset_while_building(*args, **kwargs):
        state = follow(*args, **kwargs)
        monkeypatch.setattr(
            map_routes, "_raster_generation", map_routes.raster_generation() + 1
        )
        map_routes.retire_server_scopes()
        return state

    monkeypatch.setattr(refresher, "_follow", reset_while_building)
    report = refresher.refresh(session, placements(session))
    assert report["status"] == "superseded"
    assert scope_of(session) not in map_routes._optimized


def test_optimized_map_etag_differs_after_seq_restarts_and_process_restarts(
    monkeypatch,
):
    # ``seq`` restarts at 1 after a reset (and after a server restart); an
    # ETag of scope and seq alone would answer a client's If-None-Match with
    # 304 for different content.
    for name, value in {
        "_optimized": {},
        "_optimized_seq": {},
        "_optimized_publication": {},
        "_server_scopes": set(),
    }.items():
        monkeypatch.setattr(map_routes, name, value, raising=False)
    map_routes._optimized_png_cache.clear()
    monkeypatch.setattr(map_routes, "_optimized_png_cache_bytes", 0)
    meta = GridMeta(0.2, 2, 2, 0.0, 0.0)

    def publish_and_fetch(value):
        cells = np.full((2, 2), value, dtype=np.int8)
        assert map_routes.publish_optimized_map("robot:robot_0", meta, cells, (), None)
        response = asyncio.run(map_routes.get_optimized_map("robot:robot_0"))
        assert response.headers["X-Map-Seq"] == "1"
        return response.headers["ETag"], response.body

    first_etag, first_body = publish_and_fetch(0)
    map_routes.reset_optimized_maps()
    second_etag, second_body = publish_and_fetch(100)
    assert second_body != first_body
    assert second_etag != first_etag
    stale = asyncio.run(
        map_routes.get_optimized_map("robot:robot_0", if_none_match=first_etag)
    )
    assert stale.status_code == 200

    # A restarted server counts publications from the start again; its
    # process nonce keeps the ETag apart.
    map_routes.reset_optimized_maps()
    monkeypatch.setattr(map_routes, "_optimized_publication_counter", 0, raising=False)
    monkeypatch.setattr(
        map_routes, "_OPTIMIZED_PROCESS_NONCE", "restarted", raising=False
    )
    third_etag, _ = publish_and_fetch(0)
    assert third_etag not in {first_etag, second_etag}


def test_negative_heights_and_range_limits_pack_without_collision():
    from swarmdeck_server.api import raster_tiles

    # Distinct 1 cm floor bins (-0.005 and -0.01 would share bin -1).
    heights = [-0.005, -0.015, -1.0, -327.68, 327.66]
    points = np.array([[-0.1, -0.1, z] for z in heights] + [[0.0, 0.0, 400.0]])
    points = np.vstack([points, [[0.0, 0.0, -400.0]], [[-12.9, -0.3, 0.0]]])
    rows, cols, keys, dropped = raster_tiles.pack_points(points)
    assert dropped == 2  # z = +-400 m is out of range: dropped, not clamped
    assert len(set(keys[:5].tolist())) == 5
    assert (keys >= 0).all() and (keys < 2**31).all()
    for tile_row, tile_col, key, (x, y, z) in zip(
        rows, cols, keys, np.delete(points, [5, 6], axis=0)
    ):
        row, col, zbin = raster_tiles.unpack_key(int(tile_row), int(tile_col), key)
        assert (row, col) == (math.floor(y / 0.2), math.floor(x / 0.2))
        assert zbin == math.floor(z / 0.01)
    # Negative x and y land in tile -1 with an in-tile cell in [0, 4096).
    assert rows[0] == -1 and cols[0] == -1 and rows[-1] == -1 and cols[-1] == -2
    assert ((keys // 65536) < 4096).all()


def test_contribution_subtract_restores_the_aggregate_exactly():
    from swarmdeck_server.api import raster_tiles

    rng = np.random.default_rng(4)

    def part(offset):
        points = rng.uniform(-5, 5, size=(2000, 3)) + offset
        origins = np.array([[offset, offset, 0.0]])
        return raster_tiles.contribution(points, origins, np.array([[0, 2000]]))

    first, second = part(0.0), part(3.0)
    aggregate = raster_tiles.Aggregate()
    aggregate.add(first)
    snapshot = {k: (v.keys.copy(), v.counts.copy()) for k, v in aggregate.tiles.items()}
    aggregate.add(second)
    aggregate.add(second, -1)
    assert snapshot.keys() == aggregate.tiles.keys()
    for key, (keys, counts) in snapshot.items():
        np.testing.assert_array_equal(aggregate.tiles[key].keys, keys)
        np.testing.assert_array_equal(aggregate.tiles[key].counts, counts)
    aggregate.add(first, -1)
    assert aggregate.tiles == {}
    with pytest.raises(ValueError):
        aggregate.add(first, -1)


def test_classification_matches_the_reference_raster():
    from swarmdeck_server.api import raster_tiles
    from swarmdeck_server.mapsvc.keyframe_raster import rasterize_points

    rng = np.random.default_rng(7)
    floor = np.column_stack(
        (
            rng.uniform(0, 20, 30000),
            rng.uniform(-6, 8, 30000),
            rng.normal(0, 0.02, 30000),
        )
    )
    posts = np.column_stack(
        (rng.uniform(4, 9, 3000), rng.uniform(1, 3, 3000), rng.uniform(0.35, 1.8, 3000))
    )
    points = np.vstack([floor, posts]).astype(np.float32).astype(np.float64)
    reference = rasterize_points(points)
    item = raster_tiles.contribution(
        points, np.zeros((0, 3)), np.zeros((0, 2), dtype=np.int64)
    )
    grid = raster_tiles.ScopeGrid()
    for tile, counts in item.tiles.items():
        grid.write(tile, raster_tiles.classify(counts))
    meta, cells, _ = grid.snapshot()
    ys, xs = np.nonzero(reference.cells != -1)
    agree = 0
    for row, col in zip(ys, xs):
        x = reference.meta.origin_x + (col + 0.5) * reference.meta.resolution
        y = reference.meta.origin_y + (row + 0.5) * reference.meta.resolution
        agree += cell_at(meta, cells, x, y) == reference.cells[row, col]
    # Heights are 1 cm bins: a cell right at the band edge may flip.
    assert agree >= 0.995 * len(ys)
    assert (cells != -1).sum() == len(ys)


XYZ = "application/vnd.swarmdeck.xyz-f32.v1"


def submap_points(seed):
    """A 1 m floor patch with a post: free and occupied cells."""
    rng = np.random.default_rng(seed)
    floor = np.column_stack(
        (rng.uniform(0, 1, 300), rng.uniform(0, 1, 300), np.zeros(300))
    )
    post = np.column_stack(
        (np.full(20, 0.5), np.full(20, 0.5), np.linspace(0.4, 1.4, 20))
    )
    return np.vstack([floor, post])


class RasterRobot:
    """A robot publishing N submaps of real XYZ chunks, one full envelope each time."""

    def __init__(self, store, robot_id, session, count, x0=0.0):
        from autonomy.contracts import KeyframeId, component_id_for_anchor
        from autonomy.map_epochs import robot_run_id
        from tests.test_replica_stream_fixtures import Robot

        self.store, self.robot_id = store, robot_id
        self.robot = Robot(robot_id, session)
        run = robot_run_id(session, robot_id, 0)
        self.robot.start_run(run)
        self.component = component_id_for_anchor(KeyframeId(robot_id, run, 0))
        self.robot.place(
            run, self.component, [1, 0], {self.component: (robot_id, run, 0)}
        )
        self.revision, self.run, self.x0 = 0, run, x0
        for seq in range(count):
            self.put(seq, submap_points(seq * 7 + 1000 * int(robot_id[-1])))
            self.move(seq, 0.0)

    def sid(self, seq):
        return f"{self.robot_id}/{self.run}/submap/{seq}"

    def put(self, seq, points, revision=1):
        from autonomy.mapping import _encode_points

        payload = _encode_points(points)
        digest = hashlib.sha256(payload).hexdigest()
        self.store.put_chunk(digest, payload)
        box = [
            list(map(float, points.min(axis=0))),
            list(map(float, points.max(axis=0))),
        ]
        geometry = {
            "submap_id": self.sid(seq),
            "geometry_revision": revision,
            "observed_at_ns": seq,
            "resolution_m": 0.2,
            "bounds": box,
            "chunks": [
                {
                    "sha256": digest,
                    "encoding": XYZ,
                    "size_bytes": len(payload),
                    "point_count": len(points),
                    "bounds": box,
                }
            ],
        }
        T = self.robot.submaps.get(self.sid(seq), (None, None))[1]
        self.robot.submaps[self.sid(seq)] = (geometry, T)
        return digest

    def move(self, seq, dx):
        geometry, _ = self.robot.submaps[self.sid(seq)]
        x = self.x0 + 2.0 * seq + dx
        T = [
            [1.0, 0.0, 0.0, x],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ]
        self.robot.submaps[self.sid(seq)] = (geometry, T)

    def publish(self):
        self.revision += 1
        digests = {
            c["sha256"]: c["sha256"]
            for geometry, _ in self.robot.submaps.values()
            for c in geometry["chunks"]
        }
        assert self.store.publish(self.robot.envelope(self.revision, digests))


@pytest.fixture
def fleet(tmp_path, monkeypatch):
    session = str(uuid4())
    store = ReplicaStore(tmp_path / "fleet", retention_s=0)
    robots = {
        "robot_0": RasterRobot(store, "robot_0", session, 6),
        "robot_1": RasterRobot(store, "robot_1", session, 6),
    }
    for robot in robots.values():
        robot.publish()
    monkeypatch.setattr(replica_views, "store", lambda: store)
    monkeypatch.setattr(autonomy_routes, "store", lambda: store)
    monkeypatch.setenv("SWARMDECK_MISSION_ID", session)
    registry = Registry()
    for robot_id, robot in robots.items():
        registry.hello(dict(robot_id=robot_id, capabilities=["navigate"]), AsyncMock())
        payload = live_payload(robot_id, robot.component, session, IDENTITY_SE3)
        payload["solution_order"] = [1, 0]
        registry.update_state(
            dict(robot_id=robot_id, pose=dict(x=1, y=1), live_mapping=payload)
        )
    monkeypatch.setattr(replica_views, "registry", registry)
    monkeypatch.setattr(replica_live, "registry", registry)
    monkeypatch.setattr(
        replica_views,
        "map_service",
        MapServiceStub(
            {"robot_0": (0.0, 0.0, 0.0, 0.0), "robot_1": (0.0, 20.0, 0.0, 0.0)}
        ),
    )
    monkeypatch.setattr(map_routes, "_optimized", {})
    now = [0.0]
    refresher = deployment_raster.DeploymentRasterRefresher(clock=lambda: now[0])
    frames = deployment_raster.component_frames(session)
    assert refresher.refresh(session, placements(session), frames)["status"] == "built"
    yield dict(
        session=session, store=store, robots=robots, refresher=refresher, now=now
    )
    store.close()


def tick(fleet, at):
    fleet["now"][0] = at
    session = fleet["session"]
    frames = deployment_raster.component_frames(session)
    return fleet["refresher"].refresh(session, placements(session), frames)


def local_tiles(refresher, robot_id):
    """A robot's own raster tiles (``robot:<id>``, its component frame)."""
    return refresher.streams[f"robot:{robot_id}"].aggregates[0].tiles


def world_tiles(refresher, session, robot_id):
    """A member's tiles in the deployment composite (its placement's part)."""
    state = refresher.streams[scope_of(session)]
    (index,) = [i for i, v in state.placements.items() if v["robot_id"] == robot_id]
    return state.aggregates[index].tiles


def spy_contributions(monkeypatch, refresher):
    seen = []
    original = refresher._contribution

    def observed(value, T, digests=None):
        seen.append(value["submap_id"].split("/")[0])
        return original(value, T, digests)

    monkeypatch.setattr(refresher, "_contribution", observed)
    return seen


def test_pose_correction_of_one_robot_recomputes_only_that_robot(fleet, monkeypatch):
    refresher, robots, store = fleet["refresher"], fleet["robots"], fleet["store"]
    scope = scope_of(fleet["session"])
    before = map_routes._optimized_seq[scope]
    kept = {k: v for k, v in local_tiles(refresher, "robot_0").items()}
    for seq in range(6):
        robots["robot_1"].move(seq, 0.5)
    robots["robot_1"].publish()
    seen = spy_contributions(monkeypatch, refresher)
    reads = []
    read_chunk = store.read_chunk
    monkeypatch.setattr(store, "read_chunk", lambda d: reads.append(d) or read_chunk(d))
    refresher.chunks.clear()
    report = tick(fleet, 1.0)
    # Once in its own frame (robot:robot_1), once placed in the composite.
    assert report["status"] == "built" and report["rebuilt"] == 2
    assert set(seen) == {"robot_1"}
    robot_1_chunks = {
        c["sha256"]
        for g, _ in robots["robot_1"].robot.submaps.values()
        for c in g["chunks"]
    }
    assert reads and set(reads) <= robot_1_chunks
    tiles = local_tiles(refresher, "robot_0")
    assert tiles.keys() == kept.keys() and all(tiles[k] is kept[k] for k in kept)
    assert map_routes._optimized_seq[scope] == before + 1


def test_pose_jitter_below_one_cell_recomputes_nothing(fleet, monkeypatch):
    for seq in range(6):
        fleet["robots"]["robot_1"].move(seq, 0.1)
    fleet["robots"]["robot_1"].publish()
    seen = spy_contributions(monkeypatch, fleet["refresher"])
    report = tick(fleet, 30.0)
    assert report["status"] == "unchanged" and seen == []
    assert report["stale_slots"] == 0


def test_one_new_submap_processes_one_contribution_per_frame_and_advances_seq(
    fleet, monkeypatch
):
    scope = scope_of(fleet["session"])
    before = map_routes._optimized_seq[scope]
    robot = fleet["robots"]["robot_0"]
    robot.put(6, submap_points(99))
    robot.move(6, 0.0)
    robot.publish()
    seen = spy_contributions(monkeypatch, fleet["refresher"])
    report = tick(fleet, 1.0)
    assert report["status"] == "built"
    assert seen == ["robot_0", "robot_0"]  # the component frame and the world frame
    assert report["contributions"] == 2
    assert map_routes._optimized_seq[scope] == before + 1


def fresh_tiles(fleet, robot_id):
    """What a new refresher builds from the store as it is now."""
    other = deployment_raster.DeploymentRasterRefresher()
    session = fleet["session"]
    other.refresh(
        session, placements(session), deployment_raster.component_frames(session)
    )
    return local_tiles(other, robot_id)


def assert_same_tiles(got, want):
    assert got.keys() == want.keys()
    for key in want:
        np.testing.assert_array_equal(got[key].keys, want[key].keys)
        np.testing.assert_array_equal(got[key].counts, want[key].counts)
        np.testing.assert_array_equal(got[key].rays, want[key].rays)


def test_replacement_after_chunk_collection_still_subtracts_exactly(fleet):
    store, refresher = fleet["store"], fleet["refresher"]
    robot = fleet["robots"]["robot_0"]
    old = robot.robot.submaps[robot.sid(2)][0]["chunks"][0]["sha256"]
    robot.put(2, submap_points(1234), revision=2)
    robot.publish()
    # Retention 0: the replaced chunk is unreferenced, but the raster pins it.
    store.collect_unreferenced()
    assert store.has_chunk(old)
    refresher.chunks.clear()  # the subtraction must read it from the store
    report = tick(fleet, 1.0)
    assert report["status"] == "built" and report["rebuilt_missing_chunk"] == 0
    assert_same_tiles(local_tiles(refresher, "robot_0"), fresh_tiles(fleet, "robot_0"))
    # Subtracted, so unpinned: the next collection reclaims it.
    assert store.collect_unreferenced()["chunks"] == 1
    assert not store.has_chunk(old)


def test_missing_old_chunk_rebuilds_only_that_robot(fleet):
    store, refresher = fleet["store"], fleet["refresher"]
    robot = fleet["robots"]["robot_0"]
    kept = dict(local_tiles(refresher, "robot_1"))
    old = robot.robot.submaps[robot.sid(1)][0]["chunks"][0]["sha256"]
    robot.put(1, submap_points(4321), revision=2)
    robot.publish()
    (store.chunks / old).unlink()  # lost by hand
    refresher.chunks.clear()
    report = tick(fleet, 1.0)
    # robot_0's own raster and its part of the composite, each rebuilt once.
    assert report["status"] == "built" and report["rebuilt_missing_chunk"] == 2
    assert_same_tiles(local_tiles(refresher, "robot_0"), fresh_tiles(fleet, "robot_0"))
    tiles = local_tiles(refresher, "robot_1")
    assert all(tiles[k] is kept[k] for k in kept)


def test_stale_corrections_are_reported_with_their_age(fleet):
    robot = fleet["robots"]["robot_1"]
    robot.move(0, 0.5)
    robot.publish()
    first = tick(fleet, 1.0)  # no correction yet in this period: at once
    # Counters cover both frames; stale slots are the composite's.
    assert (first["corrected"], first["stale_slots"]) == (2, 0)
    robot.move(1, 0.5)
    robot.publish()
    second = tick(fleet, 2.0)
    assert (second["corrected"], second["stale_slots"]) == (0, 1)
    assert second["oldest_stale_s"] == 0.0
    third = tick(fleet, 6.0)
    assert (third["stale_slots"], third["oldest_stale_s"]) == (1, 4.0)
    fourth = tick(fleet, 11.0)  # the robot's correction period has passed
    assert (fourth["corrected"], fourth["stale_slots"]) == (2, 0)
    assert_same_tiles(
        local_tiles(fleet["refresher"], "robot_1"), fresh_tiles(fleet, "robot_1")
    )


def test_loop_closure_rebuilds_the_robot_at_most_once_per_correction_period(fleet):
    robot = fleet["robots"]["robot_1"]
    for step, at in enumerate((1.0, 2.0, 5.0, 11.5), start=1):
        for seq in range(6):
            robot.move(seq, 0.3 * step)
        robot.publish()
        report = tick(fleet, at)
        assert report["rebuilt"] == (2 if at in (1.0, 11.5) else 0), at
        assert report["stale_slots"] == (0 if at in (1.0, 11.5) else 6), at


def test_png_is_encoded_at_publication_not_in_the_request(fleet, monkeypatch):
    from swarmdeck_server.api.app import app

    encoded = []
    original = output.grid_png
    monkeypatch.setattr(
        output, "grid_png", lambda *a: encoded.append(a) or original(*a)
    )
    robot = fleet["robots"]["robot_0"]
    robot.put(6, submap_points(5))
    robot.move(6, 0.0)
    robot.publish()
    assert tick(fleet, 1.0)["status"] == "built"
    assert len(encoded) == 2  # robot:robot_0 and the composite
    with TestClient(app) as client:
        response = client.get(f"/api/map/optimized/{scope_of(fleet['session'])}")
    assert response.status_code == 200 and response.content.startswith(b"\x89PNG")
    assert len(encoded) == 2  # robot:robot_0 and the composite


def test_fleet_raster_draws_the_relays_the_fleet_stream_draws(setup, tmp_path):
    """Review #7: an absent owner's submap relayed by one placed member is in
    the 3D composite stream, so it is in the 2D composite raster too."""
    from swarmdeck_server.api import replica_index
    from tests.test_replica_components import add_relay

    session, store, refresher = setup["session"], setup["store"], setup["refresher"]
    relay, chunks = peer(
        tmp_path, "robot_1", session, revision=2, points=ROBOT_1_POINTS.tolist()
    )
    absent, absent_chunks = peer(
        tmp_path, "robot_2", session, points=floor_patch(3.0, 4.0, 0.0, 1.0).tolist()
    )
    add_relay(relay, absent)
    for name, raw in (chunks | absent_chunks).items():
        store.put_chunk(name, raw)
    assert store.publish(relay)
    report = refresher.refresh(session, placements(session))
    assert report["status"] == "built"
    stream = replica_index.index_for(store).read_changes(
        session, scope_of(session), placements=placements(session)
    )
    streamed = {change.value["submap_id"] for change in stream.slots}
    drawn = {
        s.value["submap_id"]
        for s in refresher.streams[scope_of(session)].slots.values()
    }
    assert any(sid.startswith("robot_2/") for sid in streamed)
    assert drawn == streamed
    # robot_1 is placed at (10, 5) turned 90 degrees: local (3.5, 0.5) is
    # world (9.5, 8.5).
    meta, cells, _, _ = map_routes._optimized[scope_of(session)]
    assert cell_at(meta, cells, 9.5, 8.5) == 0


def test_a_refresh_during_rasterisation_is_not_skipped(fleet, monkeypatch):
    """Review #4: the raster advances only to the head it read, so a batch
    published while it works is applied on the next tick."""
    from swarmdeck_server.api import replica_index

    refresher, robot = fleet["refresher"], fleet["robots"]["robot_0"]
    session, store = fleet["session"], fleet["store"]
    robot.put(6, submap_points(61))
    robot.move(6, 0.0)
    robot.publish()
    apply, raced = refresher._apply, []

    def racing_apply(state, delta, now):
        if not raced and state.world:
            raced.append(True)
            robot.put(7, submap_points(71))
            robot.move(7, 0.0)
            robot.publish()
            # A 3D client's request refreshes the same stream meanwhile.
            replica_index.index_for(store).stream_page(
                session, scope_of(session), placements=placements(session)
            )
        return apply(state, delta, now)

    monkeypatch.setattr(refresher, "_apply", racing_apply)
    tick(fleet, 1.0)
    monkeypatch.setattr(refresher, "_apply", apply)
    tick(fleet, 2.0)
    drawn = {
        s.value["submap_id"]
        for s in refresher.streams[scope_of(session)].slots.values()
    }
    assert {robot.sid(6), robot.sid(7)} <= drawn


def test_overlapping_history_is_bounded_by_cells_not_raw_points(fleet, monkeypatch):
    """Review #5 (the deleted overlapping-history test, ported): repeated
    views of one area add raw points but no cells, so the raster keeps
    publishing; an append reads only its own chunk; a correction erases the
    old evidence exactly."""
    session, store, robot = fleet["session"], fleet["store"], fleet["robots"]["robot_0"]
    points = submap_points(5)
    for seq in range(6, 40):
        robot.put(seq, points)
        geometry, _ = robot.robot.submaps[robot.sid(seq)]
        robot.robot.submaps[robot.sid(seq)] = (
            geometry,
            robot.robot.submaps[robot.sid(0)][1],
        )
    robot.publish()
    refresher = deployment_raster.DeploymentRasterRefresher(max_points=4096)
    frames = deployment_raster.component_frames(session)
    first = refresher.refresh(session, placements(session), frames)
    declared = sum(len(points) for _ in range(40))
    assert first["status"] == "built" and declared > 4096
    reads = []
    read_chunk = store.read_chunk
    monkeypatch.setattr(store, "read_chunk", lambda d: reads.append(d) or read_chunk(d))
    extra = robot.put(40, submap_points(404))
    robot.move(40, 0.0)
    robot.publish()
    assert refresher.refresh(session, placements(session), frames)["status"] == "built"
    assert set(reads) == {extra}
    robot.move(40, 20.0)
    robot.publish()
    refresher.refresh(session, placements(session), frames)
    fresh = deployment_raster.DeploymentRasterRefresher(max_points=4096)
    fresh.refresh(session, placements(session), frames)
    assert_same_tiles(local_tiles(refresher, "robot_0"), local_tiles(fresh, "robot_0"))


def test_distant_geometry_publishes_a_bounded_grid(fleet):
    """Review #6: two small maps 20 km apart allocate no dense 20 km raster."""
    from swarmdeck_server.api import raster_tiles
    from swarmdeck_server.mapsvc.keyframe_raster import MAX_CELLS

    grid = raster_tiles.ScopeGrid()
    block = np.full((64, 64), raster_tiles.FREE, dtype=np.int8)
    block[10, 10] = raster_tiles.OCCUPIED
    grid.write((0, 0), block)
    grid.write((1563, 1563), block)  # 20 km north-east at 12.8 m tiles
    meta, cells, coarsened = grid.snapshot()
    assert cells.size <= MAX_CELLS and coarsened > 0
    assert (cells == raster_tiles.OCCUPIED).sum() == 2
    # End to end: a placement moved 20 km publishes within the budget too.
    replica_views.map_service.transforms["robot_1"] = (20000.0, 20000.0, 0.0, 0.0)
    report = tick(fleet, 1.0)
    assert report["status"] == "built" and report["cells"] <= MAX_CELLS


def test_stale_corrections_are_listed_on_the_optimized_index(fleet):
    """Review #11: pending corrections are on the public index, also on a
    tick that publishes no new raster."""
    robot = fleet["robots"]["robot_1"]
    robot.move(0, 0.5)
    robot.publish()
    tick(fleet, 1.0)  # corrected at once
    robot.move(1, 0.5)
    robot.publish()
    seq = map_routes._optimized_seq[scope_of(fleet["session"])]
    tick(fleet, 3.0)
    assert map_routes._optimized_seq[scope_of(fleet["session"])] == seq
    index = asyncio.run(map_routes.get_optimized_index())
    entry = next(m for m in index["maps"] if m["scope"] == scope_of(fleet["session"]))
    assert entry["stale_slots"] == 1 and entry["oldest_stale_s"] == 0.0
    tick(fleet, 5.0)
    index = asyncio.run(map_routes.get_optimized_index())
    entry = next(m for m in index["maps"] if m["scope"] == scope_of(fleet["session"]))
    assert entry["oldest_stale_s"] == 2.0


def test_grid_png_decodes_to_the_rgb_colours_of_each_cell():
    """The palette PNG decodes to the same RGB pixels the RGB encoding had."""
    meta = GridMeta(0.2, 5, 3, 0.0, 0.0)
    cells = np.array(
        [[-1, 0, 100, 50, 0], [0, 0, -1, -1, 100], [100, -1, 0, 0, 0]], dtype=np.int8
    )
    image = np.asarray(Image.open(BytesIO(output.grid_png(meta, cells))).convert("RGB"))
    expected = np.zeros((3, 5, 3), dtype=np.uint8)
    expected[...] = output.UNKNOWN_RGB
    expected[cells == 0] = output.FREE_RGB
    expected[cells >= 50] = output.OCCUPIED_RGB
    np.testing.assert_array_equal(image, np.flipud(expected))


def test_missing_chunks_in_many_placements_never_skip_a_replacement(
    tmp_path, monkeypatch
):
    """Round 2 #4: ten members each replace a submap whose old chunk is gone.
    Each placement is rebuilt once and every replacement is applied; the
    cursor advances only once all of them are."""
    from unittest.mock import AsyncMock

    session = str(uuid4())
    store = ReplicaStore(tmp_path / "replicas")
    monkeypatch.setattr(replica_views, "store", lambda: store)
    monkeypatch.setattr(autonomy_routes, "store", lambda: store)
    monkeypatch.setenv("SWARMDECK_MISSION_ID", session)
    registry = Registry()
    robots = [f"robot_{i}" for i in range(10)]
    old = {}

    def publish(robot, revision, y):
        i = int(robot.split("_")[1])
        source, chunks = peer(
            tmp_path / f"{robot}-{revision}",
            robot,
            session,
            revision=revision,
            points=floor_patch(0.0, 0.5, y, y + 0.5, z=0.01 * i).tolist(),
        )
        for name, raw in chunks.items():
            store.put_chunk(name, raw)
        assert store.publish(source)
        return source, set(chunks)

    for robot in robots:
        source, old[robot] = publish(robot, 1, 0.0)
        component = source["snapshot"]["manifests"][0]["graph_revision"]["component_id"]
        registry.hello(dict(robot_id=robot, capabilities=["navigate"]), AsyncMock())
        registry.update_state(
            dict(
                robot_id=robot,
                pose=dict(x=1, y=1),
                live_mapping=live_payload(robot, component, session, IDENTITY_SE3),
            )
        )
    monkeypatch.setattr(replica_views, "registry", registry)
    monkeypatch.setattr(replica_live, "registry", registry)
    monkeypatch.setattr(
        replica_views,
        "map_service",
        MapServiceStub({r: (3.0 * i, 0.0, 0.0, 0.0) for i, r in enumerate(robots)}),
    )
    monkeypatch.setattr(map_routes, "_optimized", {})
    refresher = deployment_raster.DeploymentRasterRefresher()
    assert refresher.refresh(session, placements(session))["status"] == "built"
    for robot in robots:
        publish(robot, 2, 1.0)
        for digest in old[robot]:
            (store.chunks / digest).unlink()
    refresher.chunks.clear()
    report = refresher.refresh(session, placements(session))
    assert report["status"] == "built"
    assert report["rebuilt_missing_chunk"] == len(robots)
    state = refresher.streams[scope_of(session)]
    new = set().union(*(set(s.digests) for s in state.slots.values()))
    assert new.isdisjoint(set().union(*old.values())) and len(state.slots) == 10
    fresh = deployment_raster.DeploymentRasterRefresher()
    fresh.refresh(session, placements(session))
    for index, aggregate in fresh.streams[scope_of(session)].aggregates.items():
        assert_same_tiles(state.aggregates[index].tiles, aggregate.tiles)
    store.close()


def test_a_placement_that_keeps_losing_chunks_defers_the_delta(fleet, monkeypatch):
    """Round 2 #4: when a rebuilt part still misses chunks, the tick skips
    the scope and keeps the cursor, so nothing is acknowledged unapplied."""
    refresher, robot = fleet["refresher"], fleet["robots"]["robot_0"]
    scope = scope_of(fleet["session"])
    cursor = refresher.streams[scope].cursor
    robot.put(6, submap_points(66))
    robot.move(6, 0.0)
    robot.publish()

    def always_missing(state, slot):
        raise deployment_raster._MissingChunk(state.slots[slot].placement)

    monkeypatch.setattr(refresher, "_subtract", always_missing)
    robot.put(0, submap_points(67), revision=2)
    robot.publish()
    report = tick(fleet, 1.0)
    assert report["status"] == "skipped" and "keep disappearing" in report["detail"]
    assert refresher.streams[scope].cursor == cursor


def test_no_png_is_encoded_on_the_event_loop(fleet, monkeypatch):
    """Round 2 #5: a request while the refresher encodes gets the previous
    publication's bytes; after the PNGs are evicted, the request encodes in
    a worker thread. The encoder never runs on the loop's thread."""
    scope = scope_of(fleet["session"])
    before = asyncio.run(map_routes.get_optimized_map(scope))
    threads, entered, release = [], threading.Event(), threading.Event()
    original = output.grid_png

    def blocking(*args):
        threads.append(threading.get_ident())
        if not release.is_set():
            entered.set()
            assert release.wait(10)
        return original(*args)

    monkeypatch.setattr(output, "grid_png", blocking)
    robot = fleet["robots"]["robot_0"]
    robot.put(6, submap_points(3))
    robot.move(6, 0.0)
    robot.publish()
    worker = threading.Thread(target=tick, args=(fleet, 1.0))
    worker.start()
    try:
        assert entered.wait(10)

        async def request():
            return threading.get_ident(), await map_routes.get_optimized_map(scope)

        loop_thread, during = asyncio.run(request())
        assert during.body == before.body  # the previous publication, whole
        assert loop_thread not in threads
    finally:
        release.set()
        worker.join()
    after = asyncio.run(map_routes.get_optimized_map(scope))
    assert after.body != before.body and after.headers["X-Map-Seq"] != "1"
    # Evicted: the request encodes, in a worker thread.
    map_routes._drop_optimized_png_cache()
    threads.clear()
    loop_thread, evicted = asyncio.run(request())
    assert evicted.body == after.body
    assert threads and loop_thread not in threads


def test_raster_tiles_ignores_ceiling_above_origin():
    from swarmdeck_server.api import raster_tiles

    ceiling = np.array(
        [[1.1, 1.1, 1.4], [1.1, 1.1, 1.4], [1.1, 1.1, 2.0], [1.1, 1.1, 2.0]],
        dtype=np.float64,
    )
    wall = np.array(
        [[2.1, 1.1, 0.0]] * 5 + [[2.1, 1.1, 0.5]] * 5,
        dtype=np.float64,
    )
    points = np.vstack([ceiling, wall])
    origins = np.array([[0.0, 0.0, 0.0]], dtype=np.float64)
    spans = np.array([[0, len(points)]], dtype=np.int64)
    item = raster_tiles.contribution(points, origins, spans)
    grid = raster_tiles.ScopeGrid()
    for tile, counts in item.tiles.items():
        grid.write(tile, raster_tiles.classify(counts))
    meta, cells, _ = grid.snapshot()
    assert cell_at(meta, cells, 1.1, 1.1) != raster_tiles.OCCUPIED
    assert cell_at(meta, cells, 2.1, 1.1) == raster_tiles.OCCUPIED


def test_raster_tiles_clears_transient_obstacle_in_heavily_swept_cell():
    from swarmdeck_server.api import raster_tiles

    cell_idx = 0
    z_floor = int(np.floor(0.0 / raster_tiles.ZBIN_M)) + raster_tiles.Z_OFFSET
    z_obs = int(np.floor(0.5 / raster_tiles.ZBIN_M)) + raster_tiles.Z_OFFSET
    keys = np.array(
        [
            cell_idx * raster_tiles.Z_RANGE + z_floor,
            cell_idx * raster_tiles.Z_RANGE + z_obs,
        ],
        dtype=np.int64,
    )
    transient = raster_tiles.TileCounts(
        keys=keys,
        counts=np.array([10, 1], dtype=np.int64),
        rays=np.array([cell_idx], dtype=np.int64),
        ray_counts=np.array([10], dtype=np.int64),
    )
    assert raster_tiles.classify(transient)[0, 0] == raster_tiles.FREE

    persistent = raster_tiles.TileCounts(
        keys=keys,
        counts=np.array([10, 6], dtype=np.int64),
        rays=np.array([cell_idx], dtype=np.int64),
        ray_counts=np.array([10], dtype=np.int64),
    )
    assert raster_tiles.classify(persistent)[0, 0] == raster_tiles.OCCUPIED
