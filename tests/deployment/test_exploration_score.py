"""Offline exploration scorer contracts; fixtures use recorder/archive formats."""

import csv
import hashlib
import io
import json
import os
from pathlib import Path
import shutil
import struct
import tarfile

import pytest

from tools.exploration_score import score_run
from tools.exploration_map_metrics import map_metrics

BOOT = "0123456789ab4def8123456789abcdef"
IDENTITY = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]


def event(kind, stamp, payload, robot="robot_0", session="s", seq=0):
    return dict(
        v=1,
        kind=kind,
        robot_id=robot,
        stamp=stamp,
        wall=stamp,
        boot=BOOT,
        seq=seq,
        payload={"session_id": session, **payload},
    )


def write_run(run, events=(), rows=(), drones=("robot_4",)):
    run.mkdir(exist_ok=True)
    (run / "start.json").write_text(
        json.dumps(
            dict(
                sim_s=0,
                wall_s=0,
                robots=["robot_0", "robot_1", "robot_4"],
                drones=list(drones),
                parameters={"minutes": 2},
                exploration_architecture="v2",
                world_from_navigation={
                    r: [0, 0, 0, 0] for r in ("robot_0", "robot_1", "robot_4")
                },
            )
        )
    )
    (run / "end.json").write_text(json.dumps(dict(sim_s=120, wall_s=120)))
    with (run / "exploration_events.jsonl").open("w") as f:
        for i, e in enumerate(events):
            f.write(json.dumps({**e, "seq": i}) + "\n")
    with (run / "trajectory.csv").open("w") as f:
        writer = csv.writer(f)
        writer.writerow(["sim_s", "wall_s", "robot", "x", "y", "z", "yaw"])
        for t, robot, x, y, z in rows:
            writer.writerow([t, t, robot, x, y, z, 0])


def grid(points):
    surfaces = [(int(x / 0.2), int(y / 0.2), z) for x, y, z in points]
    free = [(x, y, k) for x, y, z in surfaces for k in (1, 2)]
    meta = dict(
        resolution_m=0.2,
        occupied_count=0,
        free_count=len(free),
        surface_count=len(surfaces),
    )
    header = json.dumps(meta).encode()
    return (
        b"SDMGRID1"
        + struct.pack("<I", len(header))
        + header
        + b"".join(struct.pack("<qqq", *p) for p in free)
        + b"".join(struct.pack("<qqd", *p) for p in surfaces)
    )


def map_archive(run, *, bad_hash=False, foreign_only=False):
    """Two ground robots: 32 m² each; one shared 4 m cell of four total."""
    files = {}
    for robot, xs in (("robot_0", range(40)), ("robot_1", range(20, 60))):
        # 800 20 cm floor columns = 32 m². Cell union {0,1,2,3}, shared {1}.
        points = [(x * 0.2 + 0.1, y * 0.2 + 0.1, 0.01) for x in xs for y in range(20)]
        if robot == "robot_1":
            points = [(x + (4 if x >= 10 else 0), y, z) for x, y, z in points]
        raw = (
            b"SDXYZ1\0\0"
            + struct.pack("<Q", len(points))
            + b"".join(struct.pack("<fff", *p) for p in points)
        )
        digest = hashlib.sha256(raw).hexdigest()
        chunk = dict(
            sha256=digest,
            encoding="application/vnd.swarmdeck.xyz-f32.v1",
            size_bytes=len(raw),
            point_count=len(points),
        )
        source = dict(
            snapshot_id="snapshot",
            manifests=[
                dict(
                    graph_revision={"component_id": "c"},
                    submaps=[
                        dict(
                            submap_id={
                                "robot_id": (
                                    "robot_1"
                                    if foreign_only and robot == "robot_0"
                                    else robot
                                ),
                                "session_id": "s",
                                "seq": 0,
                            },
                            T_component_submap=IDENTITY,
                            chunks=[chunk],
                        )
                    ],
                )
            ],
        )
        source_raw = json.dumps(source).encode()
        sdpg = grid(points)
        root = f"m/{robot}/planning/mola"
        files[f"m/{robot}/geometry/chunks/{digest}"] = raw
        files[f"{root}/source.json"] = source_raw
        files[f"{root}/components/c.sdpg"] = sdpg
        files[f"{root}/index.json"] = json.dumps(
            dict(
                source_snapshot_id="snapshot",
                source_sha256=hashlib.sha256(source_raw).hexdigest(),
                artifacts=[
                    dict(
                        component_id="c",
                        revision=1,
                        planner=dict(
                            path="components/c.sdpg",
                            sha256=(
                                "0" * 64
                                if bad_hash
                                else hashlib.sha256(sdpg).hexdigest()
                            ),
                        ),
                    )
                ],
            )
        ).encode()
    with tarfile.open(run / "peer_maps-m.tgz", "w:gz") as tar:
        for name, raw in files.items():
            info = tarfile.TarInfo(name)
            info.size = len(raw)
            tar.addfile(info, io.BytesIO(raw))
    # Baseline is an explicitly empty coherent source, not an assumed empty map.
    for name, stamp in (("0000", 0), ("0001", 120)):
        directory = run / "snapshots" / name
        directory.mkdir(parents=True)
        (directory / "clock.json").write_text(json.dumps({"sim_s": stamp}))
        (directory / "fleet.json").write_text(
            json.dumps(
                {
                    "robots": [
                        dict(
                            robot_id=r,
                            live_mapping={
                                "component_id": "c",
                                "T_component_navigation": IDENTITY,
                            },
                        )
                        for r in ("robot_0", "robot_1")
                    ]
                }
            )
        )
        for r in ("robot_0", "robot_1"):
            import gzip

            subdir = directory / r
            subdir.mkdir()
            source = json.loads(files[f"m/{r}/planning/mola/source.json"])
            if stamp == 0:
                source["manifests"][0]["submaps"] = []
            raw = json.dumps(source).encode()
            with gzip.open(subdir / "source.json.gz", "wb") as f:
                f.write(raw)
            index = json.loads(files[f"m/{r}/planning/mola/index.json"])
            index["source_sha256"] = hashlib.sha256(raw).hexdigest()
            (subdir / "index.json").write_text(json.dumps(index))


def metrics(run, robot="robot_0", session="s"):
    return score_run(run)["robots"][robot]["sessions"][session]


def test_score_exact_synthetic_metrics(tmp_path):
    events = [
        event(
            "local_request",
            0,
            dict(request_id="q", continuation=False, pose=[0, 0, 0], stamp=0),
        )
    ]
    for i in range(1, 6):
        events.append(
            event(
                "local_plan",
                i,
                dict(
                    request_id=str(i),
                    duration_ms=i,
                    outcome="path",
                    path_length_m=12,
                    map_revision=i,
                ),
            )
        )
    for i, phase in enumerate(("reached", "reached", "failed", "cancelled")):
        events += [
            event(
                "local_exec",
                10 + i * 10,
                dict(route_id=str(i), phase="started", route_length_m=12),
            ),
            event(
                "local_exec",
                15 + i * 10,
                dict(route_id=str(i), phase=phase, route_length_m=12),
            ),
        ]
    # 100 moving one-second intervals; follows for 10, never twice for peers.
    rows = []
    for t in range(121):
        x = 0 if t < 21 else (t - 20) * 0.2
        rows.extend(
            [
                (t, "robot_0", x, 0, 0),
                (t, "robot_1", x + 2, 0 if 31 <= t <= 41 else 10, 0),
                (t, "robot_4", 0 if t < 30 else 5 + (t - 30) * 25 / 90, 20, 0),
            ]
        )
    write_run(tmp_path, events, rows)
    map_archive(tmp_path)
    score = metrics(tmp_path)
    assert score["area_m2_per_min"]["value"] == 16.0
    # Supervisor: phase 2 owns certification, so no invented certificate fixture.
    assert score["revisit_fraction"]["value"] is None
    assert score["revisit_fraction"]["reason"] == "requires_phase2_coverage"
    assert [
        score[k]["value"] for k in ("goals_reached", "goals_failed", "goals_cancelled")
    ] == [2, 1, 1]
    assert score["drone_lead"]["value"] == 1.5
    assert score["cell_overlap"]["value"] == 0.25
    assert score["following_fraction"]["value"] == pytest.approx(0.10)
    assert (
        metrics(tmp_path, "robot_4", "unattributed")["start_departure_s"]["value"] == 30
    )
    assert score["timing"]["value"]["local"]["p95_ms"] == 5


def test_unknown_metrics_are_null(tmp_path):
    write_run(tmp_path)
    start = json.loads((tmp_path / "start.json").read_text())
    start["exploration_architecture"] = "legacy"
    (tmp_path / "start.json").write_text(json.dumps(start))
    shutil.copy(
        Path(__file__).parent / "fixtures/exploration_il3_excerpt.log",
        tmp_path / "mgg.log",
    )
    score = score_run(tmp_path)["metrics"]
    for name in (
        "revisit_fraction",
        "false_done",
        "area_m2_per_min",
        "goals_reached",
        "collision_count",
    ):
        assert score[name]["value"] is None
        assert score[name]["reason"]


def test_session_filtering(tmp_path):
    request = lambda s, t: event(
        "local_request",
        t,
        dict(request_id="q", continuation=False, pose=[0, 0, 0], stamp=t),
        session=s,
    )
    started = lambda s, t, phase: event(
        "local_exec",
        t,
        dict(route_id="same", phase=phase, route_length_m=12),
        session=s,
    )
    write_run(
        tmp_path,
        [
            request("old", 0),
            started("old", 1, "started"),
            request("new", 10),
            started("new", 11, "started"),
            started("old", 12, "reached"),
        ],
    )
    assert metrics(tmp_path, session="new")["goals_reached"]["value"] == 0
    assert metrics(tmp_path, session="old")["goals_reached"]["value"] == 1
    assert metrics(tmp_path, session="new")["long_route_success"]["value"] is None


def test_c9_geometry_persistence_and_proxy(tmp_path):
    rows = [(t, "robot_0", 4.1 if 10 <= t < 20 else 0, 0, 0) for t in range(121)]
    write_run(tmp_path, rows=rows)
    score = metrics(tmp_path, session="unattributed")
    assert score["start_departure_s"]["value"] is None
    assert score["revisit_first_visit_60s"]["source"] == "proxy"
    rows = [(t, "robot_0", 4.1 if t >= 30 else 0, 0, 0) for t in range(121)]
    write_run(tmp_path, rows=rows)
    assert metrics(tmp_path, session="unattributed")["start_departure_s"]["value"] == 30
    write_run(tmp_path, rows=[r for r in rows if r[0] < 50 or r[0] > 80])
    assert (
        metrics(tmp_path, session="unattributed")["start_departure_s"]["value"] is None
    )


def test_handover_acceptance_is_not_completion(tmp_path):
    e = event(
        "handover",
        0,
        dict(
            goal_id="g",
            phase="started",
            route_length_m=15,
            outcome="accepted",
            outgoing_request_id="a",
            incoming_request_id="b",
        ),
    )
    write_run(tmp_path, [e])
    assert metrics(tmp_path)["goals_reached"]["value"] == 0
    write_run(
        tmp_path,
        [
            e,
            event("handover", 2, dict(goal_id="g", phase="reached", route_length_m=15)),
        ],
    )
    assert metrics(tmp_path)["goals_reached"]["value"] == 1


@pytest.mark.parametrize("kind", ["handover", "goal", "local_exec"])
def test_execution_retry_counts_each_attempt(tmp_path, kind):
    identity = {"route_id" if kind == "local_exec" else "goal_id": 7}
    write_run(
        tmp_path,
        [
            event(
                kind, t, dict(**identity, phase=phase, route_length_m=15, reason="test")
            )
            for t, phase in enumerate(("started", "failed", "started", "reached"))
        ],
    )
    score = metrics(tmp_path)
    assert score["goals_failed"]["value"] == 1
    assert score["goals_reached"]["value"] == 1
    assert score["goals_reached"]["sample_count"] == 2
    assert score["long_route_success"]["value"] == 0.5
    assert score["unpaired_terminal"]["value"] == 0


@pytest.mark.parametrize("kind", ["handover", "goal", "local_exec"])
def test_execution_unpaired_terminal_is_reported(tmp_path, kind):
    identity = {"route_id" if kind == "local_exec" else "goal_id": 7}
    write_run(
        tmp_path,
        [
            event(
                kind, t, dict(**identity, phase=phase, route_length_m=15, reason="test")
            )
            for t, phase in enumerate(("failed", "started", "reached", "reached"))
        ],
    )
    score = metrics(tmp_path)
    assert score["unpaired_terminal"]["value"] == 2
    assert score["goals_failed"]["value"] == 0
    assert score["goals_reached"]["value"] == 1
    assert score["goals_reached"]["sample_count"] == 1
    assert score["long_route_success"]["value"] == 1


@pytest.mark.parametrize(
    "name,link", [("../escape", False), ("/absolute", False), ("safe/link", True)]
)
def test_archive_escape_and_hash_mismatch_rejected(tmp_path, name, link):
    write_run(tmp_path)
    with tarfile.open(tmp_path / "peer_maps-m.tgz", "w:gz") as tar:
        info = tarfile.TarInfo(name)
        if link:
            info.type = tarfile.SYMTYPE
            info.linkname = "outside"
        tar.addfile(info, io.BytesIO())
    with pytest.raises(ValueError):
        score_run(tmp_path)
    map_archive(tmp_path, bad_hash=True)
    with pytest.raises(ValueError, match="hash"):
        score_run(tmp_path)


def test_truncated_events_do_not_pass(tmp_path):
    write_run(tmp_path)
    (tmp_path / "exploration_events.jsonl").write_text('{"v":1')
    with pytest.raises(ValueError):
        score_run(tmp_path)


def test_il3_excerpt_counts_are_exact(tmp_path):
    shutil.copy(
        Path(__file__).parent / "fixtures/exploration_il3_excerpt.log",
        tmp_path / "mgg.log",
    )
    score = score_run(tmp_path, evidence_mode="il3")["metrics"]
    assert score["ground_requests"]["value"] == 3
    assert score["zero_pose_requests"]["value"] == 1


@pytest.mark.parametrize("evidence_mode", ["trial", "il3"])
def test_unpaired_terminal_schema_without_native_evidence(tmp_path, evidence_mode):
    write_run(tmp_path)
    shutil.copy(
        Path(__file__).parent / "fixtures/exploration_il3_excerpt.log",
        tmp_path / "mgg.log",
    )
    report = score_run(tmp_path, evidence_mode=evidence_mode)
    empty = report["metrics"]["unpaired_terminal"]
    assert empty["value"] is None
    assert empty["unit"] == "count"
    assert empty["reason"]
    if evidence_mode == "il3":
        assert report["robots"]
        for robot in report["robots"].values():
            assert robot["sessions"]["il3"]["unpaired_terminal"] == empty


def test_il3_full_evidence_regression():
    path = os.environ.get("IL3_EVIDENCE")
    if not path:
        pytest.skip("requires opt-in IL3_EVIDENCE; not an acceptance pass")
    result = score_run(Path(path), evidence_mode="il3")
    score = result["metrics"]
    for name, value in dict(
        ground_requests=566,
        zero_pose_requests=222,
        pose_count_mode=13,
        pose_count_mode_frequency=59,
        poses_11_to_14=162,
        poses_at_least_25=16,
        drone_requests=442,
        home_unreachable=332,
        largest_done_frontier_count=175,
    ).items():
        assert score[name]["value"] == value, name
    drone = result["robots"]["robot_4"]["sessions"]["il3"]
    assert drone["revisit_first_visit_60s"]["value"] == 69 / 213
    assert drone["revisit_first_visit_60s"]["sample_count"] == 213
    assert drone["visited_cells"]["value"] == 70
    assert drone["start_departure_s"]["value"] == pytest.approx(66.902, abs=1e-3)
    assert drone["first_exit_s"]["value"] == pytest.approx(25.901, abs=1e-3)


def test_native_execution_status_timing_mesh_and_safety(tmp_path):
    request = event(
        "local_request",
        0,
        dict(request_id="q", continuation=False, pose=[0, 0, 0], stamp=0),
    )
    events = [
        request,
        event("local_exec", 2, dict(route_id="r", phase="started", route_length_m=12)),
        event("local_exec", 8, dict(route_id="r", phase="reached", route_length_m=12)),
        event("local_exec", 9, dict(route_id="r", phase="reached", route_length_m=12)),
        event(
            "local_plan",
            1,
            dict(
                request_id="q",
                duration_ms=10,
                outcome="path",
                path_length_m=12,
                map_revision=1,
            ),
        ),
        event(
            "local_plan",
            2,
            dict(
                request_id="q2",
                duration_ms=20,
                outcome="no_path",
                path_length_m=None,
                map_revision=2,
            ),
        ),
        event(
            "local_status",
            1,
            dict(
                status="waiting_for_map",
                reason="pending",
                map_revision=1,
                request_id="q",
                stamp=1,
            ),
        ),
        event(
            "local_status",
            2,
            dict(
                status="blocked",
                reason="no_transform:map",
                map_revision=2,
                request_id="q2",
                stamp=2,
            ),
        ),
    ]
    # Existing Task 6a safety payloads do not contain session identity.
    for t, category in ((1, "tilt"), (3, "tilt"), (4, "collision")):
        safety = event("safety", t, dict(type=category, cause="unknown"))
        del safety["payload"]["session_id"]
        events.append(safety)
    for t, value in ((0, 0), (5, 100), (10, 20)):
        events.append(
            event(
                "mesh",
                t,
                {
                    "robot_0": {
                        "robot_1": {
                            "scan": dict(
                                delivered_bytes=value,
                                delivered_msgs=value // 10,
                                drops={"budget": value // 20},
                            )
                        }
                    }
                },
            )
        )
        del events[-1]["payload"]["session_id"]
    rows = [
        (t, "robot_0", t if t <= 2 else (2 if t <= 5 else t - 3), 0, 0)
        for t in range(11)
    ]
    write_run(tmp_path, events, rows)
    score = metrics(tmp_path)
    assert score["idle_s"]["value"] == 4
    assert score["stopped_s"]["value"] == 3
    assert score["stops_per_100m"]["value"] == pytest.approx(100 / 3)
    assert score["goals_reached"]["value"] == 1
    assert score["long_route_success"]["value"] == 1
    assert score["no_path_ratio"]["value"] == 0.5
    assert score["median_path_length_m"]["value"] == 12
    assert score["statuses"]["value"] == {"waiting_for_map": 1, "blocked": 1}
    assert score["planner_tilt_count"]["value"] == 1
    assert score["collision_count"]["value"] == 1
    fleet = score_run(tmp_path)["metrics"]
    delivered = next(
        r for r in fleet["mesh"]["value"] if r["counter"] == "delivered_bytes"
    )
    assert delivered["delta"] == 120
    assert delivered["rate_per_s"] == 12


def native_local_plan(stamp, outcome, reason, length=None):
    """A local_plan payload as mgg_ros::localPlanPayload writes it."""
    payload = dict(
        request_id="q",
        duration_ms=12.5,
        map_revision=stamp,
        checks_complete=True,
        reason=reason,
        outcome=outcome,
        path_length_m=length,
    )
    if outcome == "path":
        payload.update(epoch=7, sequence_id=stamp, extension_m=length, reverse_m=0)
    return event("local_plan", stamp, payload)


def test_no_path_ratio_counts_every_native_cycle_without_a_path(tmp_path):
    events = [
        event(
            "local_request",
            0,
            dict(request_id="q", continuation=False, pose=[0, 0, 0], stamp=0),
        ),
        native_local_plan(1, "path", "certified local path", 7.5),
        native_local_plan(2, "blocked", "target has no certified local route"),
        native_local_plan(3, "blocked", "no_transform:map"),
        native_local_plan(4, "waiting_for_map", "goal_ground_unknown"),
        # The native producer reports NO_LOCAL_TARGET as outcome no_path.
        native_local_plan(5, "no_path", "observed local window has no gain"),
    ]
    write_run(tmp_path, events, [(t, "robot_0", t, 0, 0) for t in range(6)])
    score = metrics(tmp_path)
    assert score["no_path_ratio"]["value"] == pytest.approx(4 / 5)
    assert score["no_path_ratio"]["sample_count"] == 5
    assert score["waiting_for_map_ratio"]["value"] == pytest.approx(1 / 5)
    assert score["waiting_for_map_ratio"]["sample_count"] == 5
    assert score["median_path_length_m"]["value"] == 7.5


def test_extraction_warning_is_unknown_not_zero(tmp_path):
    write_run(
        tmp_path,
        [event("local_exec", 1, dict(route_id="r", phase="started", route_length_m=1))],
    )
    (tmp_path / "exploration_events_stats.json").write_text(
        json.dumps({"warning_count": 1})
    )
    report = score_run(tmp_path)
    assert report["complete"] is False
    assert report["metrics"]["goals_reached"]["value"] is None
    assert report["reason"] == "truncated_exploration_telemetry"


def test_missing_provenance_or_baseline_is_not_zero_area(tmp_path):
    write_run(tmp_path)
    map_archive(tmp_path)
    shutil.rmtree(tmp_path / "snapshots/0000")
    assert (
        map_metrics(tmp_path)["robots"]["robot_0"]["area_m2_per_min"]["value"] is None
    )


@pytest.mark.parametrize("damage", ["chunk_hash", "truncated_tar", "link"])
def test_corrupt_map_evidence_rejected(tmp_path, damage):
    write_run(tmp_path)
    map_archive(tmp_path)
    archive = tmp_path / "peer_maps-m.tgz"
    if damage == "truncated_tar":
        archive.write_bytes(archive.read_bytes()[:200])
    elif damage == "link":
        (tmp_path / "elsewhere").symlink_to("/tmp")
    else:
        with tarfile.open(archive) as tar:
            files = [(m, tar.extractfile(m).read()) for m in tar if m.isfile()]
        with tarfile.open(archive, "w:gz") as tar:
            for m, data in files:
                if "/geometry/chunks/" in m.name:
                    data = data[:-1] + bytes([data[-1] ^ 1])
                tar.addfile(m, io.BytesIO(data))
    with pytest.raises(ValueError):
        score_run(tmp_path)


def test_real_epoch_archive_geometry_symlink_scores(tmp_path):
    write_run(tmp_path)
    map_archive(tmp_path)
    archive = tmp_path / "peer_maps-m.tgz"
    with tarfile.open(archive) as tar:
        files = [(m, tar.extractfile(m).read()) for m in tar if m.isfile()]
    with tarfile.open(archive, "w:gz") as tar:
        for robot in ("robot_0", "robot_1"):
            target = tarfile.TarInfo(f"m/{robot}/runs/run-id/geometry")
            target.type = tarfile.DIRTYPE
            tar.addfile(target)
            link = tarfile.TarInfo(f"m/{robot}/geometry")
            link.type = tarfile.SYMTYPE
            link.linkname = "runs/run-id/geometry"
            tar.addfile(link)
        for m, raw in files:
            if "/geometry/chunks/" in m.name:
                m.name = m.name.replace(
                    "/geometry/chunks/", "/runs/run-id/geometry/chunks/"
                )
            tar.addfile(m, io.BytesIO(raw))
    assert map_metrics(tmp_path)["robots"]["robot_0"]["area_m2_per_min"]["value"] == 16


@pytest.mark.parametrize(
    "target,kind",
    [
        ("/m/robot_0/data", tarfile.SYMTYPE),
        ("../../outside", tarfile.SYMTYPE),
        ("../robot_1/data", tarfile.SYMTYPE),
        ("missing", tarfile.SYMTYPE),
        ("data", tarfile.LNKTYPE),
        ("data", tarfile.CHRTYPE),
        ("geometry", tarfile.SYMTYPE),
    ],
)
def test_unsafe_epoch_links_rejected(tmp_path, target, kind):
    write_run(tmp_path)
    with tarfile.open(tmp_path / "peer_maps-m.tgz", "w:gz") as tar:
        for robot in ("robot_0", "robot_1"):
            info = tarfile.TarInfo(f"m/{robot}/data")
            info.type = tarfile.DIRTYPE
            tar.addfile(info)
        link = tarfile.TarInfo("m/robot_0/geometry")
        link.type = kind
        link.linkname = target
        tar.addfile(link)
    with pytest.raises(ValueError):
        score_run(tmp_path)


def test_analyze_preserves_old_metrics_and_adds_exploration_v2(tmp_path):
    from tools.sim_trial import analyze

    e = event(
        "local_plan",
        1,
        dict(
            request_id="q",
            duration_ms=12,
            outcome="path",
            path_length_m=8,
            map_revision=1,
        ),
    )
    write_run(tmp_path, rows=[(t, "robot_0", t, 0, 0) for t in range(121)])
    (tmp_path / "logs").mkdir()
    (tmp_path / "logs/native.log").write_text("SDEVT1 " + json.dumps(e) + "\n")
    result = analyze(tmp_path)
    assert result["sim_duration_s"] == 120
    assert result["distance_m"] == 120
    assert (
        result["exploration_v2"]["robots"]["robot_0"]["sessions"]["s"][
            "median_path_length_m"
        ]["value"]
        == 8
    )


@pytest.mark.parametrize(
    "row", ["1,1,robot_0,broken,0,0,0", "1,1,robot_0,nan,0,0,0", "1,1,robot_0,0"]
)
def test_malformed_trajectory_cannot_certify_zero_motion(tmp_path, row):
    write_run(
        tmp_path,
        [
            event(
                "local_exec", 0, dict(route_id="r", phase="started", route_length_m=12)
            )
        ],
    )
    with (tmp_path / "trajectory.csv").open("a") as f:
        f.write(row + "\n")
    with pytest.raises(ValueError, match="trajectory"):
        score_run(tmp_path)


def test_fractional_execution_boundaries_and_motion_gaps(tmp_path):
    events = [
        event(
            "local_request",
            0,
            dict(request_id="q", continuation=False, pose=[0, 0, 0], stamp=0),
        ),
        event(
            "local_exec", 0.5, dict(route_id="r", phase="started", route_length_m=12)
        ),
        event(
            "local_exec", 2.5, dict(route_id="r", phase="reached", route_length_m=12)
        ),
    ]
    rows = [(t, "robot_0", 0, 0, 0) for t in range(4)]
    write_run(tmp_path, events, rows)
    score = metrics(tmp_path)
    assert score["idle_s"]["value"] == 1
    assert score["stopped_s"]["value"] == 2
    write_run(tmp_path, events, [rows[0], (5, "robot_0", 0, 0, 0)])
    score = metrics(tmp_path)
    assert score["stopped_s"]["value"] is None
    assert score["stopped_s"]["complete"] is False


def test_fused_map_does_not_count_as_an_independent_observer(tmp_path):
    write_run(tmp_path)
    map_archive(tmp_path, foreign_only=True)
    maps = map_metrics(tmp_path)
    assert maps["robots"]["robot_0"]["area_m2_per_min"]["value"] == 0
    assert maps["robots"]["robot_1"]["area_m2_per_min"]["value"] == 16
    assert maps["ground"]["cell_overlap"]["value"] == 0


@pytest.mark.parametrize("architecture", ["legacy", "v2", None])
@pytest.mark.parametrize("native_events", [False, True])
def test_legacy_trials_use_recorded_robot_types(tmp_path, architecture, native_events):
    events = (
        [event("goal", 1.0, {"goal_id": 1, "phase": "started", "reason": ""})]
        if native_events
        else []
    )
    write_run(tmp_path, events=events, drones=("robot_0",))
    start = json.loads((tmp_path / "start.json").read_text())
    if architecture is None:
        start.pop("exploration_architecture")
    else:
        start["exploration_architecture"] = architecture
    (tmp_path / "start.json").write_text(json.dumps(start))
    source = Path(__file__).parent / "fixtures/exploration_il3_excerpt.log"
    (tmp_path / "mgg.log").write_text(
        "".join(
            "1970-01-01T00:00:01Z " + line.split(" ", 1)[1]
            for line in source.read_text().splitlines(keepends=True)
        )
    )
    score = score_run(tmp_path)["metrics"]
    if architecture == "legacy":
        assert score["ground_requests"]["value"] == 2
        assert score["drone_requests"]["value"] == 1
    else:
        assert "ground_requests" not in score
        assert "drone_requests" not in score
    for name in ("revisit_fraction", "false_done"):
        assert score[name]["value"] is None
        assert score[name]["reason"] == "requires_phase2_coverage"


def nonempty_baseline_without_grid(run):
    """Recorder-style baseline: own geometry and floor NPY, no retained SDPG."""
    import numpy as np
    from tools import sim_trial_metrics

    baseline = run / "snapshots/0000/robot_0"
    final = run / "snapshots/0001/robot_0"
    shutil.copyfile(final / "source.json.gz", baseline / "source.json.gz")
    index = json.loads((final / "index.json").read_text())
    points = [
        (x * 0.2 + 0.1, y * 0.2 + 0.1, 0.01) for x in range(20) for y in range(20)
    ]
    raw = grid(points)
    index["artifacts"][0]["revision"] = 0
    index["artifacts"][0]["planner"]["sha256"] = hashlib.sha256(raw).hexdigest()
    (baseline / "index.json").write_text(json.dumps(index))
    meta, _, free, surfaces = sim_trial_metrics.parse_sdpg(raw)
    floor = sim_trial_metrics.floor_points(surfaces, free, meta["resolution_m"])
    path = baseline / (hashlib.sha256(b"c").hexdigest()[:16] + ".npy")
    np.save(path, floor.astype(np.float32))
    return path


def test_nonempty_baseline_uses_recorder_floor_without_archived_grid(tmp_path):
    write_run(tmp_path)
    map_archive(tmp_path)
    nonempty_baseline_without_grid(tmp_path)
    score = map_metrics(tmp_path)["robots"]["robot_0"]["area_m2_per_min"]
    assert score["value"] == 8
    assert score["complete"] is True


@pytest.mark.parametrize("floor", [[[0, 0]], [[0, 0, float("nan")]]])
def test_invalid_snapshot_floor_rejected(tmp_path, floor):
    import numpy as np

    write_run(tmp_path)
    map_archive(tmp_path)
    path = nonempty_baseline_without_grid(tmp_path)
    np.save(path, np.array(floor))
    with pytest.raises(ValueError, match="floor"):
        map_metrics(tmp_path)


def test_analyze_ignores_null_stamped_events_outside_wall_window(tmp_path):
    from tools.sim_trial import analyze

    write_run(tmp_path, rows=[(t, "robot_0", t, 0, 0) for t in range(121)])
    events = []
    for seq, wall in enumerate((-1, 60, 121)):
        e = event("safety", wall, dict(type="collision", cause="unknown"), seq=seq)
        e["stamp"] = None
        events.append(e)
    (tmp_path / "logs").mkdir()
    (tmp_path / "logs/events.log").write_text(
        "".join("SDEVT1 " + json.dumps(e) + "\n" for e in events)
    )
    result = analyze(tmp_path)
    assert result["distance_m"] == 120
    assert (tmp_path / "metrics.json").exists()
    assert (
        result["exploration_v2"]["robots"]["robot_0"]["sessions"]["s"][
            "collision_count"
        ]["value"]
        == 1
    )


def test_in_window_unmappable_event_stays_fatal(tmp_path):
    e = event("safety", 60, dict(type="collision", cause="unknown"))
    e["stamp"] = None
    write_run(tmp_path, [e], rows=[(0, "robot_0", 0, 0, 0), (120, "robot_0", 0, 0, 0)])
    with pytest.raises(ValueError, match="clock gap"):
        score_run(tmp_path)


def test_floor_height_mask_vectorized_matches_scalar_reference():
    import numpy as np
    from tools.exploration_map_metrics import _floor_height_mask

    rng = np.random.default_rng(7)
    cells = rng.integers(-100, 100, size=(200, 2))
    cells = np.unique(cells, axis=0)
    floor = np.column_stack(((cells + 0.5) * 0.2, rng.random(len(cells))))
    points = np.vstack(
        (floor, floor + [0, 0, 0.19], floor + [0, 0, 0.21], floor + [100, 100, 0])
    )
    rng.shuffle(points)
    heights = {tuple(np.floor(p[:2] / 0.2).astype(int)): p[2] for p in floor}
    expected = np.array(
        [
            abs(
                p[2]
                - heights.get(tuple(np.floor(p[:2] / 0.2).astype(int)), float("inf"))
            )
            <= 0.2
            for p in points
        ]
    )
    # A large input exercises the array path without a brittle elapsed-time gate.
    np.testing.assert_array_equal(
        _floor_height_mask(np.tile(points, (300, 1)), floor, 0.2),
        np.tile(expected, 300),
    )
    assert not _floor_height_mask(points, np.empty((0, 3)), 0.2).any()


def test_epoch_link_with_one_backslash_rejected_explicitly(tmp_path):
    write_run(tmp_path)
    with tarfile.open(tmp_path / "peer_maps-m.tgz", "w:gz") as tar:
        link = tarfile.TarInfo("m/robot_0/geometry")
        link.type = tarfile.SYMTYPE
        link.linkname = "runs\\geometry"
        tar.addfile(link)
    with pytest.raises(ValueError, match="unsafe archive link"):
        score_run(tmp_path)


def test_departure_origin_and_time_reset_for_multiple_sessions(tmp_path):
    requests = [
        event(
            "local_request",
            t,
            dict(request_id=session, continuation=False, pose=[0, 0, 0], stamp=t),
            session=session,
        )
        for session, t in (("old", 10), ("new", 50))
    ]
    rows = [
        (t, "robot_0", 0 if t < 20 else (10 if t < 60 else 15), 0, 0)
        for t in range(121)
    ]
    write_run(tmp_path, requests, rows)
    assert metrics(tmp_path, session="old")["start_departure_s"]["value"] is None
    assert metrics(tmp_path, session="new")["start_departure_s"]["value"] == 10


def test_native_scorer_attributes_coverage_to_session(tmp_path):
    def coverage(t, state="exploring", active=True):
        return event(
            "coverage_progress",
            t,
            dict(
                active=active,
                coverage_type=0,
                authoritative=True,
                pending=False,
                completion_declared=False,
                revision=dict(
                    deployment_frame="deployment",
                    map_epoch=1,
                    solution_revision=1,
                    map_revision=1,
                    solution_optimizer=0,
                    solution_origin=0,
                ),
                pose=dict(x=0, y=0, z=0),
                cell=dict(
                    x=0, y=0, z=0, layer="ground", state=state, work_complete=True
                ),
                counts=dict(
                    unseen=0,
                    exploring=1,
                    covered=0,
                    blocked=0,
                    unreachable=0,
                    pending=0,
                    eligible_work=1,
                    observed=1,
                ),
            ),
        )

    write_run(
        tmp_path,
        [coverage(0), coverage(1, "covered"), coverage(2, active=False)],
        rows=[(0, "robot_0", 0, 0, 0), (2, "robot_0", 0, 0, 0)],
    )
    result = score_run(tmp_path)
    assert result["complete"]
    assert (
        result["robots"]["robot_0"]["sessions"]["s"]["revisit_fraction"]["value"] == 0.5
    )
