"""Offline geometry checks with asynchronous peer epochs and a tilted axis."""

import hashlib
import json
import math
import pytest

from ideas_map_geometry import analyze, main, records
from autonomy.map_epochs import robot_run_id

MISSION = "00000000-0000-4000-8000-000000000001"


def sample(t=1000):
    rows = {}
    for i in (0, 1):
        name = f"robot_{i}"
        rows[name] = dict(
            robot_id=name,
            run_id=robot_run_id(MISSION, name, i),
            robot_map_epoch=i,
            map_epoch=i,
            mapping_graph_revision=5,
            mission_id=MISSION,
            navigation_frame=name + "/odom",
            component_id="shared",
            solution_order=[3 + i, 0],
            pose=dict(x=0, y=0, z=3 * i, yaw=0),
            online=True,
            authority_age_s=0.1,
            telemetry_age_s=0.2,
            t_wall=t / 1000,
            T_component_navigation=[
                [0, 0, 1, 10 + i],
                [0, 1, 0, -3],
                [-1, 0, 0, 0],
                [0, 0, 0, 1],
            ],
        )
    return dict(utc=t, rtt=0.1, rows=rows)


def event(seq=0, t=1000, d=5):
    return dict(
        utc=t,
        kind="world_poses",
        seq=seq,
        ms=t,
        data=dict(sim_s=t / 2000, poses={"robot_0": [0, 0], "robot_1": [0, d]}),
    )


def test_project_xyz_then_measure_xy():
    result = analyze(
        [sample(), sample(2000)], [event(), event(1, 2250, 7)], MISSION, 1, 0.25
    )
    assert result["matched"] == 2
    assert result["sim_s"] == [0.5, 1.125]
    assert result["max_observed_offset_s"] == 0.25
    assert result["max_gap_s"] == 1
    assert result["distance_residuals"] == pytest.approx(
        dict(n=2, rmse_m=math.sqrt(5), p95_abs_m=3)
    )


@pytest.mark.parametrize(
    "changes",
    [
        dict(mission_id="other"),
        dict(robot_id="robot_0"),
        dict(map_epoch=-1),
        dict(mapping_graph_revision=False),
        dict(t_wall=3.2),
        dict(robot_map_epoch=0),
        dict(run_id="wrong"),
        dict(navigation_frame="robot_0/odom"),
        dict(solution_order=[5, 1]),
        dict(component_id="other"),
        dict(authority_age_s=0.5),
        dict(telemetry_age_s=0.95),
        dict(online=False),
        dict(t_wall=True),
        dict(pose=dict(x=float("nan"), y=1, z=0, yaw=0)),
        dict(
            T_component_navigation=[
                [1, 0, 0, 0],
                [0, 1, 0, 0],
                [0, 0, -1, 0],
                [0, 0, 0, 1],
            ]
        ),
        dict(
            T_component_navigation=[
                [1, 0, 0, 0],
                [0, 1, 0, 0],
                [0, 0, 2, 0],
                [0, 0, 0, 1],
            ]
        ),
    ],
)
def test_invalid_fleet_sample_is_excluded(changes):
    snap = sample()
    snap["rows"]["robot_1"].update(changes)
    result = analyze([snap], [event()], MISSION, 1, 0.5)
    assert result["matched"] == 0
    assert result["distance_residuals"] is None
    assert sum(result["rejected"].values()) == 1


def test_duplicates_stale_and_epoch_regressions():
    regression = sample(2000)
    regression["rows"]["robot_1"]["map_epoch"] = 0
    duplicate = sample(2100)
    duplicate["rows"]["robot_1"]["t_wall"] = 1
    result = analyze(
        [sample(), sample(), sample(1050), sample(1400), regression, duplicate],
        [event(), event(1, 2000)],
        MISSION,
        1,
        0.25,
    )
    assert result["matched"] == 1
    assert sum(result["rejected"].values()) == 5


@pytest.mark.parametrize(
    "change", [dict(mapping_graph_revision=4), dict(solution_order=[2, 0])]
)
def test_revision_rollback(change):
    snap = sample(2000)
    snap["rows"]["robot_1"].update(change)
    result = analyze([sample(), snap], [event(), event(1, 2000)], MISSION, 1, 0.25)
    assert result["matched"] == 1
    assert result["mapping_samples"] == 2


@pytest.mark.parametrize("age,offset", [(0, 1), (1, -1), (1, float("nan"))])
def test_invalid_bounds(age, offset):
    with pytest.raises(ValueError):
        analyze([sample()], [event()], MISSION, age, offset)


@pytest.mark.parametrize(
    "bad",
    [
        event(1, 1000),
        event(0, 2000),
        event(1, 2000, float("inf")),
        dict(event(1, 2000), utc=999),
    ],
)
def test_bad_reference_fails_closed(bad):
    with pytest.raises(ValueError):
        analyze([sample()], [event(), bad], MISSION, 1, 0.5)


def test_duplicate_json_key(tmp_path):
    path = tmp_path / "mapping.jsonl"
    path.write_text('{"rows":{"robot_1":{}, "robot_1":{}}}')
    with pytest.raises(ValueError, match="duplicate"):
        list(records(path))


def test_recording_binding(tmp_path, capsys):
    path = tmp_path / "recording.json"
    mapping = tmp_path / "mapping.jsonl"
    mapping.write_text(json.dumps(sample()))
    events = [
        dict(seq=0, utc=0, kind="start", ms=0, data=None),
        event(1),
        dict(seq=2, utc=2000, kind="stop", ms=2000, data=None),
    ]
    body = json.dumps(dict(events=events, simulator_mission_id=MISSION, robots=2))
    path.write_text(
        json.dumps(dict(body=body, sha256=hashlib.sha256(body.encode()).hexdigest()))
    )
    args = [str(mapping), str(path), "--max-age-s", "1", "--max-offset-s", "0.5"]
    assert main(args) == 0
    assert json.loads(capsys.readouterr().out)["recording_bound"]
    with pytest.raises(SystemExit):
        main([*args, "--mission", "other"])
    # Both streams agreeing on a smaller cohort cannot override the recording.
    body = json.dumps(dict(events=events, simulator_mission_id=MISSION, robots=3))
    path.write_text(
        json.dumps(dict(body=body, sha256=hashlib.sha256(body.encode()).hexdigest()))
    )
    with pytest.raises(SystemExit):
        main(args)


@pytest.mark.parametrize("size", [True, 2.0, "2", 1, 7])
def test_bound_fleet_size_must_be_valid(size):
    with pytest.raises(ValueError, match="robot count"):
        analyze([sample()], [event()], MISSION, 1, 0.5, expected_robots=size)


def test_bound_world_omission_after_valid_sample():
    missing = event(1, 2000)
    del missing["data"]["poses"]["robot_1"]
    with pytest.raises(ValueError, match="world fleet"):
        analyze([sample()], [event(), missing], MISSION, 1, 0.5, expected_robots=2)


def test_bound_mapping_omission_after_valid_sample():
    missing = sample(2000)
    del missing["rows"]["robot_1"]
    with pytest.raises(ValueError, match="mapping fleet"):
        analyze(
            [sample(), missing],
            [event(), event(1, 2000)],
            MISSION,
            1,
            0.5,
            expected_robots=2,
        )


def test_response_stamp_is_only_a_server_timestamp():
    later = sample(2000)
    later["rows"]["robot_1"]["t_wall"] = 1
    result = analyze(
        [sample(), later], [event(), event(1, 2000)], MISSION, 1, 0.5, expected_robots=2
    )
    assert result["rejected"] == {"non-increasing server response time": 1}
