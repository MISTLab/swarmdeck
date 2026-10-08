import copy
import pytest
from tools.phase2_acceptance import check_phase2, ROBOTS
from tools.exploration_map_metrics import metric


def run(name, area):
    return dict(
        complete=True,
        evidence_mode="trial",
        _run=dict(
            name=name,
            start=dict(
                sim_s=0,
                exploration_architecture="v2",
                robots=list(ROBOTS),
                drones=["robot_4"],
                parameters=dict(SWARMDECK_CONFIG="5robot_subt_drone_v2.yaml"),
            ),
            end=dict(sim_s=900),
            commands=[
                dict(sim_s=0, command=dict(type="start_explore")),
                dict(sim_s=900, command=dict(type="stop_explore")),
            ],
        ),
        metrics=dict(
            ground_area_m2_per_robot_min=metric(
                area, "m2/ground-robot/min", sample_count=4
            )
        ),
        robots={
            r: dict(
                sessions={
                    "s": dict(
                        revisit_fraction=metric(0.05, "fraction"),
                        false_done=metric(0, "count"),
                    )
                }
            )
            for r in ROBOTS
        },
    )


def evidence():
    return [run(f"candidate-{i}", 3) for i in range(3)], [
        run(f"baseline-{i}", 2) for i in range(3)
    ]


def test_three_independent_pairs_pass():
    scores, baselines = evidence()
    assert check_phase2(scores, baselines)["accepted"]


@pytest.mark.parametrize(
    "failure",
    [
        "low_gain",
        "drone_revisit",
        "ground_revisit",
        "false_done",
        "missing_area",
        "short",
        "teleop",
        "duplicate",
        "unknown",
        "baseline_zero",
    ],
)
def test_no_averaging_or_missing_evidence_passes(failure):
    scores, baselines = evidence()
    s = scores[0]
    if failure == "low_gain":
        s["metrics"]["ground_area_m2_per_robot_min"]["value"] = 2.99
        scores[1]["metrics"]["ground_area_m2_per_robot_min"]["value"] = 100
    if failure == "drone_revisit":
        s["robots"]["robot_4"]["sessions"]["s"]["revisit_fraction"]["value"] = 0.101
    if failure == "ground_revisit":
        s["robots"]["robot_0"]["sessions"]["s"]["revisit_fraction"]["value"] = 0.151
    if failure == "false_done":
        s["robots"]["robot_1"]["sessions"]["s"]["false_done"]["value"] = 1
    if failure == "missing_area":
        s["metrics"]["ground_area_m2_per_robot_min"]["complete"] = False
    if failure == "short":
        s["_run"]["end"]["sim_s"] = 899
    if failure == "teleop":
        s["_run"]["commands"].append(dict(command=dict(type="set_mode", mode="teleop")))
    if failure == "duplicate":
        s["_run"]["name"] = baselines[0]["_run"]["name"]
    if failure == "unknown":
        s["robots"]["robot_0"]["sessions"]["s"]["revisit_fraction"]["value"] = None
    if failure == "baseline_zero":
        baselines[0]["metrics"]["ground_area_m2_per_robot_min"]["value"] = 0
    assert not check_phase2(scores, baselines)["accepted"]


def test_requires_three_fresh_pairs():
    a, b = evidence()
    assert not check_phase2(a[:2], b)["accepted"]


def test_only_certified_upper_revisit_bound_can_qualify():
    a, b = evidence()
    item = a[0]["robots"]["robot_0"]["sessions"]["s"]["revisit_fraction"]
    item.update(
        source="conservative_bound",
        interpretation="upper_bound",
        value=0.15,
        upper_bound=0.15,
    )
    assert check_phase2(a, b)["accepted"]
    item["upper_bound"] = 0.16
    assert not check_phase2(a, b)["accepted"]


def test_preparation_does_not_count_as_exploration():
    a, b = evidence()
    a[0]["_run"]["commands"][0]["sim_s"] = 60
    assert not check_phase2(a, b)["accepted"]
