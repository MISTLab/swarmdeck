import copy
import math
import pytest
from adapters.coverage_events import validate_coverage_payload
from tools.coverage_metrics import coverage_metrics, ground_area_per_robot_min


def event(t, state="exploring", active=True):
    p = dict(
        session_id="s",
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
        pose=dict(x=-0.1, y=0, z=0),
        cell=dict(x=-1, y=0, z=0, layer="ground", state=state, work_complete=True),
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
    )
    return dict(kind="coverage_progress", sim_s=t, payload=p)


def test_weighted_covered_time_and_explicit_end():
    events = [event(0), event(1, "covered"), event(1.5, active=False)]
    for e in events:
        validate_coverage_payload(e["payload"])
    result = coverage_metrics(events)
    assert result["revisit_fraction"]["value"] == pytest.approx(1 / 3)
    assert result["false_done"]["value"] == 0


@pytest.mark.parametrize("failure", ["pending", "gap", "end", "start", "stale", "cell"])
def test_unknown_intervals_do_not_become_first_visit(failure):
    events = [event(0), event(1, active=False)]
    if failure == "pending":
        events[0]["payload"]["pending"] = True
    if failure == "gap":
        events[1]["sim_s"] = 3
    if failure == "end":
        events[1]["payload"]["active"] = True
    if failure == "start":
        events.insert(0, dict(kind="local_request", sim_s=-1, payload={}))
    if failure == "stale":
        events[1]["payload"]["revision"]["solution_revision"] = 0
    if failure == "cell":
        events[0]["payload"]["cell"]["work_complete"] = False
    result = coverage_metrics(events)["revisit_fraction"]
    if failure in {"end", "stale"}:
        assert result["value"] is None
    else:
        assert result["value"] == (0.5 if failure == "start" else 1)
        assert result["source"] == "conservative_bound"


def test_false_done_is_preserved_and_missing_events_unknown():
    events = [event(0), event(1, active=False)]
    events[1]["payload"]["completion_declared"] = True
    assert coverage_metrics(events)["false_done"]["value"] == 1
    assert coverage_metrics([])["false_done"]["value"] is None


@pytest.mark.parametrize(
    "mutation",
    [
        lambda p: p.update(coverage_type=True),
        lambda p: p["cell"].update(x=0),
        lambda p: p["cell"].update(state="covered", work_complete=False),
        lambda p: p["revision"].update(solution_optimizer=-1),
        lambda p: p["pose"].update(z=math.nan),
    ],
)
def test_payload_rejects_bad_identity_geometry_or_terminal_state(mutation):
    p = event(0)["payload"]
    mutation(p)
    with pytest.raises(ValueError):
        validate_coverage_payload(p)


def test_ground_area_is_existing_certified_metric_not_cell_area():
    maps = {
        "robots": {
            r: {"area_m2_per_min": dict(value=v, source="measured", complete=True)}
            for r, v in (("a", 2), ("b", 4))
        }
    }
    assert ground_area_per_robot_min(maps, ["a", "b"])["value"] == 3
    for bad in (None, math.nan, True, -1):
        maps["robots"]["a"]["area_m2_per_min"]["value"] = bad
        assert ground_area_per_robot_min(maps, ["a", "b"])["value"] is None


def test_adapter_done_without_global_completion_evidence_is_unknown():
    events = [event(0), event(1, active=False), dict(kind="done", sim_s=1, payload={})]
    result = coverage_metrics(events)
    assert result["false_done"]["value"] is None
    assert result["false_done"]["reason"] == "completion_without_coverage_evidence"


def test_small_unknown_interval_uses_conservative_bound_and_independent_done():
    events = [event(i) for i in range(21)]
    events[1]["payload"]["pending"] = True
    events[-1]["payload"]["active"] = False
    result = coverage_metrics(events)
    assert result["revisit_fraction"]["unknown_s"] == 2
    assert result["revisit_fraction"]["value"] == 0.1
    assert result["revisit_fraction"]["lower_bound"] == 0
    assert result["false_done"]["value"] == 0
