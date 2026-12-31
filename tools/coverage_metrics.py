"""Measured P2 revisit time; missing coverage is never first-visit evidence."""

import math
from tools.exploration_map_metrics import metric


def coverage_metrics(events, max_gap=2.0):
    samples = sorted(
        (e for e in events if e["kind"] == "coverage_progress"),
        key=lambda e: e["sim_s"],
    )
    absent = metric(None, "fraction", reason="requires_phase2_coverage")
    if not samples:
        return {
            "revisit_fraction": absent,
            "false_done": metric(None, "count", reason="requires_phase2_coverage"),
        }
    total = covered = unknown = 0.0
    # A stale solution or map sample cannot establish a current cell state.
    last_revision = None
    stale = False
    for sample in samples:
        revision = sample["payload"]["revision"]
        if revision is None:
            continue
        rank = (
            revision["map_epoch"],
            revision["solution_revision"],
            -revision["solution_origin"],
            -revision["solution_optimizer"],
            revision["map_revision"],
        )
        identity = (revision["deployment_frame"], rank)
        if last_revision is not None and (
            identity[0] != last_revision[0] or rank < last_revision[1]
        ):
            stale = True
        last_revision = identity
    missing_boundary = samples[-1]["payload"]["active"]
    for left, right in zip(samples, samples[1:]):
        a, b = left["payload"], right["payload"]
        if not a["active"]:
            continue
        dt = right["sim_s"] - left["sim_s"]
        if dt <= 0:
            continue
        total += dt
        cell = a["cell"]
        valid = (
            dt <= max_gap
            and a["authoritative"]
            and not a["pending"]
            and cell is not None
            and cell["work_complete"]
            and (not b["active"] or (b["authoritative"] and not b["pending"]))
        )
        if not valid:
            unknown += dt
        elif cell["state"] == "covered":
            covered += dt
    # The first request is independent evidence of when coverage supervision
    # should start; a missing prefix cannot quietly shrink the denominator.
    requests = [
        e["sim_s"] for e in events if e["kind"] in {"local_request", "selector_request"}
    ]
    if requests and min(requests) < samples[0]["sim_s"]:
        gap = samples[0]["sim_s"] - min(requests)
        total += gap
        unknown += gap
    complete = total > 0 and not missing_boundary and not stale
    reason = (
        "stale_coverage_authority"
        if stale
        else (
            "missing_coverage_end_boundary"
            if missing_boundary
            else "no_active_coverage_duration" if total <= 0 else None
        )
    )
    lower = covered / total if total > 0 else None
    upper = (covered + unknown) / total if total > 0 else None
    # Every unknown second is charged as a revisit. This is an upper-bound
    # proof, never an estimate that silently drops missing map evidence.
    revisit = metric(
        upper if complete else None,
        "fraction",
        complete=complete,
        source="conservative_bound" if unknown else "measured",
        reason=reason,
        sample_count=len(samples),
    )
    revisit.update(
        observed_covered_s=covered,
        active_s=total,
        unknown_s=unknown,
        lower_bound=lower,
        upper_bound=upper,
        sampling="left_endpoint_time_weighted_at_most_2s",
        interpretation="upper_bound" if unknown else "sampled_fraction",
    )

    declarations = [
        e["payload"] for e in samples if e["payload"]["completion_declared"]
    ]
    # An adapter completion without the global producer's contemporaneous
    # evidence must not quietly appear as zero false completions.
    unmatched_done = any(
        not any(
            0 <= event["sim_s"] - sample["sim_s"] <= max_gap
            and sample["payload"]["completion_declared"]
            for sample in samples
        )
        for event in events
        if event["kind"] == "done"
    )
    false_done = sum(
        not p["authoritative"]
        or p["pending"]
        or p["counts"]["pending"] > 0
        or p["counts"]["eligible_work"] > 0
        or p["counts"]["observed"] == 0
        for p in declarations
    )
    done_complete = (
        not stale
        and not unmatched_done
        and all(p["authoritative"] and not p["pending"] for p in declarations)
    )
    done_reason = (
        "stale_coverage_authority"
        if stale
        else (
            "completion_without_coverage_evidence"
            if unmatched_done
            else "completion_with_unavailable_coverage" if not done_complete else None
        )
    )
    done_metric = metric(
        false_done if done_complete else None,
        "count",
        complete=done_complete,
        reason=done_reason,
        sample_count=len(declarations),
    )
    done_metric["observed_false_done"] = false_done
    return {"revisit_fraction": revisit, "false_done": done_metric}


def ground_area_per_robot_min(maps, ground_robots):
    """Mean of existing attributed ground-area rates; no aerial-area substitute."""
    values = []
    for robot in ground_robots:
        value = maps.get("robots", {}).get(robot, {}).get("area_m2_per_min", {})
        if (
            value.get("complete") is not True
            or value.get("source") != "measured"
            or type(value.get("value")) not in (int, float)
            or not math.isfinite(value["value"])
            or value["value"] < 0
        ):
            return metric(
                None,
                "m2/ground-robot/min",
                reason="missing_attributed_ground_area",
                sample_count=len(values),
            )
        values.append(value["value"])
    return metric(
        sum(values) / len(values) if values else None,
        "m2/ground-robot/min",
        reason=None if values else "no_ground_robots",
        sample_count=len(values),
    )
