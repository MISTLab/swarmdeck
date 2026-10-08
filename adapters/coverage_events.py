"""Strict P2 coverage observation payload validation (no policy inference)."""

import math

STATES = {"unseen", "exploring", "covered", "blocked", "unreachable"}
COUNTS = STATES | {"pending", "eligible_work", "observed"}


def validate_coverage_payload(payload):
    def require(value, reason):
        if not value:
            raise ValueError("invalid coverage_progress: " + reason)

    require(
        isinstance(payload.get("session_id"), str) and bool(payload["session_id"]),
        "session_id",
    )
    for field in ("active", "authoritative", "pending", "completion_declared"):
        require(type(payload.get(field)) is bool, field)
    kind = payload.get("coverage_type")
    require(type(kind) is int and -1 <= kind <= 3, "coverage_type")
    revision = payload.get("revision")
    if revision is not None:
        require(isinstance(revision, dict), "revision")
        require(
            isinstance(revision.get("deployment_frame"), str)
            and bool(revision["deployment_frame"]),
            "deployment_frame",
        )
        for field in (
            "map_epoch",
            "solution_revision",
            "map_revision",
            "solution_optimizer",
            "solution_origin",
        ):
            require(
                type(revision.get(field)) is int
                and 0
                <= revision[field]
                < 2
                ** (32 if field in {"solution_optimizer", "solution_origin"} else 64),
                field,
            )
    if payload["authoritative"]:
        require(revision is not None and kind >= 0, "authoritative identity")
    pose, cell = payload.get("pose"), payload.get("cell")
    if pose is not None:
        require(isinstance(pose, dict), "pose")
        require(
            all(
                type(pose.get(k)) in (int, float) and math.isfinite(pose[k])
                for k in ("x", "y", "z")
            ),
            "pose coordinates",
        )
    if cell is not None:
        require(isinstance(cell, dict) and pose is not None and kind >= 0, "cell")
        require(
            all(type(cell.get(k)) is int for k in ("x", "y", "z")), "cell coordinates"
        )
        require(
            cell.get("layer") == ("aerial" if kind == 3 else "ground"), "cell layer"
        )
        require(
            cell.get("state") in STATES and type(cell.get("work_complete")) is bool,
            "cell state",
        )
        require(
            cell["state"] not in {"covered", "unreachable"} or cell["work_complete"],
            "incomplete terminal cell",
        )
        require(
            cell["x"] == math.floor(pose["x"] / 4)
            and cell["y"] == math.floor(pose["y"] / 4),
            "pose/cell XY mismatch",
        )
        require(
            cell["z"] == (math.floor(pose["z"] / 4) if kind == 3 else 0),
            "pose/cell Z mismatch",
        )
    counts = payload.get("counts")
    require(isinstance(counts, dict) and COUNTS <= counts.keys(), "counts")
    require(
        all(type(counts[k]) is int and counts[k] >= 0 for k in COUNTS), "count values"
    )
    total = sum(counts[k] for k in STATES)
    require(
        all(counts[k] <= total for k in ("pending", "eligible_work", "observed")),
        "count bounds",
    )
    return payload
