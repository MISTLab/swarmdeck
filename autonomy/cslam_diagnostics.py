"""Immutable per-solution backend evidence, separate from map adoption."""

import json
import math
from pathlib import Path

from autonomy.cslam import write_unique_temporary


def _finite_json_float(text):
    value = float(text)
    return value if math.isfinite(value) else None


def persist_solution_diagnostics(
    root, run_id, message, replace=None, *, last_written=None
):
    """Keep even guard-refused solutions, fenced by the caller's map epoch."""
    payload = getattr(message, "closure_diagnostics_json", "")
    if not payload:
        return None
    identity = (
        str(root),
        run_id,
        message.mission_id,
        int(message.optimizer_robot_id),
        int(message.map_epoch),
        tuple(message.robot_map_epochs),
        bool(message.success),
    )
    if last_written is not None and last_written.get("value") == (identity, payload):
        return None
    diagnostics = json.loads(
        payload, parse_float=_finite_json_float, parse_constant=lambda _: None
    )
    directory = Path(root) / "solution_diagnostics" / run_id
    directory.mkdir(parents=True, exist_ok=True)
    path = directory / (
        f"{int(message.solution_clock)}_{int(message.optimizer_robot_id)}"
        f"_{int(message.map_epoch)}.json"
    )
    temporary = write_unique_temporary(
        path,
        json.dumps(
            {
                "mission_id": message.mission_id,
                "robot_map_epochs": list(message.robot_map_epochs),
                "solution_clock": int(message.solution_clock),
                "optimizer_robot_id": int(message.optimizer_robot_id),
                "success": bool(message.success),
                "diagnostics": diagnostics,
            },
            allow_nan=False,
            separators=(",", ":"),
        ),
    )
    if replace is None:
        temporary.replace(path)
    else:
        replace(temporary, path)
    if last_written is not None:
        last_written["value"] = (identity, payload)
    return path
