"""Decode navigation results without depending on a particular ROS release."""

import re

# Nav2's action server aborts a goal it never ran, with an empty result, when
# the goal sat in its pending slot as the goal before it was cancelled
# (terminate_all, "Aborting handle."): a path splice sent just after a
# certification withdrawal. Not the controller's verdict on the path, so it is
# retried as one: fleet6-integ7-r2 robot_1's Return Home ended "controller
# failed" on one such abort (sim 1312.1).
UNSPECIFIED_ABORT = "aborted with no error: controller aborted without diagnostics"
DISCARDED_GOAL = UNSPECIFIED_ABORT


def is_recoverable_controller_failure(reason) -> bool:
    """Recognize controller rejection/patience, not proof of a physical stall.

    A FollowPath error_code=104 segment, if present, matches with or without
    a preceding semicolon-separated message. Other numeric codes require the
    installed action's typed constant to be decoded below. Humble's FollowPath
    has no error_code, so only textual diagnostics apply there.

    INVALID_PATH is Jazzy DWB pruning a path the robot has left to nothing
    (run 12, error_code=103): a fresh plan from the current pose replaces it.
    """
    return bool(
        isinstance(reason, str)
        and re.search(
            r"\bcontroller patience exceeded\b|\bfailed_to_make_progress\b"
            r"|\bno valid trajectories\b|\bno[ _]valid[ _]control\b"
            r"|\binvalid[ _]path\b|\bdetected collision ahead\b|\bcollision ahead\b"
            r"|(?:^|;\s*)error_code=104(?:\s*;|\s*$)"
            r"|" + re.escape(DISCARDED_GOAL),
            reason,
            re.IGNORECASE,
        )
    )


def navigation_failure_reason(result, *, aborted=False):
    """The failure's diagnostics; for an ``aborted`` goal without any,
    DISCARDED_GOAL."""
    parts = []
    for field in ("error_msg", "message"):
        value = str(getattr(result, field, "") or "")
        if value and value not in parts:
            parts.append(value)
    code = getattr(result, "error_code", None)
    # Some Nav2 controllers return the typed error but leave error_msg empty.
    # Use the installed action's constant; numeric codes vary by action/release.
    for constant, label in (
        ("FAILED_TO_MAKE_PROGRESS", "Failed to make progress"),
        ("PATIENCE_EXCEEDED", "Controller patience exceeded"),
        ("NO_VALID_CONTROL", "No valid control"),
        ("INVALID_PATH", "Invalid path"),
    ):
        typed_code = getattr(result, constant, None)
        if (
            type(code) is int
            and type(typed_code) is int
            and code == typed_code != 0
            and not any(label.lower() in part.lower() for part in parts)
        ):
            parts.insert(0, label)
    if code not in (None, "", 0, "0"):
        parts.append(f"error_code={code}")
    return "; ".join(parts) or (DISCARDED_GOAL if aborted else None)
