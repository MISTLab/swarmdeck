from types import SimpleNamespace as NS

import pytest

from adapters.exploration import is_physical_no_progress_failure
from adapters.navigation_result import (
    DISCARDED_GOAL,
    is_recoverable_controller_failure,
    navigation_failure_reason,
)


def test_an_abort_with_an_empty_result_is_a_discarded_goal_and_retried():
    """fleet6-integ7-r2 robot_1, sim 1312.1: Nav2 "Aborting handle." on a
    splice that sat pending while the goal before it was cancelled; the empty
    result ended Return Home as "controller failed"."""
    empty = NS(error_msg="", error_code=0, FAILED_TO_MAKE_PROGRESS=105)
    reason = navigation_failure_reason(empty, aborted=True)
    assert reason == DISCARDED_GOAL
    assert "discarded the goal unrun" not in reason
    assert is_recoverable_controller_failure(reason)
    assert is_recoverable_controller_failure(
        "RegulatedPurePursuitController detected collision ahead!"
    )
    assert is_recoverable_controller_failure(f"controller recovery exhausted: {reason}")
    assert not is_physical_no_progress_failure(reason)
    assert navigation_failure_reason(empty) is None
    told = NS(error_msg="Transform unavailable", error_code=102)
    assert navigation_failure_reason(told, aborted=True) == (
        "Transform unavailable; error_code=102"
    )


@pytest.mark.parametrize("code", [4, 105])
def test_typed_progress_failure_with_empty_message_enters_bounded_recovery(code):
    result = NS(error_msg="", error_code=code, FAILED_TO_MAKE_PROGRESS=code)
    reason = navigation_failure_reason(result)
    assert is_physical_no_progress_failure(reason)
    assert reason == f"Failed to make progress; error_code={code}"


@pytest.mark.parametrize(
    "result",
    [
        NS(
            error_msg="Transform unavailable",
            error_code=102,
            FAILED_TO_MAKE_PROGRESS=105,
        ),
        NS(error_msg="", error_code=105),
        NS(error_code=0, FAILED_TO_MAKE_PROGRESS=0),
        None,
    ],
)
def test_other_results_do_not_claim_physical_stall(result):
    assert not is_physical_no_progress_failure(navigation_failure_reason(result))


def test_existing_diagnostic_is_preserved_without_duplication():
    result = NS(
        error_msg="Failed to make progress",
        message="Failed to make progress",
        error_code=105,
        FAILED_TO_MAKE_PROGRESS=105,
    )
    assert (
        navigation_failure_reason(result) == "Failed to make progress; error_code=105"
    )


@pytest.mark.parametrize(
    "constant, code, label",
    [
        ("PATIENCE_EXCEEDED", 104, "Controller patience exceeded"),
        ("NO_VALID_CONTROL", 106, "No valid control"),
        ("PATIENCE_EXCEEDED", 9, "Controller patience exceeded"),
        ("NO_VALID_CONTROL", 7, "No valid control"),
        ("INVALID_PATH", 103, "Invalid path"),
    ],
)
def test_typed_controller_failure_retains_diagnostic_without_claiming_physical_stall(
    constant, code, label
):
    result = NS(error_msg="", error_code=code, **{constant: code})
    reason = navigation_failure_reason(result)
    assert reason == f"{label}; error_code={code}"
    assert not is_physical_no_progress_failure(reason)


@pytest.mark.parametrize(
    "reason, recoverable",
    [
        ("Controller patience exceeded; error_code=104", True),
        ("error_code=104", True),
        ("FAILED_TO_MAKE_PROGRESS; error_code=105", True),
        ("No valid trajectories out of 440!", True),
        ("NO_VALID_CONTROL; error_code=106", True),
        ("No valid control", True),
        ("Invalid path; error_code=103", True),
        ("INVALID_PATH", True),
        ("error_code=103", False),
        ("error_code=1040", False),
        ("error_code=999", False),
        ("controller transport failed", False),
        ("controller goal ownership changed", False),
        ("goal generation failed", False),
        ("cancelled", False),
        ("tilt 32° exceeds the 30° terminal limit", False),
        (None, False),
        ("", False),
    ],
)
def test_recoverable_controller_failure_classifier_is_explicit(reason, recoverable):
    from adapters import navigation_result

    assert navigation_result.is_recoverable_controller_failure(reason) is recoverable


def test_typed_invalid_path_with_empty_message_is_a_recoverable_controller_failure():
    """Run 12: Jazzy DWB pruned the plan to nothing and FollowPath returned
    INVALID_PATH (103) with no message; it retired exploration outright."""
    from adapters import navigation_result

    result = NS(error_msg="", error_code=103, INVALID_PATH=103, PATIENCE_EXCEEDED=104)
    reason = navigation_failure_reason(result)
    assert reason == "Invalid path; error_code=103"
    assert navigation_result.is_recoverable_controller_failure(reason)
    assert not is_physical_no_progress_failure(reason)


def test_invalid_path_number_is_decoded_only_from_the_installed_constant():
    """Another action or release can use 103 for something else."""
    from adapters import navigation_result

    reason = navigation_failure_reason(NS(error_msg="", error_code=103))
    assert reason == "error_code=103"
    assert not navigation_result.is_recoverable_controller_failure(reason)
