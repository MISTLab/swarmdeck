"""Cumulative folds must not hide inside individually plausible odometry edges."""

import copy
import uuid

import numpy as np
import pytest

from autonomy.cslam import CslamMapper
from autonomy.mapping import CorrectionAwareMapper, SubmapStore
from autonomy.tests.test_cslam import frame_of, result, translated, value


def trajectory(tmp_path, positions, provider="simulation"):
    core = CslamMapper(
        CorrectionAwareMapper(SubmapStore(tmp_path / "maps")),
        "r0",
        0,
        str(uuid.uuid4()),
        {0: "r0", 1: "r1"},
        provider,
        clock=lambda: 100.0,
    )
    for seq, x in enumerate(positions):
        core.capture(seq, seq + 1, translated(x), [[1.0, 0.0, 0.0]])
    return core


def solution(core, positions, correction=0.0, clock=1):
    msg = result(core.mission_id, clock, 0.0)
    msg.robot_map_epochs = [0, 0]
    msg.estimates = [
        value(0, seq, x - correction * seq / (len(positions) - 1))
        for seq, x in enumerate(positions)
    ]
    return msg


def run4_like_path():
    # 333 m travelled, including pacing back down a repetitive tunnel. The
    # latest displacement alone (111 m) must not be used as the path budget.
    return np.concatenate((np.linspace(0, 222, 61), np.linspace(222, 111, 41)[1:]))


def test_cumulative_fold_rejected_without_mutating_adopted_or_deferred_state(tmp_path):
    positions = run4_like_path()
    core = trajectory(tmp_path, positions)
    assert core.solution(solution(core, positions))
    assert not core.solution(solution(core, positions, 0.06, clock=2))
    assert core.deferred_solution is not None
    before = frame_of(core)
    history = copy.deepcopy(core.frame_history)
    submaps = core.mapper.store.active_submaps()
    deferred = core.deferred_solution
    correction = core.T_component_local.copy()

    # Like run-4 robot_3: 41 m cumulative error on 333 m of odometry, but
    # only 0.41 m per edge, below the existing 1 m consecutive-edge limit.
    assert not core.solution(solution(core, positions, 41.0, clock=3))
    assert core.solution_results_rejected_inconsistent == 1
    assert frame_of(core) == before
    assert core.frame_history == history
    assert core.mapper.store.active_submaps() == submaps
    assert core.deferred_solution == deferred
    assert core.solver_order == (2, 0)
    np.testing.assert_array_equal(core.T_component_local, correction)
    assert core.solution(solution(core, positions, 10.0, clock=4))


@pytest.mark.parametrize("provider", ["unknown", "superodometry", "fast_livo2"])
def test_hardware_cumulative_drift_is_not_gated_without_qualification(
    tmp_path, provider
):
    positions = run4_like_path()
    core = trajectory(tmp_path, positions, provider)
    assert core.solution(solution(core, positions, 41.0))
    assert core.solution_results_rejected_inconsistent == 0


@pytest.mark.parametrize("correction,accepted", [(34.54, True), (34.56, False)])
def test_cumulative_envelope_uses_travelled_path_plus_floor(
    tmp_path, correction, accepted
):
    positions = run4_like_path()
    core = trajectory(tmp_path, positions)
    # 333 * 0.10 + 1.25 = 34.55 m; larger than the endpoint-displacement budget.
    assert core.solution(solution(core, positions, correction)) is accepted


@pytest.mark.parametrize("correction,accepted", [(1.24, True), (1.26, False)])
def test_stationary_path_has_a_translation_floor(tmp_path, correction, accepted):
    positions = np.zeros(4)
    core = trajectory(tmp_path, positions)
    assert core.solution(solution(core, positions, correction)) is accepted


def test_captures_beyond_the_report_do_not_inflate_its_path_budget(tmp_path):
    positions = run4_like_path()
    core = trajectory(tmp_path, positions)
    core.capture(101, 102, translated(1000.0), [[1.0, 0.0, 0.0]])
    assert not core.solution(solution(core, positions, 41.0))
    assert core.solution_results_rejected_inconsistent == 1


def test_genuine_loop_closure_corrects_accumulated_drift(tmp_path):
    closed = np.concatenate((np.arange(11), np.arange(9, -1, -1)))
    odometry = closed + np.linspace(0, 0.4, len(closed))
    core = trajectory(tmp_path, odometry)
    # A real return to key 0, correcting 0.4 m of accumulated odometry drift.
    assert core.solution(solution(core, closed))
    np.testing.assert_allclose(core.poses[core.key(20)], core.poses[core.key(0)])
    assert core.solution_results_rejected_inconsistent == 0


def test_cumulative_guard_is_invariant_to_a_component_merge(tmp_path):
    positions = np.arange(21, dtype=float)
    core = trajectory(tmp_path, positions)
    msg = solution(core, positions, correction=0.4)
    msg.origin_robot_id = msg.optimizer_robot_id = 1
    msg.participant_robot_ids = [0, 1]
    msg.anchor_estimates = [value(1, 0, 0.0)]
    # Rotate our entire trajectory 90 degrees and translate it far from the
    # other robot's anchor. The comparison must use our key 0, not its anchor.
    for estimate in msg.estimates:
        x = estimate.pose.position.x
        estimate.pose.position.x = 50.0
        estimate.pose.position.y = 100.0 + x
        estimate.pose.orientation.z = estimate.pose.orientation.w = np.sqrt(0.5)
    assert core.solution(msg)
    assert core.anchor.robot_id == "r1"
    assert core.solution_results_rejected_inconsistent == 0
