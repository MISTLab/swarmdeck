"""Run-8 closure quota: renewable rate, spatial novelty and in-flight slots."""

from types import SimpleNamespace as NS

from deploy.cslam.closure_quota import ClosureQuota


def edge(a, ka, b, kb):
    return NS(robot0_id=a, robot0_keyframe_id=ka, robot1_id=b, robot1_keyframe_id=kb)


def test_quota_reserves_batch_slots_and_renews_after_window():
    now = [0.0]
    quota = ClosureQuota(2, 300, 30, clock=lambda: now[0])
    a, b, c = edge(0, 0, 1, 0), edge(0, 1, 1, 1), edge(0, 2, 1, 2)
    assert quota.reserve(a) and quota.reserve(b)
    assert not quota.reserve(c)
    quota.complete(a, True)
    quota.complete(b, True)
    now[0] = 299
    assert not quota.reserve(c)
    now[0] = 300
    assert quota.reserve(c)


def test_spatial_novelty_checks_known_sides_and_all_earlier_closures():
    quota = ClosureQuota(2, 300, 30, clock=lambda: 500)
    for robot in (0, 1):
        for k, x in enumerate((0, 29.99, 30, 60)):
            quota.observe(robot, k, (x, 0, 0))
    a = edge(0, 0, 1, 0)
    assert quota.reserve(a)
    quota.complete(a, True)
    assert not quota.reserve(edge(1, 2, 0, 1))
    assert not quota.reserve(edge(0, 2, 1, 1))
    assert quota.reserve(edge(1, 2, 0, 2))
    # In-flight novelty matters too, not just the rate.
    quota.complete(edge(1, 2, 0, 2), False)
    assert quota.reserve(edge(0, 3, 1, 3))
    quota.complete(edge(0, 3, 1, 3), False)
    assert not quota.reserve(edge(0, 1, 1, 3))


def test_duplicate_reports_failure_timeout_and_epoch_reset():
    now = [0.0]
    quota = ClosureQuota(2, 300, 30, clock=lambda: now[0])
    a, reverse = edge(0, 0, 1, 0), edge(1, 0, 0, 0)
    assert quota.reserve(a)
    assert not quota.reserve(reverse)
    quota.complete(a, True)
    quota.complete(reverse, True)
    assert quota.reserve(edge(0, 1, 1, 1))  # duplicate did not consume slot
    now[0] = 300
    assert quota.reserve(edge(0, 2, 1, 2))  # lost request expires conservatively
    quota.observe(0, 0, (0, 0, 0))
    quota.invalidate(1)
    assert quota.reserve(a)


def test_one_known_side_rejects_start_area_but_other_pairs_are_independent():
    quota = ClosureQuota(2, 300, 30)
    quota.observe(0, 0, (0, 0, 0))
    quota.observe(0, 1, (1, 0, 0))
    a = edge(0, 0, 1, 0)
    quota.complete(a, True)
    assert not quota.reserve(edge(0, 1, 1, 200))
    assert quota.reserve(edge(0, 1, 2, 200))


def test_patch_preserves_deferred_candidates_and_reserves_selected_batch():
    from pathlib import Path
    import textwrap

    patch = (
        Path(__file__).resolve().parents[2] / "deploy/patches/cslam-closure-quota.patch"
    ).read_text()
    lines = [line[1:] for line in patch.splitlines() if line.startswith("+")]
    start = next(i for i, line in enumerate(lines) if "# Do not permanently" in line)
    end = next(i for i, line in enumerate(lines) if "selection = admitted" in line)
    code = textwrap.dedent("\n".join(lines[start : end + 1]))
    now = [0.0]
    quota = ClosureQuota(2, 300, 30, clock=lambda: now[0])
    edges = [edge(0, k, 1, k) for k in range(4)]

    def edge_key(e):
        a, b = sorted(
            ((e.robot0_id, e.robot0_keyframe_id), (e.robot1_id, e.robot1_keyframe_id))
        )
        return (*a, *b)

    candidates = {edge_key(e): e for e in edges}
    selector = NS(
        candidate_edges=candidates, already_considered_matches=set(), edge_key=edge_key
    )

    def select(*args):
        result = list(candidates.values())
        for e in result:
            del candidates[edge_key(e)]
            selector.already_considered_matches.add(edge_key(e))
        return result

    obj = NS(
        closure_quota=quota,
        lcm=NS(candidate_selector=selector, select_candidates=select),
        params={"frontend.inter_robot_loop_closure_budget": 5},
    )
    assert selector.edge_key(edges[0]) == (0, 0, 1, 0)
    namespace = {"self": obj, "neighbors_is_in_range": {1: True}}
    exec(code, namespace)
    assert namespace["selection"] == edges[:2]
    assert list(candidates.values()) == edges[2:]
    exec(code, namespace)
    assert namespace["selection"] == []
    assert list(candidates.values()) == edges[2:]
    now[0] = 300
    exec(code, namespace)
    assert namespace["selection"] == edges[2:]


def test_quota_odometry_is_fenced_as_local():
    from pathlib import Path
    import textwrap

    patch = (
        Path(__file__).resolve().parents[2] / "deploy/patches/cslam-closure-quota.patch"
    ).read_text()
    lines = [line[1:] for line in patch.splitlines() if line.startswith("+")]
    start = next(i for i, line in enumerate(lines) if "def quota_odometry" in line)
    namespace = {}
    exec(textwrap.dedent("\n".join(lines[start : start + 4])), namespace)
    observed = []
    obj = NS(
        epochs=NS(accept=lambda msg, *, local: local),
        params={"robot_id": 2},
        closure_quota=NS(observe=lambda *args: observed.append(args)),
    )
    msg = NS(id=7, odom=NS(pose=NS(pose=NS(position=NS(x=1, y=2, z=3)))))
    namespace["quota_odometry"](obj, msg)
    assert observed == [(2, 7, (1, 2, 3))]
