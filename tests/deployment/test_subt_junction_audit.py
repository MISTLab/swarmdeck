"""The junction audit on small synthetic floors: the tunnel graph, and the
passes, offers and takes of robots driven over it. No mesh needed."""

import numpy as np
import pytest

from tools import subt_ground_score as score
from tools import subt_junction_audit as audit

RES = score.RES


def xy(i, j):
    """World centre of raster cell (i, j)."""
    return score.X0 + (i + 0.5) * RES, score.Y0 + (j + 0.5) * RES


def corridor(floor, a, b, half=4):
    """A tunnel 2 * half + 1 cells wide between cells ``a`` and ``b`` (i, j),
    along one axis."""
    (i0, j0), (i1, j1) = a, b
    floor[
        min(j0, j1) - half : max(j0, j1) + half + 1,
        min(i0, i1) - half : max(i0, i1) + half + 1,
    ] = True


def cross(stub_cells=0):
    """A crossing at cell (100, 100): arms of 40 m to the west, east and
    north, and to the south one of ``stub_cells`` cells (0: none)."""
    floor = np.zeros((220, 220), bool)
    corridor(floor, (20, 100), (180, 100))
    corridor(floor, (100, 100), (100, 180))
    if stub_cells:
        corridor(floor, (100, 100 - stub_cells), (100, 100))
    return floor


def drive(points, t0=0.0, speed=1.0, robot_rate_hz=10.0):
    """A ``(t, x, y)`` track through cells ``points`` at ``speed``."""
    rows, t = [], t0
    for (i0, j0), (i1, j1) in zip(points, points[1:]):
        (x0, y0), (x1, y1) = xy(i0, j0), xy(i1, j1)
        steps = max(1, round(np.hypot(x1 - x0, y1 - y0) / speed * robot_rate_hz))
        for k in range(steps):
            f = k / steps
            rows.append((t, x0 + f * (x1 - x0), y0 + f * (y1 - y0)))
            t += 1.0 / robot_rate_hz
    rows.append((t, *xy(*points[-1])))
    return np.array(rows)


def branch_towards(network, junction, cell):
    """The branch of ``junction`` whose gate lies nearest cell (i, j)."""
    x, y = xy(*cell)
    own = [k for k, b in enumerate(network.branches) if b[0] == junction]
    return min(
        own,
        key=lambda k: np.hypot(*np.subtract(audit.gate_xy(network, k), (x, y))),
    )


def test_a_crossing_is_one_junction_with_a_branch_per_tunnel():
    network = audit.build_network(cross(stub_cells=80))
    assert len(network.junctions) == 1
    assert np.hypot(*np.subtract(network.junctions[0], xy(100, 100))) < 1.0
    assert len(network.branches) == 4
    # each arm is a dead end about 40 m long (the thinning stops a
    # half-width short of the wall)
    assert [e[:2].count(None) for e in network.edges.values()] == [1] * 4
    for _, _, length in network.edges.values():
        assert length == pytest.approx(38.0, abs=3.0)


def test_a_dead_end_shorter_than_the_view_range_is_no_branch():
    # an 8 m stub to the south: seen whole from the crossing
    network = audit.build_network(cross(stub_cells=16))
    assert len(network.junctions) == 1
    assert len(network.branches) == 3
    # a tunnel with one such stub and nothing else has no junction at all
    floor = np.zeros((220, 220), bool)
    corridor(floor, (20, 100), (180, 100))
    corridor(floor, (100, 84), (100, 100))
    assert audit.build_network(floor).junctions == {}


def test_a_pillar_in_a_tunnel_makes_no_junction():
    floor = cross()
    floor[98:103, 58:63] = False  # 2.5 m of rock in the west arm
    network = audit.build_network(floor)
    assert len(network.junctions) == 1
    assert len(network.branches) == 3


def test_two_crossings_share_the_tunnel_between_them():
    floor = np.zeros((220, 300), bool)
    corridor(floor, (20, 100), (280, 100))
    corridor(floor, (100, 100), (100, 180))
    corridor(floor, (200, 20), (200, 100))
    network = audit.build_network(floor)
    assert len(network.junctions) == 2
    assert len(network.branches) == 6
    between = [e for e in network.edges.values() if None not in e[:2]]
    assert len(between) == 1
    assert between[0][2] == pytest.approx(50.0, abs=2.0)


def test_the_first_robot_takes_a_branch_and_the_follower_is_offered_the_rest():
    network = audit.build_network(cross())
    west, east, north = (
        branch_towards(network, 0, c) for c in ((70, 100), (130, 100), (100, 130))
    )
    tracks = {
        # the leader comes in from the west and drives on east
        "robot_0": drive([(30, 100), (170, 100)]),
        # the follower, 100 s behind, turns north
        "robot_1": drive([(30, 100), (100, 100), (100, 170)], t0=100.0),
        # a third follows the leader east
        "robot_2": drive([(30, 100), (170, 100)], t0=200.0),
    }
    passes, entered, first = audit.audit(network, tracks)
    assert [p["robot"] for p in passes] == ["robot_0", "robot_1", "robot_2"]
    lead, follower, third = passes
    # the branch it came by is its own; the other two are on offer
    assert lead["entry"] == west and lead["exit"] == east
    assert sorted(lead["offered"]) == sorted([east, north]) and lead["took"]
    assert follower["offered"] == [north] and follower["took"]
    assert third["offered"] == [] and not third["took"]
    assert first[west] == first[east] == "robot_0" and first[north] == "robot_1"
    # entered 8 m in: 27 m from the start at 1 m/s, less the junction's centre
    assert entered[east] == pytest.approx(35.0 + 8.0, abs=2.0)
    rows = audit.summarise(passes, first, sorted(tracks))
    assert rows["robot_1"] == {
        "passes": 1,
        "passes_with_offer": 1,
        "took_untaken": 1,
        "branches_on_offer": 1,
        "junctions": 1,
        "entered_first": 1,
    }
    assert rows["fleet"]["passes_with_offer"] == 2
    assert rows["fleet"]["took_untaken"] == 2
    assert rows["fleet"]["entered_first"] == 3


def test_a_follower_that_passes_an_untaken_branch_is_counted():
    network = audit.build_network(cross())
    north = branch_towards(network, 0, (100, 130))
    east = branch_towards(network, 0, (130, 100))
    tracks = {
        "robot_0": drive([(30, 100), (170, 100)]),
        "robot_1": drive([(30, 100), (170, 100)], t0=100.0),
    }
    passes, _, first = audit.audit(network, tracks)
    follower = passes[1]
    assert follower["offered"] == [north]
    assert follower["exit"] == east and not follower["took"]
    assert first[north] is None
    rows = audit.summarise(passes, first, sorted(tracks))
    assert rows["robot_1"]["passes_with_offer"] == 1
    assert rows["robot_1"]["took_untaken"] == 0


def test_a_look_into_a_branch_short_of_eight_metres_does_not_enter_it():
    network = audit.build_network(cross())
    north = branch_towards(network, 0, (100, 130))
    # 6 m up the north arm and back, then on east: one pass, north not taken
    track = drive([(30, 100), (100, 100), (100, 112), (100, 100), (170, 100)])
    passes, entered, _ = audit.audit(network, {"robot_0": track})
    assert len(passes) == 1
    assert not np.isfinite(entered[north])
    # 12 m up it and back is an entry and two passes: out by north, and back
    track = drive([(30, 100), (100, 100), (100, 124), (100, 100), (170, 100)])
    passes, entered, _ = audit.audit(network, {"robot_0": track})
    assert [p["exit"] for p in passes] == [
        north,
        branch_towards(network, 0, (130, 100)),
    ]
    assert passes[0]["took"] and np.isfinite(entered[north])
    assert passes[1]["entry"] == north


def test_a_tunnel_driven_towards_a_junction_is_entered_at_both_ends():
    floor = np.zeros((220, 300), bool)
    corridor(floor, (20, 100), (280, 100))
    corridor(floor, (100, 100), (100, 180))
    corridor(floor, (200, 20), (200, 100))
    network = audit.build_network(floor)
    a = min(network.junctions, key=lambda k: network.junctions[k][0])
    b = max(network.junctions, key=lambda k: network.junctions[k][0])
    tracks = {"robot_0": drive([(30, 100), (270, 100)])}
    passes, entered, _ = audit.audit(network, tracks)
    assert [p["junction"] for p in passes] == [a, b]
    # at the second junction the tunnel it came by is not on offer
    came_by = branch_towards(network, b, (170, 100))
    assert passes[1]["entry"] == came_by
    assert came_by not in passes[1]["offered"] and len(passes[1]["offered"]) == 2
    assert entered[came_by] <= passes[1]["t_in"]


def test_a_run_that_ends_at_a_junction_is_a_pass_without_an_exit():
    network = audit.build_network(cross())
    passes, _, _ = audit.audit(network, {"robot_0": drive([(30, 100), (100, 100)])})
    assert len(passes) == 1
    assert passes[0]["t_out"] is None and passes[0]["exit"] is None
    assert len(passes[0]["offered"]) == 2 and not passes[0]["took"]


def test_a_sample_off_the_raster_or_far_from_the_floor_is_not_placed():
    network = audit.build_network(cross())
    x, y = xy(60, 100)
    track = np.array(
        [
            (0.0, x, y),  # in the west arm
            (1.0, x, y + 3.0),  # 1 m into the wall: the nearest floor cell's
            (2.0, x, y + 8.0),  # deep in the rock
            (3.0, score.X0 - 5.0, y),  # off the raster
        ]
    )
    edge, arc = audit.place(network, track)
    assert edge[0] >= 0 and edge[1] == edge[0]
    assert arc[1] == pytest.approx(arc[0], abs=0.5)
    assert edge[2] == -1 and edge[3] == -1


def test_the_report_names_the_passes_that_left_a_branch(tmp_path):
    network = audit.build_network(cross())
    tracks = {
        "robot_0": drive([(30, 100), (170, 100)]),
        "robot_1": drive([(30, 100), (170, 100)], t0=100.0),
    }
    passes, entered, first = audit.audit(network, tracks)
    for p in passes:
        p["junction_xy"] = list(network.junctions[p["junction"]])
        p["offered_xy"] = [audit.gate_xy(network, k) for k in p["offered"]]
        p["exit_xy"] = audit.gate_xy(network, p["exit"])
    result = {
        "run": "synthetic",
        "duration_s": 240.0,
        "junctions_in_world": 1,
        "branches_in_world": 3,
        "robots": audit.summarise(passes, first, sorted(tracks)),
        "branches_entered": int(np.isfinite(entered).sum()),
        "branches_left_at_passed_junctions": 1,
        "passes": passes,
    }
    text = audit.format_run(result, list_passes=True)
    rows = {line.split()[0]: line.split()[1:] for line in text.splitlines()[2:5]}
    # passes, with an offer, took, took %, branches on offer, junctions, first
    assert rows["robot_0"] == ["1", "1", "1", "100", "2", "1", "2"]
    assert rows["robot_1"] == ["1", "1", "0", "0", "1", "1", "0"]
    assert rows["fleet"] == ["2", "2", "1", "50", "3", "1", "2"]
    assert "left unentered at junctions a robot passed: 1" in text
    listed = text.split("passes that left a branch on offer untaken:")[1]
    assert "robot_1" in listed and "robot_0" not in listed
