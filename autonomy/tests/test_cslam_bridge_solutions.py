"""The bridge's optimizer-result statistics follow the core's adoption rule.

``swarmdeck_peer/cslam_bridge.py`` imports the ROS stack at module scope,
but ``Bridge.optimized`` is pure bookkeeping over ``CslamMapper.solution``
and deserves to run under pytest: it drifted once already, counting
acceptance by the adopted order after the core moved acceptance to
``solver_order``, so ``solution_results_unchanged`` could never advance.
"""

from __future__ import annotations

import importlib
import importlib.util
import json
import sys
import threading
import time
import types
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import MagicMock
import uuid

import pytest

from autonomy.contracts import IDENTITY_SE3
from autonomy.cslam import CslamMapper
from autonomy.mapping import CorrectionAwareMapper, SubmapStore

REPO = Path(__file__).resolve().parents[2]
BRIDGE_SOURCE = REPO / "swarmdeck_ros/src/swarmdeck_peer/swarmdeck_peer/cslam_bridge.py"
# Installed as cslam.mesh_topics in the C-SLAM image; loaded from source here.
MESH_TOPICS_SOURCE = REPO / "deploy/cslam/mesh_topics.py"

STUBBED_ROS_MODULES = [
    "rclpy",
    "rclpy.context",
    "rclpy.clock",
    "rclpy.executors",
    "rclpy.node",
    "rclpy.parameter",
    "rclpy.time",
    "rclpy.qos",
    "nav_msgs",
    "nav_msgs.msg",
    "sensor_msgs",
    "sensor_msgs.msg",
    "sensor_msgs_py",
    "sensor_msgs_py.point_cloud2",
    "std_msgs",
    "std_msgs.msg",
    "tf2_ros",
    "cslam_common_interfaces",
    "cslam_common_interfaces.msg",
]
MESH_MODULES = ["cslam", "cslam.mesh_topics"]


@pytest.fixture(scope="module")
def bridge_module():
    """The imported bridge module, with its ROS imports stubbed."""

    saved = {name: sys.modules.get(name) for name in STUBBED_ROS_MODULES + MESH_MODULES}
    for name in STUBBED_ROS_MODULES:
        sys.modules[name] = MagicMock()
    sys.modules["cslam"] = types.ModuleType("cslam")
    spec = importlib.util.spec_from_file_location(
        "cslam.mesh_topics", MESH_TOPICS_SOURCE
    )
    mesh_topics = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mesh_topics)
    sys.modules["cslam.mesh_topics"] = mesh_topics
    # `class Bridge(Node)` needs a real base class, and `except
    # TransformException` a real exception class.
    node = types.ModuleType("rclpy.node")
    node.Node = type("Node", (), {})
    sys.modules["rclpy.node"] = node
    tf2 = types.ModuleType("tf2_ros")
    tf2.Buffer, tf2.TransformListener = MagicMock(), MagicMock()
    tf2.TransformException = type("TransformException", (Exception,), {})
    sys.modules["tf2_ros"] = tf2
    sys.modules.pop("swarmdeck_peer.cslam_bridge", None)
    try:
        yield importlib.import_module("swarmdeck_peer.cslam_bridge")
    finally:
        sys.modules.pop("swarmdeck_peer.cslam_bridge", None)
        for name, value in saved.items():
            if value is None:
                sys.modules.pop(name, None)
            else:
                sys.modules[name] = value


def value(robot, seq, x):
    return NS(
        key=NS(robot_id=robot, keyframe_id=seq),
        pose=NS(position=NS(x=x, y=0.0, z=0.0), orientation=NS(x=0, y=0, z=0, w=1)),
    )


def result(mission, clock, x):
    return NS(
        success=True,
        mission_id=mission,
        map_epoch=0,
        robot_map_epochs=[0],
        participant_robot_ids=[0],
        solution_clock=clock,
        optimizer_robot_id=0,
        origin_robot_id=0,
        estimates=[value(0, 0, x)],
        anchor_estimates=[value(0, 0, x)],
    )


def counters(bridge):
    return (
        bridge.solution_results_received,
        bridge.solution_results_accepted,
        bridge.solution_results_unchanged,
        bridge.solution_results_deferred,
        bridge.solution_count,
    )


def test_optimized_counts_adopted_deferred_and_unchanged_separately(
    tmp_path, bridge_module
):
    now = [100.0]
    core = CslamMapper(
        CorrectionAwareMapper(SubmapStore(tmp_path / "maps")),
        "robot_0",
        0,
        str(uuid.uuid4()),
        {0: "robot_0"},
        clock=lambda: now[0],
    )
    core.capture(0, 1, IDENTITY_SE3, [[1.0, 0.0, 0.0]])
    bridge = NS(
        core=core,
        solution_results_received=0,
        solution_results_accepted=0,
        solution_results_unchanged=0,
        solution_results_deferred=0,
        solution_count=0,
    )
    optimized = bridge_module.Bridge.optimized

    # Another mission: received, nothing else.
    optimized(bridge, result(str(uuid.uuid4()), 10, 0.0))
    assert counters(bridge) == (1, 0, 0, 0, 0)
    assert core.solver_order == (0, -1)

    # The first accepted solution is adopted whatever it moves: it names the
    # frame every publisher of a merged component shares.
    optimized(bridge, result(core.mission_id, 1, 0.0))
    assert counters(bridge) == (2, 1, 0, 0, 1)
    assert core.solver_order == (1, 0)
    assert core.solution_order == (1, 0)

    # A replayed clock is not accepted again.
    optimized(bridge, result(core.mission_id, 1, 0.0))
    assert counters(bridge) == (3, 1, 0, 0, 1)

    # Accepted and unchanged, after the interval: the solver clock advances,
    # the frame does not.
    now[0] += 60.0
    optimized(bridge, result(core.mission_id, 2, 0.0))
    assert counters(bridge) == (4, 2, 1, 0, 1)
    assert core.solution_order == (1, 0)

    # Adopted.
    optimized(bridge, result(core.mission_id, 3, 0.06))
    assert counters(bridge) == (5, 3, 1, 0, 2)
    assert core.solution_order == (3, 0)
    assert core.correction_revision == 2

    # A refinement inside the interval: accepted and deferred, not adopted.
    now[0] += 3.0
    optimized(bridge, result(core.mission_id, 4, 0.12))
    assert counters(bridge) == (6, 4, 1, 1, 2)
    assert core.solver_order == (4, 0)
    assert core.solution_order == (3, 0)
    assert core.deferred_solution is not None

    # After the interval the next report is adopted with the refinement.
    now[0] += 7.0
    optimized(bridge, result(core.mission_id, 5, 0.12))
    assert counters(bridge) == (7, 5, 1, 1, 3)
    assert core.solution_order == (5, 0)
    assert core.deferred_solution is None


def test_parked_scans_repeat_only_at_the_scene_change_period(bridge_module):
    import math

    parked_since = bridge_module.parked_since
    rest = (1.0, 2.0, 0.0, 0.0, 0.0, 0.0, 1.0)

    def yawed(rad):
        return (1.0, 2.0, 0.0, 0.0, 0.0, math.sin(rad / 2), math.cos(rad / 2))

    assert not parked_since(None, rest, 10.0, 0.0)  # nothing normalized yet
    assert parked_since(rest, rest, 10.0, 9.0)
    assert parked_since(rest, yawed(0.04), 10.0, 9.0)
    assert not parked_since(rest, yawed(0.06), 10.0, 9.0)
    assert not parked_since(rest, (1.03, 2.0, 0.0, 0.0, 0.0, 0.0, 1.0), 10.0, 9.0)
    # A parked robot still feeds Swarm-SLAM's scene-change rule at its period.
    assert not parked_since(rest, rest, 9.0 + bridge_module.PARKED_REPUBLISH_S, 9.0)


def test_write_text_if_changed_skips_the_write_when_nothing_changed(
    tmp_path, bridge_module
):
    write_text_if_changed = bridge_module.write_text_if_changed
    path = tmp_path / "status.json"

    last = write_text_if_changed(path, "a", None)
    assert last == "a" and path.read_text() == "a"
    mtime = path.stat().st_mtime_ns

    # Unchanged text: no replace, the file is untouched.
    last = write_text_if_changed(path, "a", last)
    assert last == "a" and path.stat().st_mtime_ns == mtime

    # Changed text: written and returned as the new cache.
    last = write_text_if_changed(path, "b", last)
    assert last == "b" and path.read_text() == "b"


def test_bridge_start_removes_only_stale_unique_temporaries(tmp_path, bridge_module):
    """A crash between write and rename leaves a uniquely named temporary
    that no later writer reuses; the next bridge start deletes it, and
    never a temporary another process may still rename.
    """
    import os

    from autonomy.cslam import (
        STALE_TEMPORARY_AGE_S,
        remove_stale_unique_temporaries,
        write_unique_temporary,
    )

    names = bridge_module.BRIDGE_WRITTEN_FILES
    assert set(names) == {"snapshot.json", "status.json", "graph_solution.json"}
    stale = [write_unique_temporary(tmp_path / name, "{}") for name in names]
    fresh = write_unique_temporary(tmp_path / "status.json", "{}")
    unrelated = tmp_path / ".status.json.tmp"
    other_file = write_unique_temporary(tmp_path / "worker.json", "{}")
    (tmp_path / "mola").mkdir()
    nested = write_unique_temporary(tmp_path / "mola" / "status.json", "{}")
    unrelated.write_text("{}")
    now = fresh.stat().st_mtime
    old = now - STALE_TEMPORARY_AGE_S - 1.0
    for path in (*stale, unrelated, other_file, nested):
        os.utime(path, (old, old))

    removed = remove_stale_unique_temporaries(tmp_path, names, now=now)

    assert sorted(removed) == sorted(stale)
    assert not any(path.exists() for path in stale)
    assert all(path.exists() for path in (fresh, unrelated, other_file, nested))


def _authority(mission_id, run_id, epoch, revision):
    return {
        "robot_id": "robot_0",
        "mission_id": mission_id,
        "robot_map_epoch": epoch,
        "run_id": run_id,
        "component_id": "component:merged",
        "solution_order": [0, -1],
        "correction_revision": 0,
        "map_epoch": epoch,
        "mapping_graph_revision": revision,
        "geometry_revision": f"{revision:064x}",
        "map_source_stamp": {"sec": 0, "nanosec": 0},
        "navigation_frame": "robot_0/odom",
        "T_component_navigation": IDENTITY_SE3,
        "planning_frame": "robot_0/odom",
        "T_component_planning": IDENTITY_SE3,
    }


def test_authority_heartbeat_republishes_the_cache_verbatim_while_gated(bridge_module):
    """The heartbeat keeps MGG's snapshot alive across a transient stall.

    ``cslam_bridge._snapshot`` gates a *fresh* authority on sensor freshness,
    the reset ACK and a paired product; none of that used to gate the
    heartbeat, so a single slow tick sent ``resetting`` and expired MGG's
    snapshot (~3 s TTL). ``authority_heartbeat`` is the fix: keep the last
    good authority in service until a fresher one lands or the run itself
    changes.
    """
    from autonomy.map_epochs import robot_run_id

    heartbeat = bridge_module.authority_heartbeat
    mission = str(uuid.uuid4())
    run_id = robot_run_id(mission, "robot_0", 0)
    good = _authority(mission, run_id, 0, 7)
    kwargs = dict(
        robot_id="robot_0",
        mission_id=mission,
        robot_map_epoch=0,
        run_id=run_id,
        cache_age_s=0.0,
    )

    # A fresh authority is published and cached as-is.
    message, cache = heartbeat(good, None, **kwargs)
    assert message is good and cache is good

    # No fresh authority this tick (a gated build, or none attempted): the
    # cached one is re-sent byte-identical, never rebuilt or mutated.
    message, cache = heartbeat(None, cache, **kwargs)
    assert message is good and cache is good

    # A newer fresh authority replaces the cache, and stays authoritative on
    # the next gap; the bridge never regresses to a revision already
    # superseded.
    newer = _authority(mission, run_id, 0, 9)
    message, cache = heartbeat(newer, cache, **kwargs)
    assert message is newer and cache is newer
    message, cache = heartbeat(None, cache, **kwargs)
    assert message is newer

    # A run change (mission id, map epoch or run id) is a real reset: the
    # stale authority is never re-sent for a run it no longer names.
    reset_run_id = robot_run_id(mission, "robot_0", 1)
    message, cache = heartbeat(
        None,
        cache,
        robot_id="robot_0",
        mission_id=mission,
        robot_map_epoch=1,
        run_id=reset_run_id,
        cache_age_s=0.0,
    )
    assert message == {
        "robot_id": "robot_0",
        "mission_id": mission,
        "robot_map_epoch": 1,
        "run_id": reset_run_id,
        "state": "resetting",
    }
    assert cache is None

    # With nothing cached and nothing fresh, resetting is reported.
    message, cache = heartbeat(None, None, **kwargs)
    assert message["state"] == "resetting" and cache is None


def test_authority_heartbeat_resend_is_a_valid_causal_update(bridge_module):
    """The re-sent authority passes the contract that rejects causal rollback."""

    from adapters.mapping_authority import accepts_authority_update
    from autonomy.map_epochs import robot_run_id

    heartbeat = bridge_module.authority_heartbeat
    mission = str(uuid.uuid4())
    run_id = robot_run_id(mission, "robot_0", 0)
    good = _authority(mission, run_id, 0, 7)
    kwargs = dict(
        robot_id="robot_0",
        mission_id=mission,
        robot_map_epoch=0,
        run_id=run_id,
        cache_age_s=0.0,
    )

    assert accepts_authority_update(good, None)
    resent, _ = heartbeat(None, good, **kwargs)
    # Identical heartbeats are accepted, never treated as rollback.
    assert accepts_authority_update(resent, good)


def test_authority_heartbeat_stops_resending_after_the_resend_bound(bridge_module):
    """A stall that outlasts `AUTHORITY_RESEND_MAX_S` loses map authority.

    Dead sensors or TF used to publish ``resetting`` so MGG's snapshot and
    the server's live mapping expired; the re-send must not keep a robot
    with no fresh map authoritative forever.
    """
    from autonomy.map_epochs import robot_run_id

    heartbeat = bridge_module.authority_heartbeat
    bound = bridge_module.AUTHORITY_RESEND_MAX_S
    assert bound == 10.0
    mission = str(uuid.uuid4())
    run_id = robot_run_id(mission, "robot_0", 0)
    good = _authority(mission, run_id, 0, 7)
    identity = dict(
        robot_id="robot_0", mission_id=mission, robot_map_epoch=0, run_id=run_id
    )

    message, cache = heartbeat(None, good, **identity, cache_age_s=bound - 0.1)
    assert message is good and cache is good

    message, cache = heartbeat(None, good, **identity, cache_age_s=bound)
    assert message == {**identity, "state": "resetting"}
    assert cache is None

    # A fresh build is always published, whatever the age of the old cache.
    message, cache = heartbeat(good, None, **identity, cache_age_s=bound * 5)
    assert message is good and cache is good


def test_authority_heartbeat_publisher_sends_resetting_once_snapshot_stops_updating(
    bridge_module,
):
    """A `_snapshot` that never runs again cannot keep authority alive."""
    from autonomy.map_epochs import robot_run_id

    Publisher = bridge_module.AuthorityHeartbeatPublisher
    bound = bridge_module.AUTHORITY_RESEND_MAX_S
    published, now = [], [100.0]
    publisher = Publisher(
        published.append, period_s=1.0, log=lambda reason: None, clock=lambda: now[0]
    )
    mission = str(uuid.uuid4())
    run_id = robot_run_id(mission, "robot_0", 0)
    good = _authority(mission, run_id, 0, 7)
    publisher.update(good, fresh_at=now[0])

    now[0] += bound - 1.0
    publisher.tick()
    assert published[-1] is good

    now[0] += 1.0
    publisher.tick()
    assert published[-1] == {
        "robot_id": "robot_0",
        "mission_id": mission,
        "robot_map_epoch": 0,
        "run_id": run_id,
        "state": "resetting",
    }


def test_authority_heartbeat_publisher_ticks_regardless_of_slow_or_stalled_updates(
    bridge_module,
):
    """`tick` never waits on `update`: a `_snapshot` tick that is slow, or
    that never runs at all (the executor starved by other callbacks), delays
    only the next *fresh* authority, never the wire heartbeat itself.
    """

    Publisher = bridge_module.AuthorityHeartbeatPublisher
    published, logged, now = [], [], [0.0]
    publisher = Publisher(
        published.append,
        period_s=1.0,
        log=logged.append,
        clock=lambda: now[0],
    )

    publisher.update("authority-v1")
    # `update` is never called again here, simulating a `_snapshot` timer
    # that stalls for minutes; every scheduled tick still republishes the
    # last cached message, on schedule, independent of that stall.
    for _ in range(5):
        now[0] += 1.0
        publisher.tick()
    assert published == ["authority-v1"] * 5
    # Every tick published exactly on `period_s`: no actual gap, nothing
    # logged, despite five ticks.
    assert logged == []


def test_authority_heartbeat_publisher_never_logs_a_gap_while_resending_a_stale_cached_message(
    bridge_module,
):
    """Stale sensor input with uninterrupted heartbeats must never log a gap.

    `_snapshot` calls `update()` every tick regardless of whether it could
    build a *fresh* authority; when it could not (stale sensor input, no
    product yet, ...) it re-sends the cached one instead of nothing. That is
    a `_snapshot`-side build-failure diagnostic (`status.json`'s
    `authority_gap_reason`), never a heartbeat gap: the wire heartbeat
    itself never missed a beat.
    """

    Publisher = bridge_module.AuthorityHeartbeatPublisher
    published, logged, now = [], [], [0.0]
    publisher = Publisher(
        published.append,
        period_s=1.0,
        log=logged.append,
        clock=lambda: now[0],
    )

    for _ in range(10):
        # `_snapshot` re-sends the same cached authority every tick because
        # a fresh one could not be built (e.g. sensor input stale), exactly
        # as `authority_heartbeat` decides.
        publisher.update("authority-v1")
        now[0] += 1.0
        publisher.tick()

    assert published == ["authority-v1"] * 10
    assert logged == []


def test_authority_heartbeat_publisher_logs_no_authority_yet_before_any_update(
    bridge_module,
):
    Publisher = bridge_module.AuthorityHeartbeatPublisher
    published, logged, now = [], [], [0.0]
    publisher = Publisher(
        published.append,
        period_s=1.0,
        log=logged.append,
        clock=lambda: now[0],
    )

    # Nothing published yet, and not a full period since construction: no
    # gap reported prematurely.
    publisher.tick()
    assert published == [] and logged == []

    now[0] += 2.0
    publisher.tick()
    assert published == []
    assert logged == ["2.0s between sends: no authority yet"]


def test_authority_heartbeat_publisher_stamps_completion_after_publish_returns(
    bridge_module,
):
    """The reviewer's counterexample: a publish call that itself blocks for
    a long time must not corrupt the *next* tick's gap measurement by being
    sampled before the call (which would show a falsely small gap for the
    tick that actually blocked, and a falsely large one for the unrelated
    tick right after it); the completion timestamp is sampled only after
    `_publish` returns.
    """

    Publisher = bridge_module.AuthorityHeartbeatPublisher
    published, logged, now = [], [], [0.0]
    calls = []

    def fake_publish(message):
        calls.append(message)
        published.append(message)
        if len(calls) == 2:
            # The second tick's own publish call blocks for 10 s, as a slow
            # write or a blocked DDS call might, advancing the clock while
            # still inside `_publish`.
            now[0] += 10.0

    publisher = Publisher(
        fake_publish,
        period_s=1.0,
        log=logged.append,
        clock=lambda: now[0],
    )
    publisher.update("authority-v1")

    now[0] += 1.0
    publisher.tick()  # completes at t=1
    assert published == ["authority-v1"]
    assert logged == []

    now[0] += 1.0
    publisher.tick()  # starts at t=2; `_publish` blocks until t=12
    assert published == ["authority-v1"] * 2
    # The true 11 s gap since the first completion (t=1) is caught here,
    # exactly because completion is stamped after `_publish` returns.
    assert logged == ["11.0s between sends: send blocked 10.0s (map epoch lock or DDS)"]

    now[0] += 1.0
    publisher.tick()  # starts at t=13; `_publish` is instant, completes at t=13
    assert published == ["authority-v1"] * 3
    # No new log entry: the true interval since the second tick's own
    # completion (t=12) is 1 s. A pre-publish timestamp would have compared
    # this tick's start (t=13) against the second tick's *pre-call* sample
    # (t=2) instead, falsely reporting an ~11 s gap that never happened.
    assert logged == ["11.0s between sends: send blocked 10.0s (map epoch lock or DDS)"]


def test_authority_heartbeat_publisher_reset_replaces_the_cached_authority(
    bridge_module,
):
    """A map-epoch reset must never resend the old authority: `update`
    replaces the cache with whatever `authority_heartbeat` decided, and the
    next tick publishes exactly that, matching its own contract end to end.
    """

    from autonomy.map_epochs import robot_run_id

    Publisher = bridge_module.AuthorityHeartbeatPublisher
    heartbeat = bridge_module.authority_heartbeat
    published, now = [], [0.0]
    # This test exercises `authority_heartbeat`'s own cache invalidation (a
    # mission/run/epoch field mismatch inside the message), not the
    # publisher's stat-level epoch fencing (covered separately below), so
    # the durable epoch identity is held constant throughout.
    publisher = Publisher(
        published.append,
        period_s=1.0,
        log=lambda reason: None,
        clock=lambda: now[0],
    )

    mission = str(uuid.uuid4())
    run_id0 = robot_run_id(mission, "robot_0", 0)
    good = _authority(mission, run_id0, 0, 7)
    kwargs0 = dict(
        robot_id="robot_0",
        mission_id=mission,
        robot_map_epoch=0,
        run_id=run_id0,
        cache_age_s=0.0,
    )

    message, cache = heartbeat(good, None, **kwargs0)
    publisher.update(message)
    publisher.tick()
    assert published[-1] == good

    # The build is momentarily gated (e.g. sensor stale): the cache is
    # resent verbatim, never silently dropped.
    message, cache = heartbeat(None, cache, **kwargs0)
    publisher.update(message)
    publisher.tick()
    assert published[-1] == good

    # A real epoch reset: the cache no longer names the current run, so the
    # decision falls through to `resetting`, and the publisher immediately
    # starts sending that instead, never the stale authority again.
    run_id1 = robot_run_id(mission, "robot_0", 1)
    kwargs1 = dict(
        robot_id="robot_0",
        mission_id=mission,
        robot_map_epoch=1,
        run_id=run_id1,
        cache_age_s=0.0,
    )
    message, cache = heartbeat(None, cache, **kwargs1)
    assert message["state"] == "resetting" and cache is None
    publisher.update(message)
    publisher.tick()
    assert published[-1] == message
    assert published[-1] != good


def test_authority_heartbeat_publisher_invalidate_clears_the_cache_immediately(
    bridge_module,
):
    Publisher = bridge_module.AuthorityHeartbeatPublisher
    published, logged, now = [], [], [0.0]
    publisher = Publisher(
        published.append,
        period_s=1.0,
        log=logged.append,
        clock=lambda: now[0],
    )

    publisher.update("authority-v1")
    now[0] += 1.0
    publisher.tick()
    assert published == ["authority-v1"]

    publisher.invalidate()
    now[0] += 1.0
    publisher.tick()
    # Nothing published this tick: the cache was cleared, not merely stale.
    assert published == ["authority-v1"]

    now[0] += 1.0
    publisher.tick()
    assert logged[-1].endswith(": map epoch retired")


def _claimed_bridge(tmp_path, bridge_module, monkeypatch):
    """A namespace standing in for `Bridge`, on a claimed epoch 0 under
    `tmp_path`, whose `authority_pub` records every published payload.
    Returns (bridge, mission, message) where `message` names epoch 0's run.
    """

    from autonomy.map_epochs import claim_map_epoch, robot_run_id

    monkeypatch.setattr(bridge_module, "String", lambda data: NS(data=data))
    mission = str(uuid.uuid4())
    claim_map_epoch(tmp_path, mission, "robot_0")  # epoch 0
    published = []
    bridge = NS(
        root=tmp_path / mission / "robot_0",
        authority_pub=NS(publish=lambda message: published.append(message.data)),
        published=published,
        _authority_send_lock=threading.Lock(),
        _authority_closed=False,
    )
    message = _authority(mission, robot_run_id(mission, "robot_0", 0), 0, 3)
    return bridge, mission, message


def test_send_authority_stops_once_a_new_epoch_is_claimed(
    tmp_path, bridge_module, monkeypatch
):
    """The real `Bridge._send_authority` and the real `claim_map_epoch`:
    no `Bridge.snapshot()` involved, so an old bridge whose executor is
    stalled still stops sending the moment the durable epoch moves on.
    """

    from autonomy.map_epochs import claim_map_epoch

    bridge, mission, message = _claimed_bridge(tmp_path, bridge_module, monkeypatch)
    send = bridge_module.Bridge._send_authority

    assert send(bridge, message) is None
    assert bridge.published == [json.dumps(message, allow_nan=False)]

    claim_map_epoch(tmp_path, mission, "robot_0")  # epoch 1 retires epoch 0
    assert send(bridge, message) == "map epoch retired"
    assert len(bridge.published) == 1


def test_send_authority_fails_closed_when_the_epoch_cannot_be_read(
    tmp_path, bridge_module, monkeypatch
):
    """A corrupt epoch record raises (the heartbeat reports it as a failed
    send), and an absent one is declined: never "probably still current".
    """

    bridge, _, message = _claimed_bridge(tmp_path, bridge_module, monkeypatch)
    send = bridge_module.Bridge._send_authority

    (bridge.root / "map-epoch.json").write_text("{not json")
    with pytest.raises(ValueError):
        send(bridge, message)
    (bridge.root / "map-epoch.json").unlink()
    assert send(bridge, message) == "no map epoch claimed"
    assert bridge.published == []

    logged, now = [], [0.0]
    publisher = bridge_module.AuthorityHeartbeatPublisher(
        lambda m: send(bridge, m), period_s=1.0, log=logged.append, clock=lambda: now[0]
    )
    (bridge.root / "map-epoch.json").write_text("{not json")
    publisher.update(message)
    now[0] += 2.0
    publisher.tick()
    assert bridge.published == []
    assert logged and logged[-1].startswith("2.0s between sends: send failed (")


def test_heartbeat_never_sends_a_message_selected_before_a_new_epoch_claim(
    tmp_path, bridge_module, monkeypatch
):
    """The heartbeat reads its cached epoch-0 message, then another thread
    claims epoch 1 before the send: barriers pin exactly that interleaving,
    and the send is declined because it re-reads the epoch under the lock.
    """

    from autonomy.map_epochs import claim_map_epoch

    bridge, mission, message = _claimed_bridge(tmp_path, bridge_module, monkeypatch)
    selected, claimed = threading.Event(), threading.Event()
    logged = []

    def send(selected_message):
        selected.set()  # tick() has read the cache
        assert claimed.wait(timeout=5)
        return bridge_module.Bridge._send_authority(bridge, selected_message)

    now = [0.0]
    publisher = bridge_module.AuthorityHeartbeatPublisher(
        send, period_s=1.0, log=logged.append, clock=lambda: now[0]
    )
    publisher.update(message)
    now[0] += 2.0
    thread = threading.Thread(target=publisher.tick, daemon=True)
    thread.start()
    assert selected.wait(timeout=5)
    claim_map_epoch(tmp_path, mission, "robot_0")  # epoch 1
    claimed.set()
    thread.join(timeout=5)

    assert not thread.is_alive()
    assert bridge.published == []
    assert logged == ["2.0s between sends: map epoch retired"]


def test_epoch_claim_waits_for_an_in_flight_send_then_retires_it(
    tmp_path, bridge_module, monkeypatch
):
    """A send in flight holds map_epoch_lock from its epoch check through
    its publish: a concurrent `claim_map_epoch()` blocks until the publish
    returns, and the next send is declined. The claim can never land
    between the check and the publish.
    """

    from autonomy.map_epochs import claim_map_epoch

    bridge, mission, message = _claimed_bridge(tmp_path, bridge_module, monkeypatch)
    publishing, release = threading.Event(), threading.Event()

    def blocking_publish(payload):
        publishing.set()
        assert release.wait(timeout=5)
        bridge.published.append(payload.data)

    bridge.authority_pub = NS(publish=blocking_publish)
    send = bridge_module.Bridge._send_authority
    sender = threading.Thread(target=send, args=(bridge, message), daemon=True)
    sender.start()
    assert publishing.wait(timeout=5)

    claimer = threading.Thread(
        target=claim_map_epoch, args=(tmp_path, mission, "robot_0"), daemon=True
    )
    claimer.start()
    claimer.join(timeout=0.2)
    assert claimer.is_alive()  # blocked on map_epoch_lock behind the send

    release.set()
    sender.join(timeout=5)
    claimer.join(timeout=5)
    assert not sender.is_alive() and not claimer.is_alive()
    assert len(bridge.published) == 1
    assert send(bridge, message) == "map epoch retired"
    assert len(bridge.published) == 1


def _map_epoch_lock_is_free(peer_root):
    """Probe `map_epoch_lock` from a separate open file, without waiting."""

    import fcntl

    with (peer_root / "map-epoch.lock").open("a") as stream:
        try:
            fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            return False
        fcntl.flock(stream, fcntl.LOCK_UN)
        return True


def test_snapshot_builds_outside_map_epoch_lock_and_fences_each_write(
    tmp_path, bridge_module, monkeypatch
):
    """`Bridge.snapshot()` no longer holds map_epoch_lock while `_snapshot`
    reads the product and builds the authority (the heartbeat needs that
    lock before every send); each file write re-validates the epoch under
    the lock instead, and a retired epoch writes nothing.
    """

    from autonomy.map_epochs import claim_map_epoch

    bridge, mission, message = _claimed_bridge(tmp_path, bridge_module, monkeypatch)
    Bridge = bridge_module.Bridge
    bridge.core = NS(run_id=message["run_id"])
    bridge._authority_heartbeat = bridge_module.AuthorityHeartbeatPublisher(
        lambda m: None, period_s=1.0, log=lambda reason: None
    )
    status = bridge.root / "status.json"
    free_during_build, claim_mid_tick = [], []

    def _snapshot():
        free_during_build.append(_map_epoch_lock_is_free(bridge.root))
        bridge._authority_heartbeat.update(message)
        if claim_mid_tick:
            claim_map_epoch(tmp_path, mission, "robot_0")  # epoch 1, mid-tick
        bridge_module.write_text_if_changed(
            status,
            "tick",
            None,
            replace=lambda temporary, path: Bridge._replace_if_current(
                bridge, temporary, path
            ),
        )

    bridge._snapshot = _snapshot
    Bridge.snapshot(bridge)
    assert free_during_build == [True]
    assert status.read_text() == "tick"

    # A claim landing after the early epoch check: the fenced write
    # refuses, leaves no temporary behind, and the cache is invalidated.
    claim_mid_tick.append(True)
    Bridge.snapshot(bridge)
    assert free_during_build == [True, True]
    assert not status.exists()  # the claim deleted it; nothing recreated it
    assert list(bridge.root.glob(".status.json.*.tmp")) == []
    assert bridge._authority_heartbeat._message is None


def test_retired_and_current_bridge_writers_never_share_a_temporary(
    tmp_path, bridge_module
):
    """The review's interleaving: an epoch-0 bridge passed its early check,
    a claim moved to epoch 1, the epoch-1 bridge wrote its snapshot
    temporary and paused before its fenced rename, then the epoch-0 bridge
    wrote its own. Whichever rename runs first, snapshot.json holds only
    the current bytes, and the retired writer never deletes the current
    writer's temporary.
    """

    from autonomy.cslam import publish_snapshot_if_new
    from autonomy.map_epochs import claim_map_epoch, robot_run_id

    Bridge = bridge_module.Bridge
    mission = str(uuid.uuid4())
    root = tmp_path / mission / "robot_0"
    claim_map_epoch(tmp_path, mission, "robot_0")  # epoch 0
    claim_map_epoch(tmp_path, mission, "robot_0")  # epoch 1
    writers = {
        "current": NS(root=root, core=NS(run_id=robot_run_id(mission, "robot_0", 1))),
        "retired": NS(root=root, core=NS(run_id=robot_run_id(mission, "robot_0", 0))),
    }
    snapshot = root / "snapshot.json"

    def write(name, written, go, errors):
        def replace(temporary, path):
            written.set()  # temporary written, rename pending
            assert go.wait(timeout=5)
            Bridge._replace_if_current(writers[name], temporary, path)

        try:
            publish_snapshot_if_new(snapshot, {"writer": name}, 1, -1, replace=replace)
        except Exception as exc:
            errors.append(exc)

    for renames in (("current", "retired"), ("retired", "current")):
        snapshot.unlink(missing_ok=True)
        written = {name: threading.Event() for name in writers}
        go = {name: threading.Event() for name in writers}
        errors = {name: [] for name in writers}
        threads = {
            name: threading.Thread(
                target=write,
                args=(name, written[name], go[name], errors[name]),
                daemon=True,
            )
            for name in writers
        }
        threads["current"].start()
        assert written["current"].wait(timeout=5)
        threads["retired"].start()  # writes after the current writer did
        assert written["retired"].wait(timeout=5)
        for name in renames:
            go[name].set()
            threads[name].join(timeout=5)
            assert not threads[name].is_alive()

        assert errors["current"] == [], renames
        assert [type(error) for error in errors["retired"]] == [
            bridge_module.MapEpochRetired
        ]
        assert json.loads(snapshot.read_text()) == {"writer": "current"}, renames
        assert list(root.glob(".snapshot.json.*.tmp")) == []


def _running_bridge(tmp_path, bridge_module, monkeypatch, *, period_s=0.01):
    """`_claimed_bridge` plus what the real `Bridge.close()` touches: a
    heartbeat thread running the real `_send_authority`/`_log_authority_gap`,
    a recording logger, and stubbed sensor-domain teardown. `bridge.events`
    records publishes, gap logs, errors and teardown in order.
    """

    bridge, mission, message = _claimed_bridge(tmp_path, bridge_module, monkeypatch)
    Bridge = bridge_module.Bridge
    events = []
    bridge.events = events
    bridge.core = NS(run_id=message["run_id"])
    bridge.closed = threading.Event()
    bridge.depth_capture = NS(close=lambda: None)
    bridge._authority_send_lock = threading.Lock()
    bridge._authority_closed = False
    bridge.authority_pub = NS(publish=lambda payload: events.append("publish"))
    bridge.get_logger = lambda: NS(
        warn=lambda text, **kwargs: events.append(("warn", text, kwargs)),
        error=lambda text: events.append(("error", text)),
    )
    bridge.sensor_executor = NS(shutdown=lambda timeout_sec: events.append("shutdown"))
    bridge.sensor_thread = None
    bridge.sensor_context = object()
    bridge.sensor_node = NS(destroy_node=lambda: events.append("destroy"))
    bridge._authority_heartbeat = bridge_module.AuthorityHeartbeatPublisher(
        lambda m: Bridge._send_authority(bridge, m),
        period_s=period_s,
        log=lambda reason: Bridge._log_authority_gap(bridge, reason),
    )
    bridge._authority_heartbeat.update(message)
    bridge.authority_heartbeat_thread = threading.Thread(
        target=bridge._authority_heartbeat.run, args=(bridge.closed,), daemon=True
    )
    return bridge, mission, message


def test_close_waits_for_an_in_flight_send_and_nothing_is_sent_after(
    tmp_path, bridge_module, monkeypatch
):
    """The real `Bridge.close()` with shutdown during a publish in flight:
    close() does not return until that publish does, and after it returns
    nothing is published or logged, before or after ROS teardown.
    """

    bridge, _, _ = _running_bridge(tmp_path, bridge_module, monkeypatch)
    publishing, release = threading.Event(), threading.Event()

    def blocking_publish(payload):
        publishing.set()
        assert release.wait(timeout=5)
        bridge.events.append("publish")

    bridge.authority_pub = NS(publish=blocking_publish)
    bridge.authority_heartbeat_thread.start()
    assert publishing.wait(timeout=5)

    closer = threading.Thread(
        target=bridge_module.Bridge.close, args=(bridge,), daemon=True
    )
    closer.start()
    closer.join(timeout=0.2)
    assert closer.is_alive()  # waiting on the publish in flight
    assert "destroy" not in bridge.events

    release.set()
    closer.join(timeout=5)
    assert not closer.is_alive()
    assert not bridge.authority_heartbeat_thread.is_alive()
    returned = list(bridge.events)
    assert returned.index("publish") < returned.index("destroy")

    time.sleep(0.1)  # ten heartbeat periods: nothing more happens
    assert bridge.events == returned
    assert [event for event in returned if event == "publish"] == ["publish"]


def test_close_after_a_join_timeout_leaves_the_thread_fenced(
    tmp_path, bridge_module, monkeypatch
):
    """The join-timeout path of the real `Bridge.close()`: the heartbeat is
    blocked on map_epoch_lock (held here, as a slow claim would), close()
    gives up joining, logs, and tears ROS down. Once the lock is released
    the thread passes its epoch check but publishes and logs nothing.
    """

    from autonomy.map_epochs import map_epoch_lock

    bridge, _, _ = _running_bridge(tmp_path, bridge_module, monkeypatch)
    monkeypatch.setattr(bridge_module, "AUTHORITY_HEARTBEAT_JOIN_TIMEOUT_S", 0.05)
    sending = threading.Event()
    heartbeat = bridge._authority_heartbeat
    real_send = heartbeat._send

    def send(message):
        sending.set()
        return real_send(message)

    heartbeat._send = send
    with map_epoch_lock(bridge.root):
        bridge.authority_heartbeat_thread.start()
        assert sending.wait(timeout=5)
        time.sleep(0.05)  # now blocked on map_epoch_lock
        bridge_module.Bridge.close(bridge)
        assert bridge.authority_heartbeat_thread.is_alive()
        assert bridge.events[0][0] == "error"
        assert bridge.events[1:] == ["shutdown", "destroy"]
    bridge.authority_heartbeat_thread.join(timeout=5)
    assert not bridge.authority_heartbeat_thread.is_alive()
    assert "publish" not in bridge.events
    assert not any(
        event[0] == "warn" for event in bridge.events if type(event) is tuple
    )


def test_cache_lock_send_lock_and_map_epoch_lock_never_deadlock(
    tmp_path, bridge_module, monkeypatch
):
    """Every path that takes more than one of the three locks, hammered at
    once: the heartbeat (cache lock, then map_epoch_lock -> send lock, then
    send lock to log), the main executor (cache lock via update/invalidate,
    map_epoch_lock via `_replace_if_current`), other processes' claims
    (map_epoch_lock) and `close()` (send lock). All finish within bounds.
    """

    from autonomy.map_epochs import claim_map_epoch

    bridge, mission, message = _running_bridge(
        tmp_path, bridge_module, monkeypatch, period_s=0.0005
    )
    Bridge = bridge_module.Bridge
    stop = threading.Event()
    target = bridge.root / "status.json"
    # Any thread dying on an exception would also leave it "not alive".
    thread_errors = []
    monkeypatch.setattr(
        threading, "excepthook", lambda args: thread_errors.append(args.exc_value)
    )

    def executor():
        while not stop.is_set():
            bridge._authority_heartbeat.update(message)
            temporary = bridge_module.write_unique_temporary(target, "tick")
            try:
                Bridge._replace_if_current(bridge, temporary, target)
            except bridge_module.MapEpochRetired:
                bridge._authority_heartbeat.invalidate()

    def claimer():
        for _ in range(20):
            claim_map_epoch(tmp_path, mission, "robot_0")

    workers = [threading.Thread(target=executor, daemon=True) for _ in range(2)]
    bridge.authority_heartbeat_thread.start()
    for worker in workers:
        worker.start()
    deadline = time.monotonic() + 5
    while "publish" not in bridge.events and time.monotonic() < deadline:
        time.sleep(0.001)
    workers.append(threading.Thread(target=claimer, daemon=True))
    workers[-1].start()
    time.sleep(0.2)
    closer = threading.Thread(target=Bridge.close, args=(bridge,), daemon=True)
    closer.start()
    closer.join(timeout=5)
    stop.set()
    for worker in workers:
        worker.join(timeout=5)
    assert not closer.is_alive()
    assert not any(worker.is_alive() for worker in workers)
    assert not bridge.authority_heartbeat_thread.is_alive()
    assert "publish" in bridge.events
    assert thread_errors == []
    # The heartbeat turns a failing send into a logged reason, not a crash.
    warnings = [event[1] for event in bridge.events if type(event) is tuple]
    assert not any("send failed" in text for text in warnings), warnings


def test_heartbeat_on_a_real_clock_logs_no_gap_while_sends_complete_on_time(
    bridge_module,
):
    """`run()` with the real monotonic clock and an instant send: waiting
    one period after each send makes every interval slightly longer than
    the period, which is scheduling jitter, not a gap MGG can observe.
    """

    sent, logged = [], []
    publisher = bridge_module.AuthorityHeartbeatPublisher(
        lambda message: sent.append(message), period_s=0.02, log=logged.append
    )
    publisher.update("authority-v1")
    closed = threading.Event()
    thread = threading.Thread(target=publisher.run, args=(closed,), daemon=True)
    thread.start()
    time.sleep(0.3)
    closed.set()
    thread.join(timeout=5)
    assert len(sent) >= 5
    assert logged == []


def test_heartbeat_gap_reason_separates_a_blocked_send_from_a_late_tick(
    bridge_module,
):
    """A real gap is logged once the interval between completed sends
    exceeds 1.5 periods, naming whether the send itself blocked (on
    map_epoch_lock or DDS) or the tick started late.
    """

    now, logged = [0.0], []
    blocking = []

    def send(message):
        if blocking:
            now[0] += blocking.pop()

    publisher = bridge_module.AuthorityHeartbeatPublisher(
        send, period_s=1.0, log=logged.append, clock=lambda: now[0]
    )
    publisher.update("authority-v1")
    now[0] += 1.0
    publisher.tick()
    now[0] += 1.4  # jitter below 1.5 periods: not a gap
    publisher.tick()
    assert logged == []

    now[0] += 1.0
    blocking.append(2.0)
    publisher.tick()
    assert logged == ["3.0s between sends: send blocked 2.0s (map epoch lock or DDS)"]

    now[0] += 4.0
    publisher.tick()
    assert (
        logged[-1]
        == "4.0s between sends: heartbeat tick started 4.0s after the last send"
    )


def test_gap_log_is_rate_limited_and_silent_after_close(
    tmp_path, bridge_module, monkeypatch
):
    bridge, _, _ = _running_bridge(tmp_path, bridge_module, monkeypatch)
    log = bridge_module.Bridge._log_authority_gap

    log(bridge, "3.0s between sends: map epoch retired")
    assert bridge.events == [
        (
            "warn",
            "map authority heartbeat gap (3.0s between sends: map epoch retired)",
            {"throttle_duration_sec": 5.0},
        )
    ]
    bridge._authority_closed = True
    log(bridge, "anything")
    assert len(bridge.events) == 1


def test_heartbeat_skips_a_tick_instead_of_stalling_behind_a_slow_lock_holder(
    tmp_path, bridge_module, monkeypatch
):
    """Another thread holds map_epoch_lock (a slow claim, worker fsync or
    watermark write): the tick gives up after `AUTHORITY_EPOCH_LOCK_WAIT_S`
    without sending, and the gap log names the cause.
    """

    from autonomy.map_epochs import map_epoch_lock

    bridge, _, message = _claimed_bridge(tmp_path, bridge_module, monkeypatch)
    monkeypatch.setattr(bridge_module, "AUTHORITY_EPOCH_LOCK_WAIT_S", 0.1)
    logged = []
    publisher = bridge_module.AuthorityHeartbeatPublisher(
        lambda m: bridge_module.Bridge._send_authority(bridge, m),
        period_s=0.2,
        log=logged.append,
    )
    publisher.update(message)
    holding, release = threading.Event(), threading.Event()

    def slow_holder():
        with map_epoch_lock(bridge.root):
            holding.set()
            release.wait(timeout=5)

    holder = threading.Thread(target=slow_holder, daemon=True)
    holder.start()
    assert holding.wait(timeout=5)
    time.sleep(0.3)  # more than 1.5 periods since the publisher started
    started = time.monotonic()
    publisher.tick()
    elapsed = time.monotonic() - started
    release.set()
    holder.join(timeout=5)

    assert 0.1 <= elapsed < 0.2  # bounded by the lock wait, not the holder
    assert bridge.published == []
    assert len(logged) == 1 and logged[0].endswith("s between sends: epoch lock busy")


def test_an_unserializable_candidate_never_evicts_the_last_good_authority(
    bridge_module,
):
    """A freshly built authority that cannot be sent (a NaN, which the wire
    JSON forbids) is rejected before it can replace the cache: the last
    good authority keeps being re-sent, or `resetting` when there is none.
    """

    heartbeat = bridge_module.authority_heartbeat
    mission = str(uuid.uuid4())
    run_id = str(uuid.uuid4())
    kwargs = dict(
        robot_id="robot_0",
        mission_id=mission,
        robot_map_epoch=0,
        run_id=run_id,
        cache_age_s=0.0,
    )
    good = _authority(mission, run_id, 0, 3)
    invalid = {
        **_authority(mission, run_id, 0, 4),
        "T_component_planning": [float("nan")],
    }

    message, cache = heartbeat(invalid, good, **kwargs)
    assert message is good and cache is good

    message, cache = heartbeat(invalid, None, **kwargs)
    assert message["state"] == "resetting" and cache is None


def event_bridge(module, monkeypatch):
    bridge = object.__new__(module.Bridge)
    bridge.pending_cloud = None
    bridge.pending_cloud_since = 0.0
    bridge.normalize_retry_s = 0.05
    bridge.sensor_node = NS()
    bridge.timers = []
    bridge._shared_lock = threading.Lock()
    bridge.capture_tf_lookup_misses = 0
    bridge.capture_wakes = []
    bridge.capture_ready = NS(trigger=lambda: bridge.capture_wakes.append(True))

    class Timer:
        def __init__(self, period, callback):
            self.timer_period_ns = int(period * 1_000_000_000)
            self.callback = callback
            self.cancelled = False

        @property
        def period(self):
            return self.timer_period_ns / 1_000_000_000

        def cancel(self):
            self.cancelled = True

        def reset(self):
            self.cancelled = False

    def timer(node, period, callback):
        handle = Timer(period, callback)
        bridge.timers.append(handle)
        return None, handle

    monkeypatch.setattr(module, "create_steady_timer", timer)
    _, bridge.normalize_retry_timer = timer(bridge, 0.05, bridge.normalize)
    _, bridge.capture_retry_timer = timer(bridge, 0.5, bridge.flush_captures)
    bridge.normalize_retry_timer.cancel()
    bridge.capture_retry_timer.cancel()
    bridge.get_logger = lambda: NS(warn=lambda *args, **kwargs: None)
    return bridge


def test_raw_cloud_normalizes_without_periodic_poll(bridge_module, monkeypatch):
    bridge = event_bridge(bridge_module, monkeypatch)
    normalized = []
    bridge.normalize = lambda: normalized.append(bridge.pending_cloud)
    cloud = object()
    bridge.raw_cloud(cloud)
    assert normalized == [cloud]
    assert len(bridge.timers) == 2 and all(t.cancelled for t in bridge.timers)


def test_missing_tf_retries_only_while_pending_and_expires(bridge_module, monkeypatch):
    bridge = event_bridge(bridge_module, monkeypatch)
    now = [10.0]
    monkeypatch.setattr(bridge_module.time, "monotonic", lambda: now[0])
    bridge.base, bridge.odom_frame = "base", "odom"

    def missing(*args):
        raise bridge_module.TransformException()

    bridge.tf = NS(lookup_transform=missing)
    cloud = NS(header=NS(stamp=NS(sec=0, nanosec=0), frame_id="lidar"))
    bridge.raw_cloud(cloud)
    assert bridge.normalize_retry_timer.period == 0.05
    first = bridge.normalize_retry_timer
    now[0] += 0.05
    first.callback()
    assert bridge.normalize_retry_timer is first and not first.cancelled
    assert bridge.normalize_retry_timer.period == 0.1
    assert bridge.capture_tf_lookup_misses == 2
    now[0] += bridge_module.AUTHORITY_SENSOR_TTL_S
    bridge.normalize_retry_timer.callback()
    assert bridge.pending_cloud is None
    assert bridge.normalize_retry_timer.cancelled
    assert all(timer.cancelled for timer in bridge.timers)


def test_keyframe_join_flushes_on_events_and_arms_only_pending_deadline(
    bridge_module, monkeypatch
):
    bridge = event_bridge(bridge_module, monkeypatch)
    now = [10.0]
    monkeypatch.setattr(bridge_module.time, "monotonic", lambda: now[0])
    bridge.core = NS(mission_id="m", map_epoch=0)
    bridge.clouds, bridge.odoms, bridge.pending_capture_since = {}, {}, {}
    ready = [False]
    consumed = []

    def consume(seq):
        if seq in bridge.clouds and seq in bridge.odoms and ready[0]:
            bridge.clouds.pop(seq)
            bridge.odoms.pop(seq)
            bridge.pending_capture_since.pop(seq)
            consumed.append(seq)

    bridge.consume = consume
    bridge.key_cloud(NS(mission_id="m", map_epoch=0, id=1, pointcloud="cloud"))
    assert len(bridge.timers) == 2 and all(t.cancelled for t in bridge.timers)
    bridge.key_odom(NS(mission_id="m", map_epoch=0, id=1, odom="odom"))
    assert bridge.capture_retry_timer.period == bridge_module.RAW_CAPTURE_JOIN_GRACE_S
    waiting = bridge.capture_retry_timer
    ready[0] = True
    # This is also invoked by the raw-capture guard condition on the peer executor.
    bridge.flush_captures()
    assert consumed == [1]
    assert waiting.cancelled
    assert bridge.capture_retry_timer.cancelled
    bridge.flush_captures()
    assert len(bridge.timers) == 2


def test_tf_recovery_cancels_retry_even_for_parked_cloud(bridge_module, monkeypatch):
    bridge = event_bridge(bridge_module, monkeypatch)
    now = [10.0]
    monkeypatch.setattr(bridge_module.time, "monotonic", lambda: now[0])
    bridge.base, bridge.odom_frame = "base", "odom"
    ready = [False]
    transform = NS(translation=NS(x=0.0, y=0.0, z=0.0), rotation=NS(x=0, y=0, z=0, w=1))

    def lookup(*args):
        if not ready[0]:
            raise bridge_module.TransformException()
        return NS(transform=transform)

    bridge.tf = NS(lookup_transform=lookup)
    bridge.last_normalized_pose = (0, 0, 0, 0, 0, 0, 1)
    bridge.last_normalized_at = 9.0
    bridge.captures_skipped_parked = 0
    bridge._shared_lock = threading.Lock()
    cloud = NS(header=NS(stamp=NS(sec=0, nanosec=0), frame_id="lidar"))
    bridge.raw_cloud(cloud)
    retry = bridge.normalize_retry_timer
    ready[0] = True
    now[0] += 0.05
    retry.callback()
    assert bridge.pending_cloud is None
    assert bridge.normalize_retry_timer.cancelled
    assert retry.cancelled
    assert bridge.captures_skipped_parked == 1
    assert bridge.last_sensor_at == now[0]


def test_raw_capture_join_deadline_preserves_grace_and_cleans_timer(
    bridge_module, monkeypatch
):
    bridge = event_bridge(bridge_module, monkeypatch)
    now = [10.0]
    monkeypatch.setattr(bridge_module.time, "monotonic", lambda: now[0])
    bridge._shared_lock = threading.Lock()
    bridge.raw_capture_enabled = True
    bridge.raw_captures, bridge.raw_capture_metadata = {}, {}
    bridge.raw_capture_collisions = {}
    bridge.raw_capture_source_reset = False
    bridge.capture_calibrations = {}
    bridge.core = NS(mission_id="m", map_epoch=0)
    bridge.clouds, bridge.odoms, bridge.pending_capture_since = {}, {}, {}
    bridge.dropped = 0
    bridge.key_cloud(NS(mission_id="m", map_epoch=0, id=1, pointcloud="cloud"))
    odom = NS(header=NS(stamp=NS(sec=3, nanosec=0)))
    bridge.key_odom(NS(mission_id="m", map_epoch=0, id=1, odom=odom))
    assert bridge.clouds and bridge.odoms
    deadline = bridge.capture_retry_timer
    now[0] += bridge_module.RAW_CAPTURE_JOIN_GRACE_S
    deadline.callback()
    assert not bridge.clouds and not bridge.odoms
    assert not bridge.pending_capture_since
    assert bridge.dropped == 1  # no calibration: existing fail-closed behavior
    assert deadline.cancelled
    assert bridge.capture_retry_timer.cancelled


def test_tf_retry_never_schedules_beyond_sensor_freshness_limit(
    bridge_module, monkeypatch
):
    bridge = event_bridge(bridge_module, monkeypatch)
    monkeypatch.setattr(bridge_module.time, "monotonic", lambda: 12.8)
    bridge.pending_cloud_since = 10.0
    bridge.normalize_retry_s = 1.0
    bridge._retry_normalize()
    assert bridge.normalize_retry_timer.period == pytest.approx(0.2)


def test_trimming_one_keyframe_cache_keeps_other_halfs_join_deadline(
    bridge_module, monkeypatch
):
    bridge = event_bridge(bridge_module, monkeypatch)
    bridge.clouds = {seq: object() for seq in range(101)}
    bridge.odoms = {0: object()}
    bridge.pending_capture_since = {seq: 10.0 for seq in range(101)}
    bridge.dropped = 0
    bridge.consume(100)  # unmatched input still trims the overfull cloud cache
    assert 0 not in bridge.clouds and 0 in bridge.odoms
    assert bridge.pending_capture_since[0] == 10.0
    assert bridge.dropped == 1


@pytest.mark.parametrize("kind", ["normalize", "capture"])
def test_capture_retry_reuses_timer_object(bridge_module, monkeypatch, kind):
    bridge = event_bridge(bridge_module, monkeypatch)
    monkeypatch.setattr(bridge_module.time, "monotonic", lambda: 10.0)
    if kind == "normalize":
        bridge.pending_cloud_since = 10.0
        arm = bridge._retry_normalize
        timer_name = "normalize_retry_timer"
    else:
        bridge.clouds, bridge.odoms = {1: object()}, {1: object()}
        bridge.pending_capture_since = {1: 10.0}
        bridge.consume = lambda seq: None
        arm = bridge.flush_captures
        timer_name = "capture_retry_timer"
    arm()
    timer = getattr(bridge, timer_name)
    arm()
    assert getattr(bridge, timer_name) is timer


def test_bridge_init_has_no_periodic_capture_polls():
    import ast

    bridge = next(
        node
        for node in ast.parse(BRIDGE_SOURCE.read_text()).body
        if isinstance(node, ast.ClassDef) and node.name == "Bridge"
    )
    init = next(
        node for node in bridge.body if getattr(node, "name", None) == "__init__"
    )
    calls = [node for node in ast.walk(init) if isinstance(node, ast.Call)]
    assert not [
        call
        for call in calls
        if isinstance(call.func, ast.Attribute) and call.func.attr == "create_timer"
    ]
    callbacks = [
        call.args[2].attr
        for call in calls
        if isinstance(call.func, ast.Name) and call.func.id == "create_steady_timer"
    ]
    assert sorted(callbacks) == ["flush_captures", "normalize", "snapshot"]
    canceled = {
        call.func.value.attr
        for call in calls
        if isinstance(call.func, ast.Attribute)
        and call.func.attr == "cancel"
        and isinstance(call.func.value, ast.Attribute)
    }
    assert {"normalize_retry_timer", "capture_retry_timer"} <= canceled


def test_raw_capture_provenance_wakes_peer_executor(bridge_module, monkeypatch):
    from autonomy.tests.test_capture_providers import raw_metadata

    bridge = event_bridge(bridge_module, monkeypatch)
    bridge.core = NS(capture_provider=NS(spec=NS(name="simulation")))
    bridge.raw_capture_source_reset = False
    bridge.raw_capture_source = None
    bridge.raw_capture_metadata, bridge.raw_capture_collisions = {}, {}
    bridge.raw_capture_provenance(NS(data=raw_metadata()))
    assert bridge.raw_capture_metadata[123].provider == "simulation"
    assert bridge.capture_wakes == [True]


def test_normalized_cloud_wakes_peer_executor(bridge_module, monkeypatch):
    import numpy as np

    bridge = event_bridge(bridge_module, monkeypatch)
    transform = NS(translation=NS(x=0.0, y=0.0, z=0.0), rotation=NS(x=0, y=0, z=0, w=1))
    bridge.tf = NS(lookup_transform=lambda *args: NS(transform=transform))
    bridge.base, bridge.odom_frame = "base", "odom"
    bridge.last_normalized_pose, bridge.last_normalized_at = None, 0.0
    bridge.raw_capture_enabled = False
    bridge.max_range, bridge.peer_mask = 40.0, None
    bridge.capture_calibrations, bridge.normalized_count = {}, 0
    monkeypatch.setattr(
        bridge_module,
        "transform_pose",
        lambda t: NS(position=t.translation, orientation=t.rotation),
    )
    monkeypatch.setattr(bridge_module, "Header", NS)
    monkeypatch.setattr(bridge_module, "Odometry", lambda: NS(pose=NS(pose=None)))
    points = np.array([[1.0, 2.0, 3.0]], dtype=np.float32)
    monkeypatch.setattr(
        bridge_module.point_cloud2, "read_points_numpy", lambda *a, **k: points
    )
    monkeypatch.setattr(
        bridge_module.point_cloud2, "create_cloud_xyz32", lambda h, p: NS(points=p)
    )
    published = []
    bridge.cloud_pub = NS(publish=published.append)
    bridge.odom_pub = NS(publish=lambda msg: None)
    cloud = NS(header=NS(stamp=NS(sec=3, nanosec=0), frame_id="lidar"))
    bridge.raw_cloud(cloud)
    assert bridge.normalized_count == 1
    np.testing.assert_array_equal(published[0].points, points)
    assert bridge.capture_wakes == [True]


def test_status_reports_each_counter_under_one_key():
    """Every `status.json` field carries a distinct value. `solutions` is the
    adopted-correction count (docs/operations/known-issues.md); it was once
    repeated as `corrections_applied`.
    """
    import ast

    status = next(
        node.value
        for node in ast.walk(ast.parse(BRIDGE_SOURCE.read_text()))
        if isinstance(node, ast.Assign)
        and any(getattr(target, "id", None) == "status" for target in node.targets)
        and isinstance(node.value, ast.Dict)
    )
    keys = [key.value for key in status.keys if key is not None]
    values = [ast.unparse(value) for value in status.values]
    assert "backend_status_counters" in keys
    assert "solutions" in keys and "corrections_applied" not in keys
    assert len(set(values)) == len(values)


@pytest.mark.parametrize("break_kind", ["yaw", "roll", "translation", "anchor"])
def test_inconsistent_solution_keeps_adopted_poses_and_deferred_frame(
    tmp_path, bridge_module, break_kind
):
    import copy
    import math
    import numpy as np

    now = [100.0]
    core = CslamMapper(
        CorrectionAwareMapper(SubmapStore(tmp_path / "maps")),
        "robot_0",
        0,
        str(uuid.uuid4()),
        {0: "robot_0"},
        clock=lambda: now[0],
    )
    for seq in range(3):
        pose = np.eye(4)
        pose[0, 3] = seq
        core.capture(seq, seq + 1, pose, [[1.0, 0.0, 0.0]])
    bridge = NS(
        core=core,
        solution_results_received=0,
        solution_results_accepted=0,
        solution_results_unchanged=0,
        solution_results_deferred=0,
        solution_count=0,
    )

    def message(clock, shift):
        msg = result(core.mission_id, clock, shift)
        msg.estimates = [value(0, seq, seq + shift) for seq in range(3)]
        return msg

    optimized = bridge_module.Bridge.optimized
    optimized(bridge, message(1, 0.0))
    now[0] += 3.0
    optimized(bridge, message(2, 0.06))
    assert core.deferred_solution is not None
    poses = copy.deepcopy(core.poses)
    frame = core.frame_history.copy()
    submaps = core.mapper.store.active_submaps()
    order, revision = core.solution_order, core.revision
    deferred = core.deferred_solution

    broken = message(3, 0.0)
    if break_kind in ("yaw", "roll"):
        q = broken.estimates[2].pose.orientation
        setattr(q, "z" if break_kind == "yaw" else "x", math.sqrt(0.5))
        q.w = math.sqrt(0.5)
    elif break_kind == "anchor":
        # The effective own-keyframe 0 comes from the separate anchor array.
        broken.anchor_estimates[0].pose.position.x = -2.0
    else:
        broken.estimates[2].pose.position.x += 2.0
    optimized(bridge, broken)

    assert core.poses == poses
    assert core.frame_history == frame
    assert core.mapper.store.active_submaps() == submaps
    assert core.solution_order == order and core.revision == revision
    assert core.solver_order == (2, 0)
    assert core.deferred_solution == deferred
    assert core.solution_results_rejected_inconsistent == 1
    assert counters(bridge) == (3, 2, 0, 1, 1)

    # Rejection neither adopts a deferred result nor stops the next good one.
    now[0] += 10.0
    optimized(bridge, message(4, 0.06))
    assert core.solution_order == (4, 0)
    assert core.deferred_solution is None
    assert core.solution_results_rejected_inconsistent == 1


def test_solution_allows_a_rigid_component_frame_change(tmp_path):
    import math
    import numpy as np

    core = CslamMapper(
        CorrectionAwareMapper(SubmapStore(tmp_path / "maps")),
        "robot_0",
        0,
        str(uuid.uuid4()),
        {0: "robot_0"},
    )
    for seq in range(3):
        pose = np.eye(4)
        pose[0, 3] = seq
        core.capture(seq, seq + 1, pose, [[1.0, 0.0, 0.0]])
    msg = result(core.mission_id, 1, 20.0)
    msg.estimates = [value(0, seq, 20.0) for seq in range(3)]
    for seq, estimate in enumerate(msg.estimates):
        estimate.pose.position.y = 30.0 + seq
        estimate.pose.orientation.z = math.sqrt(0.5)
        estimate.pose.orientation.w = math.sqrt(0.5)
    msg.anchor_estimates = [msg.estimates[0]]
    assert core.solution(msg)
    assert core.solution_results_rejected_inconsistent == 0


@pytest.mark.parametrize(
    "translation,yaw_degrees,admitted",
    [(0.99, 0.0, True), (1.01, 0.0, False), (0.0, 9.9, True), (0.0, 10.1, False)],
)
def test_first_solution_obeys_relative_odometry_bounds(
    tmp_path, translation, yaw_degrees, admitted
):
    import math
    import numpy as np

    core = CslamMapper(
        CorrectionAwareMapper(SubmapStore(tmp_path / "maps")),
        "robot_0",
        0,
        str(uuid.uuid4()),
        {0: "robot_0"},
    )
    for seq in range(3):
        pose = np.eye(4)
        pose[0, 3] = seq
        core.capture(seq, seq + 1, pose, [[1.0, 0.0, 0.0]])
    msg = result(core.mission_id, 1, 0.0)
    second = value(0, 1, 1.0 + translation)
    second.pose.orientation.z = math.sin(math.radians(yaw_degrees) / 2)
    second.pose.orientation.w = math.cos(math.radians(yaw_degrees) / 2)
    # Keyframe 2 is newer than the report and is extrapolated from its latest
    # correction; it must not make an otherwise consistent result fail.
    msg.estimates.append(second)
    assert core.solution(msg) is admitted
    assert core.solution_results_rejected_inconsistent == (0 if admitted else 1)


def test_epoch_retirement_does_not_count_an_inconsistent_report_as_accepted(
    tmp_path, bridge_module
):
    import numpy as np
    from autonomy.map_epochs import claim_map_epoch, read_peer_epochs

    mission = str(uuid.uuid4())
    claim_map_epoch(tmp_path, mission, "robot_0")
    core = CslamMapper(
        CorrectionAwareMapper(SubmapStore(tmp_path / "maps")),
        "robot_0",
        0,
        mission,
        {0: "robot_0", 1: "robot_1"},
    )
    for seq in range(2):
        pose = np.eye(4)
        pose[0, 3] = seq
        core.capture(seq, seq + 1, pose, [[1.0, 0.0, 0.0]])
    bridge = NS(
        core=core,
        root=tmp_path / mission / "robot_0",
        solution_results_received=0,
        solution_results_accepted=0,
        solution_results_unchanged=0,
        solution_results_deferred=0,
        solution_count=0,
    )
    bridge._persist_peer_epochs = lambda: bridge_module.Bridge._persist_peer_epochs(
        bridge
    )
    optimized = bridge_module.Bridge.optimized
    msg = result(mission, 1, 0.0)
    msg.robot_map_epochs = [0, 0]
    msg.participant_robot_ids = [0, 1]
    msg.estimates.append(value(0, 1, 1.0))
    optimized(bridge, msg)
    assert core.solution_participants == {0, 1}
    assert core.solver_order == (1, 0)
    assert counters(bridge) == (1, 1, 0, 0, 1)

    # A peer restart retires the merged frame, resetting solver_order before
    # the new report is rejected. That reset is not acceptance of the report.
    msg.robot_map_epochs = [0, 1]
    msg.solution_clock = 2
    msg.estimates[1].pose.position.x = 3.0
    optimized(bridge, msg)
    assert core.solver_order == (0, -1)
    assert core.solution_participants == {0}
    assert core.poses == core.local_poses
    assert core.solution_results_rejected_inconsistent == 1
    assert read_peer_epochs(bridge.root)["robot_map_epochs"] == {
        "robot_0": 0,
        "robot_1": 1,
    }
    assert counters(bridge) == (2, 1, 0, 0, 1)

    msg.solution_clock = 3
    msg.estimates[1].pose.position.x = 1.0
    optimized(bridge, msg)
    assert counters(bridge) == (3, 2, 0, 0, 2)
    assert core.solution_results_rejected_inconsistent == 1


def test_worker_budget_error_reaches_robot_state_on_cached_authority(
    bridge_module, tmp_path, monkeypatch
):
    from autonomy.map_epochs import robot_run_id
    from autonomy.tests.test_mapping_worker import (
        MISSION,
        MolaWorker,
        fake_runtime,
        manifest,
        write_snapshot,
    )
    from adapters.navigation_display import live_state
    from swarmdeck_server.fleet.registry import Registry

    monkeypatch.setenv("SWARMDECK_MOLA_PLANNER_MAPS", "false")
    peer = tmp_path / MISSION / "robot_0"
    write_snapshot(peer, "a" * 64, [manifest("component:a", 1)])
    (tmp_path / "over-budget").touch()
    worker = MolaWorker(
        tmp_path,
        mission_id=MISSION,
        importer=fake_runtime(tmp_path, "budget"),
        retry_s=0,
    )
    run_id = robot_run_id(MISSION, "robot_0", 0)
    authority = _authority(MISSION, run_id, 0, 1)
    authority["peer_slam"] = dict(
        robot_id="robot_0",
        mission_id=MISSION,
        robot_map_epoch=0,
        run_id=run_id,
        keyframes=1400,
        verified=0,
        rejected=0,
        by_peer={},
    )
    messages = []

    class Published(Exception):
        pass

    def publish(message, **kwargs):
        messages.append(message)
        raise Published  # Stop before unrelated local status counters.

    bridge = NS(
        _shared_lock=threading.Lock(),
        last_sensor_at=None,
        normalized_count=0,
        capture_tf_lookup_misses=0,
        core=NS(revision=0, mission_id=MISSION, map_epoch=0, run_id=run_id),
        robot="robot_0",
        root=peer,
        source_reset_stamp=lambda: None,
        authority_cache=authority,
        authority_fresh_at=time.monotonic(),
        authority_gap_ticks=0,
        _authority_heartbeat=NS(update=publish),
        depth_capture=NS(_publish_revision=lambda: None),
    )
    monkeypatch.setenv("SWARMDECK_MISSION_ID", MISSION)
    registry = Registry()
    robot = registry.hello({"robot_id": "robot_0"}, None)
    try:
        for failing in (True, False):
            if not failing:
                (tmp_path / "over-budget").unlink()
            errors = worker.run_once()
            with pytest.raises(Published):
                bridge_module.Bridge._snapshot(bridge)
            error = messages[-1]["peer_slam"]["product_error"]
            assert error == (errors[peer] if failing else "")
            adapter = NS(
                id="robot_0",
                navigation_frame="robot_0/odom",
                state=lambda: {"robot_id": "robot_0", "pose": {}},
                _mapping_authority=NS(
                    current=lambda: messages[-1], clock=lambda: 1.0, received_at=1.0
                ),
            )
            registry.update_state(live_state(adapter))
            assert robot.to_state()["peer_slam"]["product_error"] == error
        assert "product_error" not in authority["peer_slam"]
    finally:
        worker.close()


@pytest.mark.parametrize("error", [False, 12, "x" * 2001, {}, []])
def test_peer_slam_rejects_invalid_product_error(error):
    from autonomy.slam_status import peer_status
    from autonomy.map_epochs import robot_run_id

    mission = str(uuid.uuid4())
    status = dict(
        robot_id="robot_0",
        mission_id=mission,
        robot_map_epoch=0,
        run_id=robot_run_id(mission, "robot_0", 0),
        keyframes=0,
        verified=0,
        rejected=0,
        by_peer={},
        product_error=error,
    )
    with pytest.raises(ValueError, match="product error"):
        peer_status(status, "robot_0", mission)


def test_planning_product_and_authority_cadences_fit_freshness_budget(bridge_module):
    assert bridge_module.PRODUCT_SNAPSHOT_PERIOD_S == 0.25
    assert bridge_module.AUTHORITY_HEARTBEAT_PERIOD_S == 0.25


@pytest.mark.parametrize("enabled,relative", [("true", "planning"), ("false", ".")])
def test_planning_product_root_configuration(
    bridge_module, monkeypatch, tmp_path, enabled, relative
):
    monkeypatch.delenv("SWARMDECK_PLANNING_PRODUCT_ROOT", raising=False)
    monkeypatch.setenv("SWARMDECK_MOLA_PLANNER_MAPS", enabled)
    assert bridge_module.planning_product_root(tmp_path) == tmp_path / relative
    monkeypatch.setenv("SWARMDECK_PLANNING_PRODUCT_ROOT", "custom")
    assert bridge_module.planning_product_root(tmp_path) == tmp_path / "custom"


def test_rejection_counter_snapshots_are_local_epoch_fenced_and_optional(bridge_module):
    core = NS(mission_id="mission", map_epoch=2, robot_index=1)
    bridge = NS(core=core, closure_rejection_counts=None)
    status = lambda: bridge_module.closure_rejection_status(
        core, bridge.closure_rejection_counts
    )
    assert status() is None
    payload = dict(
        mission_id="mission",
        map_epoch=2,
        robot_id=1,
        counters={"registration": 105, "translation": 7, "rotation": 2},
    )
    receive = lambda value: bridge_module.Bridge.closure_rejections(
        bridge, NS(data=json.dumps(value))
    )
    receive(payload)
    assert status() == payload["counters"]
    for changes in (
        {"mission_id": "other"},
        {"map_epoch": 1},
        {"robot_id": 2},
        {"counters": {"translation": -1}},
        {"counters": {"rotation": True}},
    ):
        receive({**payload, **changes})
        assert status() == payload["counters"]
    core.map_epoch = 3
    assert status() is None
    receive({**payload, "map_epoch": 3, "counters": {"registration": 0}})
    assert status() == {"registration": 0}


def test_solution_diagnostics_persist_received_closures_and_weights(
    tmp_path, bridge_module
):
    from autonomy.cslam_diagnostics import persist_solution_diagnostics

    msg = result("mission", 27, 0.0)
    msg.closure_diagnostics_json = json.dumps(
        {
            "closures": [{"from": [0, 152], "to": [3, 144], "weight": 0.0}],
            "gate_decisions": [{"decision": "refused", "rotation_error_rad": 0.3}],
        }
    )
    path = persist_solution_diagnostics(tmp_path, "run", msg)
    saved = json.loads(path.read_text())
    assert saved["solution_clock"] == 27
    assert saved["mission_id"] == "mission"
    assert saved["diagnostics"] == json.loads(msg.closure_diagnostics_json)
    assert path.parent == tmp_path / "solution_diagnostics" / "run"
    # Periodic cached solutions have distinct clocks and remain inspectable.
    msg.solution_clock = 28
    assert persist_solution_diagnostics(tmp_path, "run", msg) != path


def test_solution_diagnostics_preserve_restarted_optimizer_epoch(tmp_path):
    from autonomy.cslam_diagnostics import persist_solution_diagnostics

    msg = result("mission", 1, 0.0)
    msg.closure_diagnostics_json = '{"closures":[]}'
    first = persist_solution_diagnostics(tmp_path, "run", msg)
    msg.map_epoch = 1
    msg.robot_map_epochs = [1]
    second = persist_solution_diagnostics(tmp_path, "run", msg)
    assert first != second
    assert json.loads(first.read_text())["robot_map_epochs"] == [0]


def test_solution_diagnostics_skip_unchanged_payload_but_keep_epoch_changes(tmp_path):
    from autonomy.cslam_diagnostics import persist_solution_diagnostics

    last_written = {}
    msg = result("mission", 1, 0.0)
    msg.closure_diagnostics_json = '{"closures":[]}'
    first = persist_solution_diagnostics(
        tmp_path, "run", msg, last_written=last_written
    )
    msg.solution_clock = 2
    assert (
        persist_solution_diagnostics(tmp_path, "run", msg, last_written=last_written)
        is None
    )
    assert list(first.parent.iterdir()) == [first]
    msg.map_epoch = 1
    msg.robot_map_epochs = [1]
    assert (
        persist_solution_diagnostics(tmp_path, "run", msg, last_written=last_written)
        != first
    )
    msg.closure_diagnostics_json = '{"closures":[{"weight":1}]}'
    msg.solution_clock = 3
    assert persist_solution_diagnostics(tmp_path, "run", msg, last_written=last_written)


def test_backend_failure_status_is_epoch_fenced(bridge_module):
    core = NS(mission_id="mission", map_epoch=2, robot_index=1)
    bridge = NS(core=core, backend_status_counts=None)
    payload = dict(
        mission_id="mission",
        map_epoch=2,
        robot_id=1,
        counters={"pre_solve_failures": 3, "missing_keyframe0_skips": 1},
    )
    bridge_module.Bridge.backend_status(bridge, NS(data=json.dumps(payload)))
    assert (
        bridge_module.backend_counter_status(core, bridge.backend_status_counts)
        == payload["counters"]
    )
    for invalid in (
        {"map_epoch": 1},
        {"robot_id": 0},
        {"mission_id": "other"},
        {"counters": {"pre_solve_failures": -1}},
        {"counters": {"pre_solve_failures": True}},
    ):
        bridge_module.Bridge.backend_status(
            bridge, NS(data=json.dumps({**payload, **invalid}))
        )
        assert bridge.backend_status_counts == payload
    core.map_epoch = 3
    assert (
        bridge_module.backend_counter_status(core, bridge.backend_status_counts) is None
    )


def test_solution_diagnostics_nonfinite_values_become_null(tmp_path):
    from autonomy.cslam_diagnostics import persist_solution_diagnostics

    msg = result("mission", 1, 0.0)
    msg.closure_diagnostics_json = '{"pre_solve_ms":NaN,"closures":[{"weight":Infinity}],"values":[-Infinity,1e999]}'
    path = persist_solution_diagnostics(tmp_path, "run", msg)
    assert json.loads(path.read_text())["diagnostics"] == {
        "pre_solve_ms": None,
        "closures": [{"weight": None}],
        "values": [None, None],
    }


@pytest.mark.parametrize("separate", [False, True])
def test_depth_camera_info_does_not_replace_color_calibration(bridge_module, separate):
    rgb_info, depth_info, image = object(), object(), object()
    received = []
    bridge = NS(
        _shared_lock=threading.RLock(),
        color_info=None,
        depth_info=None,
        separate_depth_info=separate,
        depth_images={},
        depth_images_received=0,
        color_frames_rejected=0,
        _remember_color_frame=lambda *args: True,
        depth_capture=NS(submit=lambda message, info: received.append((message, info))),
    )
    bridge_module.Bridge._color_info(bridge, rgb_info)
    bridge_module.Bridge._depth_camera_info(bridge, depth_info)
    bridge_module.Bridge._depth_image(bridge, image)
    assert bridge.color_info is rgb_info
    assert received == []  # depth submission belongs to the keyframe executor


def test_depth_failed_capability_refresh_does_not_reuse_old_permission(
    tmp_path, bridge_module, monkeypatch
):
    from swarmdeck_peer import depth_capture_ros
    from autonomy.map_epochs import robot_run_id

    mission = str(uuid.uuid4())
    run = robot_run_id(mission, "robot_0", 0)
    (tmp_path / "mola").mkdir()
    (tmp_path / "mola/worker.json").write_text(
        json.dumps(dict(version=1, error="", run_id=run, depth_observation_contract=1))
    )
    monkeypatch.setattr(bridge_module, "planning_product_root", lambda root: root)
    monkeypatch.setattr(depth_capture_ros.time, "monotonic", lambda: 100.0)

    def old_server(*args, **kwargs):
        raise OSError("old or unavailable server")

    monkeypatch.setattr(depth_capture_ros, "urlopen", old_server)
    capture = depth_capture_ros.BridgeDepthCapture.__new__(
        depth_capture_ros.BridgeDepthCapture
    )
    capture.bridge = NS(
        root=tmp_path,
        core=NS(
            mission_id=mission,
            run_id=run,
            robot_names={0: "robot_0"},
            robot_map_epochs={0: 0},
        ),
    )
    capture.server_url = "http://not-contacted.invalid"
    capture.checked_server_at = 0.0
    capture.server_contract = 1
    capture.server_capabilities = {
        "depth_observation_contract": 1,
        "peers": {"robot_0": {"run_id": run, "contract": 1}},
    }
    for _ in range(2):
        with pytest.raises(ValueError, match="contract not confirmed"):
            capture._process(None)
    assert not capture.capable


@pytest.fixture
def live_depth(tmp_path, bridge_module, monkeypatch):
    import numpy as np
    from swarmdeck_peer import depth_capture_ros as module

    monkeypatch.setitem(sys.modules, "tf2_msgs.msg", NS(TFMessage=object))
    monkeypatch.setattr(module, "Time", lambda **kw: NS(**kw))
    monkeypatch.setattr(
        bridge_module,
        "transform_pose",
        lambda t: NS(position=t.translation, orientation=t.rotation),
    )
    submitted = []
    monkeypatch.setattr(
        module,
        "DepthWorker",
        lambda process, hz: NS(
            submit=lambda item: submitted.append(item),
            close=lambda: None,
            counters={},
            status=lambda: {},
        ),
    )
    core = CslamMapper(
        CorrectionAwareMapper(SubmapStore(tmp_path / "geometry")),
        "robot_0",
        0,
        str(uuid.uuid4()),
        {0: "robot_0"},
    )
    core.capture(0, 1_000_000_000, IDENTITY_SE3, [[3, 0, 0]])

    def tf(target, source, stamp):
        return NS(
            header=NS(
                stamp=NS(
                    sec=stamp.nanoseconds // 10**9, nanosec=stamp.nanoseconds % 10**9
                )
            ),
            transform=NS(
                translation=NS(x=0.0, y=0.0, z=0.0),
                rotation=NS(x=0.0, y=0.0, z=0.0, w=1.0),
            ),
        )

    b = NS(
        robot="robot_0",
        root=tmp_path,
        core=core,
        base="base",
        odom_frame="odom",
        tf=NS(lookup_transform=tf),
        color_frame_convention="optical",
        peer_mask=None,
        sensor_node=NS(create_subscription=lambda *args: None),
        create_guard_condition=lambda callback: NS(trigger=lambda: None),
        depth_images={},
        _shared_lock=threading.RLock(),
        depth_info=None,
        color_info=None,
        separate_depth_info=False,
    )
    p = dict(
        peer_platforms='{"robot_0":"bunker"}',
        depth_platform="unknown",
        depth_enabled=True,
        depth_topic="depth",
        depth_info_topic="info",
        color_info_topic="",
        server_url="",
        depth_stride=1,
        depth_min_m=0.15,
        depth_range_m=3.5,
        depth_max_pose_age_s=0.1,
        depth_hz=2.0,
    )
    capture = module.BridgeDepthCapture(b, p)
    monkeypatch.setattr(bridge_module, "planning_product_root", lambda root: root)
    (tmp_path / "mola").mkdir()
    (tmp_path / "mola/worker.json").write_text(
        json.dumps(
            dict(version=1, error="", run_id=core.run_id, depth_observation_contract=1)
        )
    )
    monkeypatch.setattr(module, "read_map_epoch", lambda root: {"run_id": core.run_id})
    image = NS(
        header=NS(stamp=NS(sec=1, nanosec=10_000_000), frame_id="camera"),
        width=2,
        height=2,
        encoding="32FC1",
        step=8,
        is_bigendian=False,
        data=np.array([1.0, 0.0, 0.0, 0.0], dtype="<f4").tobytes(),
    )
    info = NS(
        header=NS(frame_id="camera"), d=[], width=2, height=2, k=np.eye(3).ravel()
    )
    b.color_info = info
    b.depth_images[1_010_000_000] = image
    yield capture, b, p, image, info, submitted
    capture.close()
    core.mapper.store.close()


def test_depth_worker_cannot_publish_stray_manifest_and_stamp_is_anchor(live_depth):
    capture, b, _, image, info, submitted = live_depth
    capture.set_anchor(b.core.key(0), IDENTITY_SE3, 1_000_000_000)
    for stamp in (1_000_000_000, 1_020_000_000):
        capture.record_odometry_stamp(stamp)
    capture._process(submitted.pop())
    # Snapshot timer runs while the prepared worker result waits for executor.
    snapshot = b.core.mapper.snapshot_dict()
    assert len(snapshot["manifests"]) == 1
    assert len(snapshot["manifests"][0]["submaps"]) == 1
    capture._publish_revision()
    snapshot = b.core.mapper.snapshot_dict()
    assert len(snapshot["manifests"]) == 1
    assert len(snapshot["manifests"][0]["submaps"]) == 2
    stored = b.core.mapper.store.get_capture(b.core.key(0), source="depth")["capture"]
    assert stored["capture_end_ns"] == 1_000_000_000
    assert stored["depth_timestamp_ns"] == 1_010_000_000


def test_depth_selects_nearest_cached_frame_and_drops_moved_anchor(live_depth):
    capture, b, _, image, info, submitted = live_depth
    b.depth_images[1_090_000_000] = NS(header=NS(stamp=NS(sec=1, nanosec=90_000_000)))
    capture.set_anchor(b.core.key(0), IDENTITY_SE3, 1_000_000_000)
    assert submitted[0][0] is image
    for stamp in (1_000_000_000, 1_020_000_000):
        capture.record_odometry_stamp(stamp)
    capture._process(submitted.pop())
    b.core.capture(1, 2_000_000_000, IDENTITY_SE3, [[3, 0, 0]])
    capture.set_anchor(b.core.key(1), IDENTITY_SE3, 2_000_000_000)
    assert submitted == []  # every cached image is too old
    capture._publish_revision()
    assert all(not s.submap_id.source for s in b.core.mapper.store.active_submaps())
    assert capture.status()["dropped_anchor"] == 1


def test_depth_live_tf_interpolation_does_not_hide_odometry_gap(live_depth):
    capture, b, _, _, _, submitted = live_depth
    capture.set_anchor(b.core.key(0), IDENTITY_SE3, 1_000_000_000)
    # Fake tf2 above interpolates and returns requested stamp even across a gap.
    capture.record_odometry_stamp(500_000_000)
    capture.record_odometry_stamp(1_500_000_000)
    with pytest.raises(ValueError, match="odometry gap"):
        capture._process(submitted.pop())
    assert len(b.core.mapper.store.active_submaps()) == 1


def test_depth_neighbour_endpoint_is_removed_before_persistence(live_depth):
    import numpy as np
    from autonomy.peer_mask import PeerBodyMask, peer_body

    capture, b, _, _, _, submitted = live_depth
    b.peer_mask = PeerBodyMask(
        "robot_0",
        {"robot_0": peer_body("bunker"), "robot_1": peer_body("bunker")},
        50_000_000,
        0.15,
    )
    b.peer_mask.add_pose("robot_0", 1_010_000_000, np.eye(4))
    peer = np.eye(4)
    peer[2, 3] = 1.0
    b.peer_mask.add_pose("robot_1", 1_010_000_000, peer)
    capture.set_anchor(b.core.key(0), IDENTITY_SE3, 1_000_000_000)
    for stamp in (1_000_000_000, 1_020_000_000):
        capture.record_odometry_stamp(stamp)
    capture._process(submitted.pop())
    capture._publish_revision()
    assert len(b.core.mapper.store.active_submaps()) == 1


def test_depth_bridge_drone_platform_wins_and_disabled_config_is_ignored(live_depth):
    from swarmdeck_peer.depth_capture_ros import BridgeDepthCapture

    _, b, p, *_ = live_depth
    capture = BridgeDepthCapture(
        b,
        {
            **p,
            "peer_platforms": '{"robot_0":"drone"}',
            "depth_platform": "bunker",
            "depth_stride": "bad",
        },
    )
    assert not capture.enabled and capture.worker is None
    capture.close()


def test_depth_raw_tf_samples_reject_gaps_and_ignore_other_edges(live_depth):
    capture, b, *_ = live_depth

    def transform(parent, child, stamp):
        return NS(
            header=NS(frame_id=parent, stamp=NS(sec=0, nanosec=stamp)),
            child_frame_id=child,
        )

    capture._tf_samples(
        NS(
            transforms=[
                transform("odom", "base", 100),
                transform("odom", "base", 200_000_100),
                transform("map", "camera", 100_000_100),
            ]
        )
    )
    with pytest.raises(ValueError, match="odometry gap"):
        capture._check_odometry(100_000_100)
    capture._tf_samples(NS(transforms=[transform("odom", "base", 100_000_100)]))
    capture._check_odometry(50_000_100)


def test_depth_missing_peer_pose_fails_closed(live_depth):
    capture, b, _, _, _, submitted = live_depth
    b.peer_mask = NS(can_place_peers=lambda stamp: False)
    capture.set_anchor(b.core.key(0), IDENTITY_SE3, 1_000_000_000)
    capture.record_odometry_stamp(1_010_000_000)
    with pytest.raises(ValueError, match="peers cannot be placed"):
        capture._process(submitted.pop())
    assert len(b.core.mapper.store.active_submaps()) == 1


def test_depth_coalesces_into_next_keyframe_revision_without_waiting(live_depth):
    capture, b, _, _, _, submitted = live_depth
    capture.set_anchor(b.core.key(0), IDENTITY_SE3, 1_000_000_000)
    capture.record_odometry_stamp(1_010_000_000)
    capture._process(submitted.pop())
    revision = b.core.revision
    assert capture.capture_keyframe(1, 2_000_000_000, IDENTITY_SE3, [[3, 0, 0]])
    assert b.core.revision == revision + 1
    snapshot = b.core.mapper.snapshot_dict()
    assert len(snapshot["manifests"]) == 1
    assert len(snapshot["manifests"][0]["submaps"]) == 3
    assert capture.status()["coalesced"] == 1
    capture._publish_revision()
    assert b.core.revision == revision + 1


def test_depth_pending_slot_replaces_and_counts_older_preparation(live_depth):
    capture, b, _, _, _, submitted = live_depth
    capture.set_anchor(b.core.key(0), IDENTITY_SE3, 1_000_000_000)
    capture.record_odometry_stamp(1_010_000_000)
    item = submitted.pop()
    capture._process(item)
    first = capture.pending
    capture._process(item)
    assert capture.pending is not first
    assert capture.status()["replaced_pending"] == 1
    capture._publish_revision()
    assert capture.status()["stationary_flushes"] == 1
    assert capture.status()["published"] == 1


def test_depth_peer_mask_uses_image_time_base_not_keyframe_base(live_depth):
    import numpy as np

    capture, b, _, _, _, submitted = live_depth
    calls = []
    original = b.tf.lookup_transform

    def lookup(target, source, stamp):
        calls.append((target, source, stamp.nanoseconds))
        value = original(target, source, stamp)
        value.transform.translation.x = 2.0  # base and camera moved in odom
        return value

    b.tf.lookup_transform = lookup
    masked = []

    def mask(points, stamp):
        masked.append(points.copy())
        assert stamp == 1_010_000_000
        return np.empty((0, 3))

    b.peer_mask = NS(can_place_peers=lambda stamp: True, apply=mask)
    capture.set_anchor(b.core.key(0), IDENTITY_SE3, 1_000_000_000)
    capture.record_odometry_stamp(1_010_000_000)
    capture._process(submitted.pop())
    np.testing.assert_allclose(masked[0], [[0.0, 0.0, 1.0]])
    assert calls == [("odom", "camera", 1_010_000_000), ("odom", "base", 1_010_000_000)]
    assert len(b.core.mapper.store.active_submaps()) == 1


def test_peer_cslam_topics_keep_legacy_names_without_the_mesh(bridge_module):
    assert bridge_module.peer_cslam_topics(1, 3, False) == {
        "optimized_estimates": ["cslam/optimized_estimates"],
        "heartbeat": [
            "/r0/cslam/heartbeat",
            "/r1/cslam/heartbeat",
            "/r2/cslam/heartbeat",
        ],
        "inter_robot_loop_closure": ["/cslam/inter_robot_loop_closure"],
    }


def test_peer_cslam_topics_hear_each_source_through_the_mesh(bridge_module):
    rx = "/swarmdeck/mesh/rx/robot_1"
    assert bridge_module.peer_cslam_topics(1, 3, True) == {
        "optimized_estimates": [
            f"{rx}/robot_{source}/r1_cslam_optimized_estimates" for source in range(3)
        ],
        "heartbeat": [
            f"{rx}/robot_{peer}/r{peer}_cslam_heartbeat" for peer in range(3)
        ],
        "inter_robot_loop_closure": [
            f"{rx}/robot_{source}/cslam_inter_robot_loop_closure" for source in range(3)
        ],
    }


@pytest.mark.parametrize("order,origin", [((7, 3), 1), ((7, 9), 1), ((0, 0), None)])
def test_graph_pose_snapshot_carries_explicit_full_solution_identity(
    tmp_path, bridge_module, order, origin
):
    core = CslamMapper(
        CorrectionAwareMapper(SubmapStore(tmp_path / "maps")),
        "robot_0",
        0,
        str(uuid.uuid4()),
        {0: "robot_0"},
    )
    core.capture(0, 1, IDENTITY_SE3, [[1.0, 0.0, 0.0]])
    core.solution_order = order
    core.solution_origin = origin
    documents = []

    class Captured(Exception):
        pass

    def capture(temporary, destination):
        documents.append(json.loads(temporary.read_text()))
        temporary.unlink()
        raise Captured

    bridge = NS(
        core=core,
        depth_capture=NS(_publish_revision=lambda: None),
        _shared_lock=threading.Lock(),
        last_sensor_at=None,
        normalized_count=0,
        capture_tf_lookup_misses=0,
        graph_solution_revision=-1,
        graph_solution_file=tmp_path / "graph_solution.json",
        _replace_if_current=capture,
    )
    with pytest.raises(Captured):
        bridge_module.Bridge._snapshot(bridge)
    document = documents[0]
    assert document["solution"]
    if origin is None:
        assert "solution_order" not in document
        assert "solution_origin" not in document
    else:
        assert document["solution_order"] == list(order)
        assert document["solution_origin"] == origin


def test_fresh_authority_wakes_sender_before_next_heartbeat(bridge_module):
    """The map file can turn over again before a periodic send; send updates
    promptly on the existing sender thread, without blocking the producer.
    """
    delivered = threading.Event()
    sent = []
    producer_thread = threading.get_ident()

    def send(message):
        sent.append((message, threading.get_ident()))
        delivered.set()

    publisher = bridge_module.AuthorityHeartbeatPublisher(
        send, period_s=2.0, log=lambda message: None
    )
    closed = threading.Event()
    worker = threading.Thread(target=publisher.run, args=(closed,), daemon=True)
    worker.start()
    try:
        publisher.update("first-product")
        assert delivered.wait(
            timeout=0.5
        ), "fresh product waited for periodic heartbeat"
        delivered.clear()
        publisher.update("next-product")
        assert delivered.wait(timeout=0.5), "successor waited for periodic heartbeat"
        assert [message for message, _ in sent] == ["first-product", "next-product"]
        assert all(sender != producer_thread for _, sender in sent)
    finally:
        closed.set()
        publisher.invalidate()
        worker.join(timeout=3)
    assert not worker.is_alive()
