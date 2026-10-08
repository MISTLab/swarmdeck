"""C6a selector wire on the continuity rig's real drone bridge."""

from concurrent.futures import Future
import json
import sys
from types import SimpleNamespace as NS
from unittest.mock import Mock
import uuid

import pytest

from adapters.exploration import MggExploration
from adapters.test.test_drone_continuity import (
    continuity_rig,
    drone_module,  # noqa: F401
    mgg_path,
    step,
)


class Trigger:
    class Request:
        pass


class PciIdentifiedTrigger:
    class Request:
        def __init__(self):
            self.session_id = ""
            self.request_id = ""
            self.continuation = False


class IdentifiedPath:
    pass


class LocalPlannerStatus:
    pass


@pytest.fixture
def selector_rig(drone_module, sim_module, monkeypatch):
    rig = continuity_rig(drone_module, sim_module, monkeypatch)
    monkeypatch.setitem(sys.modules, "std_srvs.srv", NS(Trigger=Trigger))
    monkeypatch.setitem(
        sys.modules, "mgg_msgs.srv", NS(PciIdentifiedTrigger=PciIdentifiedTrigger)
    )
    monkeypatch.setitem(
        sys.modules,
        "mgg_msgs.msg",
        NS(IdentifiedPath=IdentifiedPath, LocalPlannerStatus=LocalPlannerStatus),
    )
    clients, types, subscriptions = {}, {}, {}

    def client(kind, name):
        key = name.rsplit("/", 1)[-1]
        types[key] = kind.__name__
        result = clients[key] = Mock()
        result.service_is_ready.return_value = True

        def send(request):
            assert isinstance(request, kind.Request)
            future = Future()
            if "replan" not in key:
                future.set_result(NS(success=True, message=""))
            return future

        result.call_async.side_effect = send
        return result

    def subscribe(kind, name, callback, qos):
        subscriptions[name.rsplit("/", 1)[-1]] = (kind, callback)
        return Mock()

    rig.bridge.node.create_client.side_effect = client
    rig.bridge.node.create_subscription.side_effect = subscribe
    rig.bridge.node.get_clock().now().nanoseconds = 1_000_000_000
    rig.clients, rig.types, rig.subscriptions = clients, types, subscriptions

    def make(architecture="v2", robot_type="drone"):
        rig.bridge.cfg = {"exploration_architecture": architecture}
        rig.bridge.robot_type = robot_type
        explorer = MggExploration(rig.bridge, {})
        rig.bridge.exploration = explorer
        return explorer

    rig.make = make
    return rig


def identified_path(explorer, request_id, *, session_id=None, stamp=2):
    path = mgg_path(stamp, 1.0, 5.0)
    path.session_id = explorer.session_id if session_id is None else session_id
    path.request_id = request_id
    path.goal_id = 1
    path.continuation = False
    return path


def test_selector_old_session_is_dropped(selector_rig):
    rig = selector_rig
    explorer = rig.make()
    explorer.start()
    old = rig.clients["pci_trigger_identified"].call_async.call_args.args[0]
    assert uuid.UUID(hex=explorer.session_id).version == 4
    explorer.stop()
    explorer.start()  # New exploration objective, even at the same ROS time.
    new = rig.clients["pci_trigger_identified"].call_async.call_args.args[0]
    assert new.session_id != old.session_id
    assert new.request_id == old.request_id
    ended = explorer.ended
    explorer.on_identified_path(
        identified_path(explorer, old.request_id, session_id=old.session_id)
    )
    explorer.on_status(
        NS(
            data=json.dumps(
                {
                    "state": "complete",
                    "stamp_ns": 3_000_000_000,
                    "session_id": old.session_id,
                }
            )
        )
    )
    assert rig.goals() == []
    assert explorer.active and explorer.ended == ended
    explorer.on_identified_path(identified_path(explorer, new.request_id))
    assert len(rig.goals()) == 1


def test_selector_unissued_request_dropped(selector_rig):
    explorer = selector_rig.make()
    explorer.start()
    explorer.on_path = Mock()
    explorer.on_identified_path(identified_path(explorer, "999"))
    explorer.on_path.assert_not_called()
    request = selector_rig.clients["pci_trigger_identified"].call_async.call_args.args[
        0
    ]
    path = identified_path(explorer, request.request_id)
    explorer.on_identified_path(path)
    explorer.on_path.assert_called_once_with(path)


def test_selector_lookahead_marks_continuation(selector_rig):
    rig = selector_rig
    explorer = rig.make()
    assert explorer.identified
    assert rig.types["pci_trigger_identified"] == "PciIdentifiedTrigger"
    assert rig.types["pci_replan_identified"] == "PciIdentifiedTrigger"
    assert rig.subscriptions["command_path_identified"] == (
        IdentifiedPath,
        explorer.on_identified_path,
    )
    explorer.start()
    first = rig.clients["pci_trigger_identified"].call_async.call_args.args[0]
    explorer.on_identified_path(identified_path(explorer, first.request_id))
    step(rig, explorer, 2.0)
    step(rig, explorer, 3.4)
    second = rig.clients["pci_replan_identified"].call_async.call_args.args[0]
    assert [first.continuation, second.continuation] == [False, True]
    assert int(second.request_id) == int(first.request_id) + 1
    assert first.session_id == second.session_id == explorer.session_id
    explorer._fence_lookahead()
    assert rig.types["cancel_exploration_planning"] == "Trigger"
    assert explorer.continuity_drain_until is not None
    explorer.stop()
    assert rig.types["pci_stop"] == "Trigger"


@pytest.mark.parametrize(
    "architecture,robot_type",
    [("legacy", "drone"), ("legacy", "ground"), ("v2", "ground")],
)
def test_selector_legacy_wire_unchanged(selector_rig, architecture, robot_type):
    rig = selector_rig
    explorer = rig.make(architecture, robot_type)
    assert not explorer.identified
    assert {
        key: value
        for key, value in rig.types.items()
        if key in ("pci_trigger", "pci_replan")
    } == {"pci_trigger": "Trigger", "pci_replan": "Trigger"}
    assert "command_path" in rig.subscriptions
    assert "command_path_identified" not in rig.subscriptions
    assert rig.subscriptions["command_path"][1] == explorer.on_path
    explorer.start()
    assert isinstance(
        rig.clients["pci_trigger"].call_async.call_args.args[0], Trigger.Request
    )


def test_selector_normal_replan_is_not_continuation(selector_rig):
    explorer = selector_rig.make()
    explorer.start()
    explorer._request_replan(explorer.generation)
    request = selector_rig.clients["pci_replan_identified"].call_async.call_args.args[0]
    assert request.session_id == explorer.session_id
    assert request.continuation is False


def test_selector_current_session_status_is_accepted(selector_rig):
    explorer = selector_rig.make()
    explorer.start()
    explorer.on_status(
        NS(
            data=json.dumps(
                {
                    "state": "complete",
                    "stamp_ns": 3_000_000_000,
                    "session_id": explorer.session_id,
                }
            )
        )
    )
    assert not explorer.active and explorer.status == "complete"


def test_selector_wall_refusal_continuity(selector_rig, monkeypatch):
    """Real refusal/exclusion/adapter wire; MGG is the continuity rig's peer.

    DroneSelectorDriver.WallRefusalExclusionSelectsDifferentGoal covers the
    peer's real onScoutingExclusions -> invalidation -> selection half.
    """
    from adapters.scouting_exclusions import shared_scouting_exclusions
    from adapters.test.test_drone_bridge import l_corner_walls, scouting_route
    from adapters.test.test_drone_continuity import selector_status
    from adapters.test.test_exploration import path

    rig = selector_rig
    explorer = rig.make()
    bridge = rig.bridge
    # Minimal ROS message constructors for the actual exclusion publisher.
    monkeypatch.setitem(
        sys.modules,
        "geometry_msgs.msg",
        NS(
            Pose=lambda: NS(position=NS(x=0.0, y=0.0, z=0.0), orientation=NS(w=1.0)),
            PoseArray=lambda: NS(header=NS(frame_id=""), poses=[]),
        ),
    )
    monkeypatch.setitem(
        sys.modules,
        "rclpy.qos",
        NS(
            QoSProfile=lambda **kw: NS(**kw),
            DurabilityPolicy=NS(TRANSIENT_LOCAL=7),
        ),
    )
    exclusions = shared_scouting_exclusions(bridge)
    exclusions.clock = lambda: rig.clock[0]
    explorer.start()
    rig.fly(6.0, y=0.0)
    bridge.obstacles.add_points(l_corner_walls(), (6.0, 0.0, 1.3))
    first = rig.clients["pci_trigger_identified"].call_async.call_args.args[0]
    message = path(
        frame="robot_4/odom", stamp=2, points=[(6.0, 0.0, 1.3), (10.0, 8.0, 1.3)]
    )
    message.session_id, message.request_id, message.goal_id = (
        explorer.session_id,
        first.request_id,
        1,
    )
    message.continuation = False
    explorer.on_identified_path(message)
    outgoing = bridge._goal_handle
    assert outgoing is not None
    rig.ego(10, "EXEC_TRAJ")
    rig.fly(6.5, speed=0.1, y=1.3)
    assert (
        bridge.follow_path(
            scouting_route((6.5, 1.3, 1.3), (10.0, 8.0, 1.3)),
            expected_generation=bridge._goal_generation,
            continues=outgoing,
        )
        is False
    )
    assert exclusions.live_sites() == ((10.0, 8.0, 1.3, 0.75),)
    published = exclusions.publisher.publish.call_args.args[0]
    assert published.header.frame_id == "robot_4/odom"
    assert [(p.position.x, p.position.y, p.position.z) for p in published.poses] == [
        (10.0, 8.0, 0.75)
    ]
    # MGG's receipt invalidates the commitment (real callback covered in C++).
    explorer.on_selector_status(selector_status(explorer, 5))
    request = rig.clients["pci_replan_identified"].call_async.call_args.args[0]
    assert request.continuation
    replacement = path(
        frame="robot_4/odom", stamp=3, points=[(6.5, 1.3, 1.3), (3.0, 0.0, 1.3)]
    )
    replacement.session_id, replacement.request_id, replacement.goal_id = (
        explorer.session_id,
        request.request_id,
        2,
    )
    replacement.continuation = True
    explorer.on_identified_path(replacement)
    # The service response and path may arrive in either order.
    explorer.lookahead.future.set_result(NS(success=True, message=""))
    assert bridge._goal_handle is not outgoing
    assert rig.goals()[-1][1] == (3.0, 0.0, 1.3)
    assert not rig.cancels() and not rig.held()


def test_fresh_identified_reply_same_tick_as_discarded_lookahead(selector_rig):
    rig = selector_rig
    explorer = rig.make()
    explorer.start()
    first = rig.clients["pci_trigger_identified"].call_async.call_args.args[0]
    explorer.on_identified_path(identified_path(explorer, first.request_id))
    step(rig, explorer, 2.0)
    step(rig, explorer, 3.4)
    late_request = rig.clients["pci_replan_identified"].call_async.call_args.args[0]
    late_future = explorer.pending
    step(rig, explorer, 4.9, speed=0.1, state="WAIT_TARGET")
    assert rig.bridge.nav_status == "succeeded"
    explorer.on_identified_path(
        identified_path(explorer, late_request.request_id, stamp=3)
    )
    assert len(rig.goals()) == 1
    late_future.set_result(NS(success=True, message=""))
    fresh = rig.clients["pci_replan_identified"].call_async.call_args.args[0]
    assert fresh.request_id != late_request.request_id
    path = mgg_path(3, 4.9, 8.9)
    path.session_id, path.request_id = explorer.session_id, fresh.request_id
    path.goal_id, path.continuation = 2, False
    explorer.on_identified_path(path)
    assert [goal for _seq, goal in rig.goals()][-1] == (8.9, 2.0, 1.3)
    assert len(rig.goals()) == 2
    explorer.on_identified_path(path)
    explorer.on_identified_path(
        identified_path(explorer, late_request.request_id, stamp=3)
    )
    assert len(rig.goals()) == 2


@pytest.mark.parametrize("reply_kind", ["older_stamp", "old_request", "untagged"])
def test_same_tick_exception_keeps_stale_and_legacy_fences(selector_rig, reply_kind):
    explorer = selector_rig.make()
    explorer.start()
    first = explorer._request_counter
    explorer.last_path_revision_ns = 3_000_000_000
    explorer._plan_request()  # A newer, explicitly issued request.
    current = str(explorer._request_counter)
    explorer.lookahead = NS()
    explorer._on_lookahead_path = Mock()
    if reply_kind == "untagged":
        explorer.on_path(mgg_path(3, 1.0, 5.0))
    else:
        request = str(first) if reply_kind == "old_request" else current
        stamp = 2 if reply_kind == "older_stamp" else 3
        explorer.on_identified_path(identified_path(explorer, request, stamp=stamp))
    explorer._on_lookahead_path.assert_not_called()


def test_identified_reply_consumed_during_cancel_drain_stays_consumed(selector_rig):
    explorer = selector_rig.make()
    explorer.start()
    request = str(explorer._request_counter)
    path = identified_path(explorer, request, stamp=3)
    explorer.continuity_drain_until = 1001.0
    explorer.on_identified_path(path)
    assert explorer.last_path_revision_ns == 3_000_000_000
    explorer.continuity_drain_until = None
    explorer.lookahead = NS()
    explorer._on_lookahead_path = Mock()
    explorer.on_identified_path(path)
    explorer._on_lookahead_path.assert_not_called()
