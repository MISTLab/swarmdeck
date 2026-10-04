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
