import json
import sys
from types import SimpleNamespace as NS

from deploy.cslam.closure_rejections import RejectionCounters


def test_rejection_bursts_are_counted_without_throttling_and_epoch_resets(monkeypatch):
    monkeypatch.setitem(sys.modules, "std_msgs.msg", NS(String=lambda **kw: NS(**kw)))
    monkeypatch.setitem(
        sys.modules,
        "rclpy.qos",
        NS(QoSProfile=lambda **kw: NS(**kw), DurabilityPolicy=NS(TRANSIENT_LOCAL=1)),
    )
    snapshots, timers, topics = [], [], []

    def publisher(ty, topic, qos):
        topics.append((topic, qos))
        return NS(publish=lambda msg: snapshots.append(json.loads(msg.data)))

    node = NS(
        create_publisher=publisher,
        create_timer=lambda period, fn: timers.append((period, fn)),
    )
    epochs = NS(mission="mission", robot_id=0, map_epoch=0)
    counters = RejectionCounters(node, epochs)
    for _ in range(105):
        counters.record("registration")
    counters.record("rotation")
    assert not snapshots and timers[0][0] == 5.0
    timers[0][1]()
    assert snapshots[-1]["counters"]["registration"] == 105
    assert snapshots[-1]["counters"]["rotation"] == 1
    timers[0][1]()
    assert len(snapshots) == 1
    epochs.map_epoch = 1
    timers[0][1]()
    assert snapshots[-1]["map_epoch"] == 1
    assert not any(snapshots[-1]["counters"].values())
    assert topics[0][0] == "cslam/closure_rejections"
    assert topics[0][1].depth == 1 and topics[0][1].durability == 1
