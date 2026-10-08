"""Replay recording (C4b) and replay bundle export (C4a), without ROS."""

import csv
import enum
import hashlib
import json
from pathlib import Path
from types import SimpleNamespace

import pytest

from adapters.exploration_telemetry import validate_event
from tools import replay_bundle, sim_trial, sim_trial_recorder
from tools.replay_bundle import export_replay_bundle
from tools.sim_trial_recorder import ReplayRecorder, replay_robots, replay_topics

REPO = Path(__file__).resolve().parents[2]
# Process identities whose lexical order is the reverse of their start order.
BOOT_OLD = "f" * 12 + "4fff" + "b" + "f" * 15
BOOT_NEW = "0" * 12 + "4000" + "8" + "0" * 15
BOOT_ADAPTER = "1" * 12 + "4111" + "9" + "1" * 15
POSE = {"x": 0.0, "y": 0.0, "z": 0.0, "yaw": 0.0}


def event(kind, boot, seq, stamp, payload, wall=None, robot="robot_0"):
    return validate_event(
        {
            "v": 1,
            "kind": kind,
            "robot_id": robot,
            "stamp": stamp,
            "wall": 1000.0 + (stamp or 0.0) if wall is None else wall,
            "boot": boot,
            "seq": seq,
            "payload": payload,
        }
    )


def request(session, request_id, continuation, stamp):
    return {
        "request_id": request_id,
        "session_id": session,
        "continuation": continuation,
        "pose": POSE,
        "stamp": stamp,
    }


def plan(session, request_id="1", **extra):
    return {
        "request_id": request_id,
        "session_id": session,
        "duration_ms": 12.0,
        "outcome": "path",
        "path_length_m": 3.0,
        "map_revision": 1,
        **extra,
    }


def make_run(
    tmp_path,
    events,
    *,
    robot="robot_0",
    aerial=False,
    architecture="v2",
    clock=tuple((1000.0 + s, float(s)) for s in range(101)),
    bag=True,
):
    run = tmp_path / "run"
    replay = run / "recorder" / "replay"
    replay.mkdir(parents=True)
    (replay / "robots.json").write_text(
        json.dumps(
            {
                "version": 1,
                "config": "/app/configs/5robot_subt_drone_v2.yaml",
                "architecture": architecture,
                "swarmdeck": "a" * 40,
                "robots": {
                    robot: {
                        "robot_type": "aerial" if aerial else "ground",
                        "platform": "drone" if aerial else "bunker",
                        "topics": replay_topics(robot, aerial),
                    }
                },
            }
        )
    )
    if bag:
        (replay / robot).mkdir()
        (replay / robot / "metadata.yaml").write_text(
            "rosbag2_bagfile_information:\n  starting_time:\n"
            "    nanoseconds_since_epoch: 0\n  duration:\n"
            "    nanoseconds: 100000000000\n"
        )
        (replay / robot / f"{robot}_0.mcap").write_bytes(b"\x89MCAP0\r\n" + b"x" * 64)
    with (run / "trajectory.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(sim_trial_recorder.COLUMNS)
        for wall_s, sim_s in clock:
            writer.writerow([sim_s, robot, 0, 0, 0, 0, wall_s, 0, 0])
    with (run / "exploration_events.jsonl").open("w") as stream:
        for record in events:
            stream.write(json.dumps(record) + "\n")
    (run / "end.json").write_text(json.dumps({"sim_s": 100.0}))
    return run


def exported(tmp_path, run, robot="robot_0"):
    manifest_path = export_replay_bundle(run, robot, tmp_path / "bundle")
    manifest = json.loads(manifest_path.read_text())
    lines = (manifest_path.parent / "events.jsonl").read_text().splitlines()
    return manifest, [json.loads(line) for line in lines]


def test_replay_topics_per_robot_type():
    ground = replay_topics("robot_0", aerial=False)
    aerial = replay_topics("robot_4", aerial=True)
    expected_ground = [
        "/robot_0/scan/points",
        "/robot_0/mgg/local_planner/depth_image_used",
        "/robot_0/camera/camera_info",
        "/robot_0/tf",
        "/robot_0/tf_static",
        "/robot_0/odom",
        "/robot_0/mgg/global_guidance",
        "/robot_0/mgg/no_go_zones",
        "/robot_0/mgg/local_planner/local_path_feedback",
    ]
    expected_aerial = [
        "/robot_4/scan/points_odom",
        "/robot_4/scan/origin_odom",
        "/robot_4/odom",
        "/robot_4/mgg/scouting_exclusions",
        "/robot_4/mgg/no_go_zones",
        "/robot_4/mgg/no_go_discs",
    ]
    assert set(expected_ground) <= set(ground)
    assert set(expected_aerial) <= set(aerial)
    for robot, topics in (("robot_0", ground), ("robot_4", aerial)):
        assert len(topics) == len(set(topics))
        assert {
            f"/{robot}/mgg/mapping_snapshot",
            f"/{robot}/mgg/coverage_attempts",
            f"/{robot}/mgg/coverage_failures",
            f"/{robot}/mgg/home_connectivity",
        } <= set(topics)
    assert "/robot_0/mgg/local_planner/local_path" in ground
    assert "/robot_4/ego/planning/attempt_outcome" in aerial
    assert "/robot_4/mgg/command_path_identified" in aerial
    assert "/robot_0/scan/points_odom" not in ground


def test_replay_topics_ground_v2():
    # C4b: the local replay's topic inputs; the guidance and no-go topics are
    # the local planner's remap targets (Task 7), feedback drives splicing.
    expected_ground = {
        "/robot_0/scan/points",
        "/robot_0/mgg/local_planner/depth_image_used",
        "/robot_0/camera/camera_info",
        "/robot_0/tf",
        "/robot_0/tf_static",
        "/robot_0/odom",
        "/robot_0/mgg/global_guidance",
        "/robot_0/mgg/no_go_zones",
    }
    topics = replay_topics("robot_0", aerial=False)
    assert expected_ground <= set(topics)
    assert "/robot_0/mgg/local_planner/local_path_feedback" in topics
    assert "/robot_0/scan/points_odom" not in topics
    assert len(topics) == len(set(topics))


def test_replay_topics_aerial_selector_inputs():
    # p1b Task 11: the selector replay rebuilds the live exclusions from the
    # planner's own latched inputs.
    assert {
        "/robot_4/scan/points_odom",
        "/robot_4/scan/origin_odom",
        "/robot_4/odom",
        "/robot_4/mgg/scouting_exclusions",
        "/robot_4/mgg/no_go_zones",
        "/robot_4/mgg/no_go_discs",
    } <= set(replay_topics("robot_4", aerial=True))


def test_export_interleaved_processes_and_restarts(tmp_path):
    # The restarted process (BOOT_NEW) sorts first lexically and is archived
    # first; chronology comes from the sim stamps only.
    restart = [
        event("local_request", BOOT_NEW, 1, 4.0, request("s2", "2", True, 4.0)),
        event("local_request", BOOT_NEW, 0, 2.0, request("s2", "1", False, 2.0)),
        # A null stamp is placed through the recorder's wall/sim pairs.
        event("local_plan", BOOT_OLD, 1, None, plan("s1"), wall=1003.0),
        event("local_request", BOOT_OLD, 0, 1.0, request("s1", "1", False, 1.0)),
    ]
    _, events = exported(tmp_path, make_run(tmp_path, restart))
    stamps = [e["sim_s"] for e in events]
    assert stamps == [1, 2, 3, 4]
    assert [e["boot"] for e in events] == [BOOT_OLD, BOOT_NEW, BOOT_OLD, BOOT_NEW]

    # Simultaneous events: one process by its seq, processes in archive order.
    tie = [
        event("local_plan", BOOT_OLD, 1, 5.0, plan("s1")),
        event("local_plan", BOOT_NEW, 0, 5.0, plan("s2")),
        event("local_request", BOOT_OLD, 0, 5.0, request("s1", "1", False, 5.0)),
    ]
    _, events = exported(tmp_path / "tie", make_run(tmp_path / "tie", tie))
    same_boot_seqs = [e["seq"] for e in events if e["boot"] == BOOT_OLD]
    assert same_boot_seqs == [0, 1]
    assert [e["boot"] for e in events] == [BOOT_OLD, BOOT_NEW, BOOT_OLD]


def test_export_bundle_hashes_and_event_order(tmp_path):
    recorded_requests = [
        request("s1", "1", False, 1.0),
        request("s1", "2", True, 2.0),
        request("s2", "1", False, 3.0),
    ]
    records = [
        event("local_request", BOOT_OLD, i, payload["stamp"], payload)
        for i, payload in enumerate(recorded_requests)
    ]
    # Another robot's events never enter this robot's bundle.
    records.append(
        event(
            "local_request",
            BOOT_NEW,
            0,
            1.5,
            request("s9", "1", False, 1.5),
            robot="robot_1",
        )
    )
    run = make_run(tmp_path, records)
    manifest, events = exported(tmp_path, run)
    bag = run / "recorder" / "replay" / "robot_0" / "robot_0_0.mcap"
    entry = next(i for i in manifest["inputs"] if i["path"] == "bag/robot_0_0.mcap")
    digest = entry["sha256"]
    assert digest == hashlib.sha256(bag.read_bytes()).hexdigest()
    assert entry["kind"] == "bag"
    assert (tmp_path / "bundle" / entry["path"]).read_bytes() == bag.read_bytes()
    events_entry = next(i for i in manifest["inputs"] if i["kind"] == "events")
    written = (tmp_path / "bundle" / events_entry["path"]).read_bytes()
    assert events_entry["sha256"] == hashlib.sha256(written).hexdigest()
    requests = [e["payload"] for e in events if e["kind"] == "local_request"]
    assert requests == recorded_requests
    assert {i["path"] for i in manifest["inputs"]} == {
        "bag/metadata.yaml",
        "bag/robot_0_0.mcap",
        "events.jsonl",
    }
    assert manifest["version"] == 1
    assert manifest["robot"] == "robot_0"
    assert manifest["run"] == "run"
    assert manifest["robot_type"] == "ground"
    assert manifest["architecture"] == "v2"
    assert manifest["config"]["platform"] == "bunker"
    assert manifest["git"] == {"swarmdeck": "a" * 40, "mgg": None}
    assert manifest["git_reasons"]["mgg"]

    # The CLI writes the same bundle and prints the manifest's path.
    assert (
        replay_bundle.main(
            [str(run), "--robot", "robot_0", "--output", str(tmp_path / "cli")]
        )
        == 0
    )
    assert json.loads((tmp_path / "cli" / "manifest.json").read_text()) == manifest


def test_export_rejects_missing_bag(tmp_path):
    run = make_run(tmp_path, [], bag=False)
    with pytest.raises(FileNotFoundError):
        export_replay_bundle(run, "robot_0", tmp_path / "bundle")
    (run / "recorder" / "replay" / "robot_0").mkdir()
    (run / "recorder" / "replay" / "robot_0" / "metadata.yaml").write_text("x")
    with pytest.raises(FileNotFoundError):
        export_replay_bundle(run, "robot_0", tmp_path / "bundle-2")


def three_session_events(frontier_counts=(80, None, 10)):
    """Two planner processes, three sessions; an adapter process without cycles."""
    dense, _, sparse = (
        {} if count is None else {"frontier_count": count} for count in frontier_counts
    )
    return [
        event("local_request", BOOT_OLD, 0, 10.0, request("s1", "1", False, 10.0)),
        event("local_plan", BOOT_OLD, 1, 11.0, plan("s1")),
        event("local_plan", BOOT_OLD, 2, 12.0, plan("s1", **dense)),
        event(
            "local_exec",
            BOOT_ADAPTER,
            0,
            12.5,
            {"route_id": "r1", "session_id": "s1", "phase": "started"}
            | {"route_length_m": 4.0},
        ),
        event("local_plan", BOOT_OLD, 3, 13.0, plan("s1")),
        event("local_request", BOOT_OLD, 4, 20.0, request("s2", "1", False, 20.0)),
        event("local_plan", BOOT_OLD, 5, 21.0, plan("s2")),
        event("local_plan", BOOT_OLD, 6, 22.0, plan("s2")),
        event("local_request", BOOT_NEW, 0, 30.0, request("s3", "1", False, 30.0)),
        event("local_plan", BOOT_NEW, 1, 31.0, plan("s3")),
        event("local_plan", BOOT_NEW, 2, 32.0, plan("s3", **sparse)),
    ]


def test_export_scenario_tags(tmp_path):
    manifest, _ = exported(tmp_path, make_run(tmp_path, three_session_events()))
    tags = {s["tag"] for s in manifest["scenarios"]}
    assert tags == {"cold", "steady", "whole_window_invalidation", "dense_frontier"}
    windows = [
        (s["tag"], s["start_s"], s["end_s"], s["session_id"])
        for s in manifest["scenarios"]
    ]
    assert windows == [
        ("cold", 10.0, 11.0, "s1"),
        ("dense_frontier", 12.0, 12.0, "s1"),
        ("steady", 12.0, 13.0, "s1"),
        ("whole_window_invalidation", 20.0, 21.0, "s2"),
        ("steady", 22.0, 22.0, "s2"),
        ("cold", 30.0, 31.0, "s3"),
        ("steady", 32.0, 32.0, "s3"),
    ]


def test_export_without_frontier_count_has_no_dense_tag(tmp_path):
    records = three_session_events(frontier_counts=(None, None, None))
    manifest, _ = exported(tmp_path, make_run(tmp_path, records))
    tags = {s["tag"] for s in manifest["scenarios"]}
    assert tags == {"cold", "steady", "whole_window_invalidation"}

    bad = three_session_events(frontier_counts=("many", None, None))
    with pytest.raises(ValueError, match="frontier_count"):
        export_replay_bundle(
            make_run(tmp_path / "bad", bad), "robot_0", tmp_path / "bad-bundle"
        )


def test_export_multi_session_manifest(tmp_path):
    manifest, _ = exported(tmp_path, make_run(tmp_path, three_session_events()))
    assert manifest["session_id"] is None
    assert manifest["sessions"] == ["s1", "s2", "s3"]

    single = three_session_events()[:5]
    manifest, _ = exported(tmp_path / "one", make_run(tmp_path / "one", single))
    assert manifest["session_id"] == "s1"
    assert manifest["sessions"] == ["s1"]


class Durability(enum.Enum):
    VOLATILE = 2
    TRANSIENT_LOCAL = 1


class Reliability(enum.Enum):
    RELIABLE = 1
    BEST_EFFORT = 2


class FakeGraph:
    """DDS durability semantics: a late transient-local subscription receives
    the publisher's history; a volatile one receives nothing published before."""

    def __init__(self):
        self.topics = {}
        self.history = {}
        self.subscriptions = {}

    def advertise(self, topic, kind, durability, reliability=Reliability.RELIABLE):
        qos = SimpleNamespace(durability=durability, reliability=reliability)
        self.topics.setdefault(topic, (kind, []))[1].append(
            SimpleNamespace(qos_profile=qos)
        )

    def publish(self, topic, data):
        self.history.setdefault(topic, []).append(data)
        if topic in self.subscriptions:
            self.subscriptions[topic][0](data)

    def get_topic_names_and_types(self):
        return [(topic, [kind]) for topic, (kind, _) in self.topics.items()]

    def get_publishers_info_by_topic(self, topic):
        return self.topics.get(topic, (None, []))[1]

    def create_subscription(self, message_type, topic, callback, qos, raw=False):
        assert raw is True and message_type == ("class", self.topics[topic][0])
        self.subscriptions[topic] = (callback, qos)
        if qos["transient_local"]:
            for data in self.history.get(topic, []):
                callback(data)
        return topic


class FakeWriter:
    def __init__(self):
        self.topics, self.messages, self.closed = [], [], False

    def create_topic(self, metadata):
        self.topics.append(metadata)

    def write(self, topic, data, stamp_ns):
        self.messages.append((topic, data, stamp_ns))

    def close(self):
        self.closed = True


def test_replay_latched_tf_and_missing_clock(tmp_path):
    graph, writer, clock = FakeGraph(), FakeWriter(), {"ns": 0}
    initial_tf = b"tf_static: base_link->lidar"
    graph.advertise(
        "/robot_0/tf_static", "tf2_msgs/msg/TFMessage", Durability.TRANSIENT_LOCAL
    )
    graph.publish("/robot_0/tf_static", initial_tf)
    recorder = ReplayRecorder(
        graph,
        {"robot_0": writer},
        {"robot_0": replay_topics("robot_0", aerial=False)},
        message_type=lambda name: ("class", name),
        qos=lambda reliable, transient_local: {
            "reliable": reliable,
            "transient_local": transient_local,
        },
        topic_metadata=lambda topic_id, name, kind: (topic_id, name, kind),
        now_ns=lambda: clock["ns"],
    )
    recorder.discover()
    captured_static_tf = [m[1] for m in writer.messages if m[0] == "/robot_0/tf_static"]
    assert captured_static_tf == [initial_tf]
    # A topic is subscribed once a publisher exists, with that publisher's QoS.
    graph.advertise("/robot_0/odom", "nav_msgs/msg/Odometry", Durability.VOLATILE)
    graph.publish("/robot_0/odom", b"early")
    clock["ns"] = 7_000_000_000
    recorder.discover()
    recorder.discover()
    graph.publish("/robot_0/odom", b"odom-1")
    assert graph.subscriptions["/robot_0/odom"][1] == {
        "reliable": True,
        "transient_local": False,
    }
    assert ("/robot_0/odom", b"odom-1", 7_000_000_000) in writer.messages
    assert all(m[1] != b"early" for m in writer.messages)
    assert [t[1] for t in writer.topics] == ["/robot_0/tf_static", "/robot_0/odom"]
    recorder.close()
    assert writer.closed

    # A null-stamped event outside the recorder's clock cannot be placed.
    outside = [event("local_plan", BOOT_OLD, 0, None, plan("s1"), wall=2000.0)]
    with pytest.raises(ValueError, match="clock"):
        export_replay_bundle(
            make_run(tmp_path / "outside", outside), "robot_0", tmp_path / "b1"
        )
    # Nor inside a gap in the recorder's clock, nor across a rewind.
    for name, clock_pairs in (
        ("gap", ((1000.0, 0.0), (1010.0, 10.0))),
        ("rewind", ((1000.0, 50.0), (1001.0, 2.0))),
    ):
        record = [event("local_plan", BOOT_OLD, 0, None, plan("s1"), wall=1000.5)]
        run = make_run(tmp_path / name, record, clock=clock_pairs)
        with pytest.raises(ValueError, match="clock"):
            export_replay_bundle(run, "robot_0", tmp_path / f"{name}-bundle")


def test_recorder_robots_json_types_and_architecture(tmp_path):
    robots = [f"robot_{i}" for i in range(5)]
    legacy = replay_robots(
        robots, REPO / "configs" / "5robot_subt_drone.yaml", app=REPO
    )
    assert legacy["architecture"] == "legacy"
    assert legacy["robots"]["robot_4"] == {
        "robot_type": "aerial",
        "platform": "drone",
        "topics": replay_topics("robot_4", aerial=True),
    }
    assert legacy["robots"]["robot_0"]["robot_type"] == "ground"
    assert legacy["robots"]["robot_0"]["topics"] == replay_topics("robot_0", False)
    v2 = tmp_path / "v2.yaml"
    v2.write_text(
        "exploration_architecture: v2\n"
        "fleet:\n  robot_count: 2\n  robot_type: bunker\n"
        "  robot_types:\n    robot_1: drone\n"
    )
    resolved = replay_robots(["robot_0", "robot_1"], v2, app=REPO)
    assert resolved["architecture"] == "v2"
    assert resolved["config"] == str(v2)
    assert [r["robot_type"] for r in resolved["robots"].values()] == [
        "ground",
        "aerial",
    ]
    with pytest.raises(ValueError):
        replay_robots(["drone_0", "drone_1"], v2, app=REPO)

    # The exporter takes the robot type and architecture from robots.json.
    run = make_run(tmp_path / "aerial", [], robot="robot_4", aerial=True)
    manifest, _ = exported(tmp_path / "aerial", run, robot="robot_4")
    assert (manifest["robot_type"], manifest["architecture"]) == ("aerial", "v2")


@pytest.mark.parametrize("architecture", ["legacy", "v2"])
@pytest.mark.parametrize("flag", [None, "--record-replay", "--no-record-replay"])
def test_start_recorder_replay_policy(monkeypatch, tmp_path, architecture, flag):
    trial = sim_trial.Trial(
        sim_trial.parser().parse_args(
            ["run", "--run-dir", str(tmp_path / "run")] + ([flag] if flag else [])
        )
    )
    trial.inspect_env = lambda service: (
        {"SWARMDECK_MISSION_ID": "m", "SWARMDECK_CONFIG": "/app/configs/scenario.yaml"}
        if service == "sim"
        else {}
    )
    trial.docker = lambda *args, **kw: (
        "exploration_architecture: v2\n" if architecture == "v2" else "{}\n"
    )
    parameters = trial.describe_stack()
    assert parameters["exploration_architecture"] == architecture
    trial.robots = ["robot_0", "robot_4"]
    trial.sessions_mount = lambda: tmp_path / "sessions"
    calls = []
    trial.docker = lambda *arguments, **kw: calls.append(arguments)
    monkeypatch.setattr(
        sim_trial.subprocess,
        "run",
        lambda command, **kw: SimpleNamespace(returncode=0, stdout="b" * 40 + "\n"),
    )
    trial.start_recorder()
    script = calls[-1][-1]
    assert "--robots robot_0 robot_4" in script
    assert ("--replay" in script) == (
        flag == "--record-replay" or (flag is None and architecture == "v2")
    )
    assert f"--swarmdeck-revision {'b' * 40}" in script


def test_copy_trajectory_copies_replay_outside_sessions(tmp_path):
    trial = sim_trial.Trial(
        sim_trial.parser().parse_args(["run", "--run-dir", str(tmp_path / "run")])
    )
    trial.run = tmp_path / "elsewhere" / "run"
    trial.run.mkdir(parents=True)
    trial.recorder_dir = tmp_path / "sessions" / "sim-trials" / "x" / "recorder"
    bag = trial.recorder_dir / "replay" / "robot_0"
    bag.mkdir(parents=True)
    (bag / "robot_0_0.mcap").write_bytes(b"mcap")
    (trial.recorder_dir / "trajectory.csv").write_text("sim_s\n")
    trial.copy_trajectory()
    copied = trial.run / "recorder" / "replay" / "robot_0" / "robot_0_0.mcap"
    assert copied.read_bytes() == b"mcap"
    assert (trial.run / "trajectory.csv").exists()

    # The default run directory already holds the recorder's directory.
    trial.run = tmp_path / "sessions" / "sim-trials" / "x"
    trial.copy_trajectory()
    assert (trial.recorder_dir / "replay" / "robot_0" / "robot_0_0.mcap").exists()


def test_recorder_rediscovers_replay_topics_every_second(monkeypatch, tmp_path):
    """Topics that appear after the start are still subscribed: discovery
    repeats each second while the stop check runs on its own timer."""
    import sys
    from types import ModuleType

    now = {"s": 100.0}
    discoveries, closed = [], []
    replay = SimpleNamespace(
        discover=lambda: discoveries.append(now["s"]),
        close=lambda: closed.append(True),
    )
    monkeypatch.setattr(
        sim_trial_recorder, "start_replay", lambda node, args, state: replay
    )
    monkeypatch.setattr(sim_trial_recorder.time, "monotonic", lambda: now["s"])

    def spin_once(_node, timeout_sec):
        now["s"] += 0.1  # a /clock message every tenth of a second
        if now["s"] >= 105.0:
            (tmp_path / "stop").touch()

    ros = ModuleType("rclpy")
    ros.init = ros.try_shutdown = lambda: None
    ros.create_node = lambda _name: SimpleNamespace(
        create_subscription=lambda *a, **k: None, destroy_node=lambda: None
    )
    ros.spin_once = spin_once
    qos = ModuleType("rclpy.qos")
    qos.qos_profile_sensor_data = None
    nav = ModuleType("nav_msgs.msg")
    nav.Odometry = object
    graph = ModuleType("rosgraph_msgs.msg")
    graph.Clock = object
    for name, module in (
        ("rclpy", ros),
        ("rclpy.qos", qos),
        ("nav_msgs.msg", nav),
        ("rosgraph_msgs.msg", graph),
    ):
        monkeypatch.setitem(sys.modules, name, module)
    monkeypatch.setattr(
        sys,
        "argv",
        ["sim_trial_recorder", str(tmp_path), "--robots", "robot_0", "--replay"],
    )
    assert sim_trial_recorder.main() == 0
    assert len(discoveries) >= 5
    # At most one spin (0.1 s) past each second.
    assert all(b - a <= 1.15 for a, b in zip(discoveries, discoveries[1:]))
    assert closed == [True]


@pytest.mark.parametrize("inside_gap", [False, True])
def test_export_filters_null_stamps_outside_trial_wall_window(tmp_path, inside_gap):
    walls = [999.0, 1001.0, 1002.0, 1003.0, 1005.0]
    if inside_gap:
        walls.append(1003.5)
    records = [
        event(
            "safety",
            BOOT_ADAPTER,
            i,
            None,
            {"type": "tilt", "cause": "unknown"},
            wall=wall,
        )
        for i, wall in enumerate(walls)
    ]
    run = make_run(
        tmp_path, records, clock=((1001.0, 1.0), (1002.0, 2.0), (1003.0, 3.0))
    )
    (run / "start.json").write_text(json.dumps({"wall_s": 1001.0}))
    (run / "end.json").write_text(json.dumps({"wall_s": 1004.0, "sim_s": 4.0}))
    if inside_gap:
        with pytest.raises(ValueError, match="outside the recorder clock"):
            exported(tmp_path, run)
    else:
        _, events = exported(tmp_path, run)
        assert [e["sim_s"] for e in events] == [1.0, 2.0, 3.0]


def test_replay_records_accepted_depth_without_resampling():
    graph, writer = FakeGraph(), FakeWriter()
    depth = "/robot_0/mgg/local_planner/depth_image_used"
    raw = "/robot_0/camera/depth_image"
    graph.advertise(depth, "sensor_msgs/msg/Image", Durability.VOLATILE)
    graph.advertise(raw, "sensor_msgs/msg/Image", Durability.VOLATILE)
    recorder = ReplayRecorder(
        graph,
        {"robot_0": writer},
        {"robot_0": replay_topics("robot_0", aerial=False)},
        message_type=lambda name: ("class", name),
        qos=lambda reliable, transient_local: {"transient_local": transient_local},
        topic_metadata=lambda *args: args,
        now_ns=lambda: 99,
    )
    recorder.discover()
    graph.publish(raw, b"unused")
    graph.publish(depth, b"accepted-1")
    graph.publish(depth, b"accepted-2")
    assert [m[1] for m in writer.messages] == [b"accepted-1", b"accepted-2"]
    assert raw not in graph.subscriptions


def test_export_scopes_archival_tail_before_scenario_selection(tmp_path):
    cycle = {
        "session_id": "s1",
        "request_id": "r1",
        "duration_ms": 200.0,
        "outcome": "waiting_for_map",
        "goal_id": None,
        "map_revision": 1,
    }
    records = [
        event(
            "selector_request",
            BOOT_OLD,
            0,
            1.0,
            request("s1", "r1", False, 1.0),
            robot="robot_4",
        )
    ]
    records += [
        event("selector_cycle", BOOT_OLD, i, stamp, cycle, robot="robot_4")
        for i, stamp in enumerate([1.1, 2.0, 10.0, 11.0], 1)
    ]
    run = make_run(tmp_path, records, robot="robot_4", aerial=True)
    (run / "end.json").write_text(json.dumps({"sim_s": 10.0, "wall_s": 1010.0}))
    original = (run / "recorder/replay/robot_4/robot_4_0.mcap").read_bytes()
    manifest, rows = exported(tmp_path, run, "robot_4")
    assert [e["sim_s"] for e in rows] == [1.0, 1.1, 2.0, 10.0]
    assert all(e["payload"]["duration_ms"] == 200.0 for e in rows[1:])
    assert max(w["end_s"] for w in manifest["scenarios"]) == 10.0
    interval = manifest["recording_interval"]
    assert interval["end_s"] == 10.0
    excluded = interval["excluded_events"]
    tail = (tmp_path / "bundle" / excluded["path"]).read_bytes()
    assert hashlib.sha256(tail).hexdigest() == excluded["sha256"]
    assert excluded["count"] == 1
    assert json.loads(tail)["event"]["sim_s"] == 11.0
    assert json.loads(tail)["reason"] == "after_common_recording_cutoff"
    assert (tmp_path / "bundle/bag/robot_4_0.mcap").read_bytes() == original


def test_export_uses_earliest_bag_end_for_the_whole_fleet(tmp_path):
    records = [
        event("local_plan", BOOT_OLD, i, t, plan("s1"))
        for i, t in enumerate([1.0, 8.0, 9.0])
    ]
    run = make_run(tmp_path, records)
    metadata = run / "recorder/replay/robots.json"
    robots = json.loads(metadata.read_text())
    robots["robots"]["robot_1"] = robots["robots"]["robot_0"]
    metadata.write_text(json.dumps(robots))
    peer = run / "recorder/replay/robot_1"
    peer.mkdir()
    (peer / "metadata.yaml").write_text(
        "rosbag2_bagfile_information:\n  starting_time:\n"
        "    nanoseconds_since_epoch: 0\n  duration:\n"
        "    nanoseconds: 8000000000\n"
    )
    manifest, rows = exported(tmp_path, run)
    assert [e["sim_s"] for e in rows] == [1.0, 8.0]
    assert manifest["recording_interval"]["end_s"] == 8.0
    assert manifest["recording_interval"]["bag_ends_s"] == {
        "robot_0": 100.0,
        "robot_1": 8.0,
    }


@pytest.mark.parametrize(
    "fault",
    [
        "missing_end",
        "missing_sim",
        "nan_end",
        "missing_bag_metadata",
        "negative_duration",
    ],
)
def test_export_rejects_unverifiable_recording_cutoff(tmp_path, fault):
    run = make_run(tmp_path, [])
    end = run / "end.json"
    metadata = run / "recorder/replay/robot_0/metadata.yaml"
    if fault == "missing_end":
        end.unlink()
    elif fault == "missing_sim":
        end.write_text(json.dumps({"wall_s": 1100.0}))
    elif fault == "nan_end":
        end.write_text(json.dumps({"sim_s": float("nan")}))
    elif fault == "missing_bag_metadata":
        metadata.unlink()
    else:
        metadata.write_text(
            "rosbag2_bagfile_information:\n  starting_time:\n"
            "    nanoseconds_since_epoch: 0\n  duration:\n"
            "    nanoseconds: -1\n"
        )
    with pytest.raises(ValueError, match="recording cutoff"):
        export_replay_bundle(run, "robot_0", tmp_path / "bundle")
    assert not (tmp_path / "bundle").exists()


def test_ground_controller_workload_topics_are_recorded_without_aerial_pollution():
    required = {
        "cmd_vel_nav",
        "cmd_vel_adapter",
        "cmd_vel",
        "nav_scan",
        "nav_proximity_scan",
        "mgg/local_planner/traversability",
        "local_costmap/costmap",
        "local_costmap/costmap_updates",
        "local_costmap/costmap_raw",
        "local_costmap/costmap_raw_updates",
        "local_costmap/published_footprint",
        "follow_path/_action/status",
        "follow_path/_action/feedback",
        "plan",
    }
    ground = set(replay_topics("robot_0", False))
    aerial = set(replay_topics("robot_4", True))
    assert {"/robot_0/" + name for name in required} <= ground
    assert not {"/robot_4/" + name for name in required} & aerial
    # The unsmoothed topic is the launch's real remap, not an invented alias.
    assert "/robot_0/cmd_vel_nav2" not in ground
