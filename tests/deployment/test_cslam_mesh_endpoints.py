"""C-SLAM peer endpoints get directional mesh topics only when enabled.

Every Swarm-SLAM publisher and subscription is listed in
``deploy/cslam/mesh_endpoints.json``; robot-to-robot ("peer") endpoints go
through ``cslam/mesh_topics.h`` / ``cslam/mesh_topics.py`` and the static audit
``deploy/cslam/tests/check_mesh_endpoints.py`` fails on anything unlisted.

Image checks run in SWARMDECK_CSLAM_PEER_IMAGE (default
``swarmdeck-cslam-phase0``, built from ``deploy/docker/Dockerfile.cslam``) with
``--network none``. A missing image fails them; it never qualifies the patch.
``mesh_legacy_graph.json`` is the ROS graph of the unpatched image, recorded
with ``check_mesh_endpoints.py --graph`` (see its ``provenance``).
"""

import importlib.util
import json
import os
from pathlib import Path
import re
import subprocess
import sys

import pytest

ROOT = Path(__file__).resolve().parents[2]
CSLAM = ROOT / "deploy/cslam"
MANIFEST = CSLAM / "mesh_endpoints.json"
CHECKER = CSLAM / "tests/check_mesh_endpoints.py"
CASES = CSLAM / "tests/mesh_topic_cases.json"
LEGACY_GRAPH = CSLAM / "tests/mesh_legacy_graph.json"
DOCKERFILE = ROOT / "deploy/docker/Dockerfile.cslam"
PEER_IMAGE = os.environ.get("SWARMDECK_CSLAM_PEER_IMAGE", "swarmdeck-cslam-phase0")
FAMILIES = {
    "heartbeat_epoch_fence",
    "descriptors",
    "inter_robot_closures",
    "neighbors_election_rendezvous",
    "pose_graphs",
    "optimization_results",
}


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture(scope="module")
def checker():
    return load("check_mesh_endpoints_under_test", CHECKER)


@pytest.fixture(scope="module")
def mesh_topics():
    return load("mesh_topics_under_test", CSLAM / "mesh_topics.py")


def run_in_peer_image(script, *mounts, timeout=300):
    volumes = [f"-v{CSLAM}:/mesh:ro"]
    volumes += [f"-v{source}:{target}:ro" for source, target in mounts]
    result = subprocess.run(
        [
            "docker",
            "run",
            "--rm",
            "--network",
            "none",
            "-e",
            "ROS_DOMAIN_ID=219",
            *volumes,
            "--entrypoint",
            "bash",
            PEER_IMAGE,
            "-lc",
            "source /opt/ros/jazzy/setup.bash && "
            "source /cslam_ws/install/setup.bash && " + script,
        ],
        capture_output=True,
        text=True,
        timeout=timeout,
    )
    return result


def write_source(root, relative, text):
    path = root / relative
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text)
    return path


# ---------------------------------------------------------------- static audit


def test_audit_rejects_unknown_endpoint(tmp_path, checker):
    source = tmp_path / "cslam"
    write_source(
        source,
        "cslam/rogue.py",
        "from cslam_common_interfaces.msg import PoseGraph\n"
        "\n"
        "def wire(node):\n"
        "    node.create_publisher(PoseGraph, '/cslam/rogue_graph', 100)\n",
    )
    write_source(
        source,
        "src/back_end/bypass.cpp",
        "void wire(rclcpp::Node::SharedPtr node) {\n"
        "  auto p = node->create_publisher<\n"
        "      cslam_common_interfaces::msg::PoseGraph>(\n"
        '      "/cslam/pose_graph", 100);\n'
        "}\n",
    )
    write_source(
        source,
        "cslam/constant.py",
        "from cslam_common_interfaces.msg import PoseGraph\n"
        "def wire(node, robot):\n"
        "    node.create_publisher(PoseGraph,\n"
        "        mesh_publish_topic(robot, '/cslam/pose_graph', False), 100)\n",
    )
    errors, _ = checker.audit(
        source, checker.load_manifest(MANIFEST), require_all=False
    )
    assert any(
        error.startswith("cslam/constant.py:3:") and "constant False" in error
        for error in errors
    ), errors
    assert any(
        error.startswith("cslam/rogue.py:4:") and "unknown endpoint" in error
        for error in errors
    ), errors
    assert any(
        error.startswith("src/back_end/bypass.cpp:2:") and "mesh helper" in error
        for error in errors
    ), errors
    result = subprocess.run(
        [
            sys.executable,
            str(CHECKER),
            "--source",
            str(source),
            "--manifest",
            str(MANIFEST),
        ],
        capture_output=True,
        text=True,
    )
    assert result.returncode != 0
    assert "cslam/rogue.py:4:" in result.stderr


def test_audit_accepts_helper_routed_peer_endpoints(tmp_path, checker):
    source = tmp_path / "cslam"
    write_source(
        source,
        "cslam/peer.py",
        "from cslam_common_interfaces.msg import (\n"
        "    InterRobotLoopClosure, RobotHeartbeat)\n"
        "from rclpy.qos import QoSProfile, DurabilityPolicy\n"
        "from cslam.mesh_topics import mesh_publish_topic, mesh_receive_topic, mesh_qos\n"
        "\n"
        "def wire(node, robot, mesh, rid):\n"
        "    node.create_publisher(InterRobotLoopClosure,\n"
        "        mesh_publish_topic(robot, '/cslam/inter_robot_loop_closure', mesh),\n"
        "        mesh_qos(QoSProfile(depth=1000, durability=DurabilityPolicy.TRANSIENT_LOCAL), mesh))\n"
        "    node.create_subscription(RobotHeartbeat,\n"
        "        mesh_receive_topic(robot, rid, '/r' + str(rid) + '/cslam/heartbeat', mesh),\n"
        "        callback, 10)\n",
    )
    errors, summary = checker.audit(
        source, checker.load_manifest(MANIFEST), require_all=False
    )
    assert errors == []
    assert summary["peer"] == summary["through_helper"] == 2


def test_audit_rejects_transient_local_peer_history(tmp_path, checker):
    source = tmp_path / "cslam"
    write_source(
        source,
        "cslam/history.py",
        "from cslam_common_interfaces.msg import InterRobotLoopClosure\n"
        "from rclpy.qos import QoSProfile, DurabilityPolicy\n"
        "def wire(node, robot, mesh):\n"
        "    node.create_subscription(InterRobotLoopClosure,\n"
        "        mesh_receive_topic(robot, robot, '/cslam/inter_robot_loop_closure', mesh),\n"
        "        callback, QoSProfile(depth=1000, durability=DurabilityPolicy.TRANSIENT_LOCAL))\n",
    )
    errors, _ = checker.audit(
        source, checker.load_manifest(MANIFEST), require_all=False
    )
    assert any(
        error.startswith("cslam/history.py:4:") and "mesh_qos" in error
        for error in errors
    ), errors


def test_manifest_entries_are_well_formed(checker, mesh_topics):
    manifest = checker.load_manifest(MANIFEST)
    keys = set()
    for entry in manifest["endpoints"]:
        assert set(entry) >= {
            "message_type",
            "logical_topic",
            "channel",
            "publisher_owner",
            "subscriber_owners",
            "qos",
            "scope",
            "family",
        }
        assert entry["scope"] in {"local", "operator", "peer"}
        assert entry["logical_topic"].startswith("/")
        assert entry["channel"] == mesh_topics.mesh_channel(0, entry["logical_topic"])
        key = (entry["message_type"], entry["logical_topic"])
        assert key not in keys
        keys.add(key)
        if entry["scope"] == "peer":
            assert entry["family"] in FAMILIES
            owners = (entry["publisher_owner"], tuple(entry["subscriber_owners"]))
            assert owners in {
                ("any", ("any",)),
                ("robot_N", ("any",)),
                ("any", ("robot_N",)),
            }
            assert "{N}" in entry["logical_topic"] or owners == ("any", ("any",))
    peer_families = {
        entry["family"] for entry in manifest["endpoints"] if entry["scope"] == "peer"
    }
    assert peer_families == FAMILIES - {"neighbors_election_rendezvous"}
    assert "neighbors_election_rendezvous" in {
        entry["family"] for entry in manifest["endpoints"]
    }
    closure = [
        entry
        for entry in manifest["endpoints"]
        if entry["channel"] == "cslam_inter_robot_loop_closure"
    ]
    assert closure and closure[0]["scope"] == "peer"
    assert closure[0]["qos"]["durability"] == "transient_local"


def test_mesh_topic_helper_cases(mesh_topics):
    cases = json.loads(CASES.read_text())
    calls = {
        "publish": lambda c: mesh_topics.mesh_publish_topic(
            c["local_robot"], c["logical_topic"], c["enabled"]
        ),
        "receive": lambda c: mesh_topics.mesh_receive_topic(
            c["local_robot"], c["source_robot"], c["logical_topic"], c["enabled"]
        ),
        "sources": lambda c: mesh_topics.mesh_sources(
            c["local_robot"], c["robot_count"], c["enabled"]
        ),
    }
    checked = 0
    for function, call in calls.items():
        for case in cases[function]:
            if case["expected"] is None:
                with pytest.raises(ValueError):
                    call(case)
            else:
                assert call(case) == case["expected"], case
            checked += 1
    assert checked == sum(len(cases[name]) for name in calls)
    assert mesh_topics.mesh_qos(100, True) == 100
    sentinel = object()
    assert mesh_topics.mesh_qos(sentinel, False) is sentinel


def test_dockerfile_applies_mesh_patch_last_and_audits():
    dockerfile = DOCKERFILE.read_text()
    applied = re.findall(r"git apply (/tmp/cslam-\S+\.patch)", dockerfile)
    assert applied[-1] == "/tmp/cslam-mesh-endpoints.patch"
    assert applied.count("/tmp/cslam-mesh-endpoints.patch") == 1
    copies = re.findall(r"^COPY (deploy/patches/cslam-\S+\.patch) ", dockerfile, re.M)
    assert copies[-1] == "deploy/patches/cslam-mesh-endpoints.patch"
    audit = (
        "python3 /tmp/check_mesh_endpoints.py --source /cslam_ws/src/cslam "
        "--manifest /tmp/mesh_endpoints.json"
    )
    assert audit in dockerfile
    assert dockerfile.index(audit) > dockerfile.index(
        "git apply /tmp/cslam-mesh-endpoints.patch"
    )
    assert dockerfile.index(audit) < dockerfile.index("colcon build --symlink-install")
    assert (
        "COPY deploy/cslam/mesh_topics.py /cslam_ws/src/cslam/cslam/mesh_topics.py"
        in dockerfile
    )


# ------------------------------------------------------------- launch wiring


def load_peer_launch(
    monkeypatch, tmp_path, architecture, names='["robot_0","robot_1"]'
):
    _load = load(
        "peer_launch_loader", ROOT / "tests/deployment/test_peer_launch.py"
    )._load
    monkeypatch.setenv("SWARMDECK_MISSION_ID", "6f6afc5c-9a34-4eb4-8243-731629872d25")
    monkeypatch.setenv("SWARMDECK_PEER_NAMES", names)
    monkeypatch.setenv("SWARMDECK_PEER_INDEX", "1")
    monkeypatch.setenv("ROS_DOMAIN_ID", "173")
    monkeypatch.setenv("SWARMDECK_MAP_STORE", str(tmp_path))
    monkeypatch.delenv("SWARMDECK_SIM_RESET_DIR", raising=False)
    if architecture is None:
        monkeypatch.delenv("SWARMDECK_EXPLORATION_ARCHITECTURE", raising=False)
    else:
        monkeypatch.setenv("SWARMDECK_EXPLORATION_ARCHITECTURE", architecture)
    return _load(monkeypatch).generate_launch_description()


def mesh_parameters(nodes):
    bridge = next(
        node for node in nodes if getattr(node, "name", "") == "onboard_mapper"
    )
    frontends = [
        node
        for action in nodes
        for node in getattr(action, "actions", [])
        if getattr(node, "package", "") == "cslam"
    ]
    assert len(frontends) == 3
    values = [bridge.parameters[0]["swarmdeck.mesh_topics"]]
    values += [node.parameters[1]["swarmdeck.mesh_topics"] for node in frontends]
    return values


@pytest.mark.parametrize(
    "architecture,expected", [(None, False), ("legacy", False), ("v2", True)]
)
def test_peer_launch_mesh_topics_follow_exploration_architecture(
    monkeypatch, tmp_path, architecture, expected
):
    nodes = load_peer_launch(monkeypatch, tmp_path, architecture)
    assert mesh_parameters(nodes) == [expected] * 4


def test_peer_launch_rejects_unknown_architecture_and_unmapped_names(
    monkeypatch, tmp_path
):
    with pytest.raises(ValueError, match="exploration_architecture"):
        load_peer_launch(monkeypatch, tmp_path, "v3")
    # The relay names mesh robots robot_<index>; a v2 fleet must match them.
    with pytest.raises(ValueError, match="robot_1"):
        load_peer_launch(monkeypatch, tmp_path, "v2", names='["robot_0","alpha"]')
    assert (
        mesh_parameters(
            load_peer_launch(
                monkeypatch, tmp_path, "legacy", names='["robot_0","alpha"]'
            )
        )
        == [False] * 4
    )


# ------------------------------------------------------------- image checks


@pytest.mark.docker
def test_manifest_covers_all_peer_endpoints(checker):
    result = run_in_peer_image(
        "python3 /mesh/tests/check_mesh_endpoints.py --source /cslam_ws/src/cslam "
        "--manifest /mesh/mesh_endpoints.json"
    )
    assert result.returncode == 0, result.stderr
    summary = json.loads(result.stdout)
    manifest = checker.load_manifest(MANIFEST)
    assert summary["peer"] == summary["through_helper"] > 0
    assert summary["entries_matched"] == len(manifest["endpoints"])
    assert summary["files"] > 0


@pytest.mark.docker
def test_installed_helpers_match_shared_cases(tmp_path):
    cases = json.loads(CASES.read_text())
    checks = []
    for case in cases["publish"]:
        call = (
            f'cslam::mesh_publish_topic({case["local_robot"]}, '
            f'{json.dumps(case["logical_topic"])}, {str(case["enabled"]).lower()})'
        )
        checks.append((call, case["expected"]))
    for case in cases["receive"]:
        call = (
            f'cslam::mesh_receive_topic({case["local_robot"]}, {case["source_robot"]}, '
            f'{json.dumps(case["logical_topic"])}, {str(case["enabled"]).lower()})'
        )
        checks.append((call, case["expected"]))
    lines = []
    for call, expected in checks:
        if expected is None:
            lines.append(
                f"  try {{ (void){call}; fail({json.dumps(call + ' did not throw')}); }} "
                "catch (const std::invalid_argument&) {}"
            )
        else:
            lines.append(
                f"  expect({call} == {json.dumps(expected)}, {json.dumps(call)});"
            )
    for case in cases["sources"]:
        call = (
            f'cslam::mesh_sources({case["local_robot"]}, {case["robot_count"]}, '
            f'{str(case["enabled"]).lower()})'
        )
        if case["expected"] is None:
            lines.append(
                f"  try {{ (void){call}; fail({json.dumps(call + ' did not throw')}); }} "
                "catch (const std::invalid_argument&) {}"
            )
        else:
            values = ", ".join(str(value) for value in case["expected"])
            lines.append(
                f"  expect({call} == std::vector<int>{{{values}}}, {json.dumps(call)});"
            )
    program = (
        "#include <cslam/mesh_topics.h>\n#include <cstdio>\n#include <cstdlib>\n"
        'static void fail(const char* what) { std::fprintf(stderr, "%s\\n", what); '
        "std::exit(1); }\n"
        "static void expect(bool ok, const char* what) { if (!ok) fail(what); }\n"
        "int main() {\n"
        "  const auto legacy = rclcpp::QoS(1000).transient_local();\n"
        '  expect(cslam::mesh_qos(legacy, false) == legacy, "disabled QoS");\n'
        "  auto expected = legacy; expected.durability_volatile();\n"
        '  expect(cslam::mesh_qos(legacy, true) == expected, "enabled QoS");\n'
        + "\n".join(lines)
        + f'\n  std::printf("cpp cases %d\\n", {len(lines) + 2});\n  return 0;\n}}\n'
    )
    (tmp_path / "cases.cpp").write_text(program)
    (tmp_path / "CMakeLists.txt").write_text(
        "cmake_minimum_required(VERSION 3.16)\nproject(mesh_topic_cases)\n"
        "set(CMAKE_CXX_STANDARD 17)\nfind_package(rclcpp REQUIRED)\n"
        "add_executable(cases cases.cpp)\n"
        "target_include_directories(cases PRIVATE /cslam_ws/src/cslam/include)\n"
        "target_link_libraries(cases rclcpp::rclcpp)\n"
    )
    python = (
        "import json\n"
        "from rclpy.qos import DurabilityPolicy, QoSProfile\n"
        "from cslam import mesh_topics as m\n"
        "legacy = QoSProfile(depth=1000, durability=DurabilityPolicy.TRANSIENT_LOCAL)\n"
        "assert m.mesh_qos(legacy, False) is legacy\n"
        "enabled = m.mesh_qos(legacy, True)\n"
        "assert enabled.durability == DurabilityPolicy.VOLATILE\n"
        "assert (enabled.depth, enabled.reliability, enabled.history) == "
        "(legacy.depth, legacy.reliability, legacy.history)\n"
        "cases = json.load(open('/mesh/tests/mesh_topic_cases.json'))\n"
        "count = 0\n"
        "for c in cases['publish']:\n"
        "    if c['expected'] is not None:\n"
        "        assert m.mesh_publish_topic(c['local_robot'], c['logical_topic'], "
        "c['enabled']) == c['expected'], c; count += 1\n"
        "for c in cases['receive']:\n"
        "    if c['expected'] is not None:\n"
        "        assert m.mesh_receive_topic(c['local_robot'], c['source_robot'], "
        "c['logical_topic'], c['enabled']) == c['expected'], c; count += 1\n"
        "print('python cases', count)\n"
    )
    (tmp_path / "cases.py").write_text(python)
    result = run_in_peer_image(
        "cmake -S /cases -B /tmp/cases >/dev/null && cmake --build /tmp/cases "
        ">/dev/null && /tmp/cases/cases && python3 /cases/cases.py",
        (tmp_path, "/cases"),
    )
    assert result.returncode == 0, result.stdout + result.stderr
    assert f"cpp cases {len(lines) + 2}" in result.stdout
    assert "python cases" in result.stdout


def probe_graph(mesh_enabled):
    result = run_in_peer_image(
        "python3 /mesh/tests/check_mesh_endpoints.py --graph --robots 2 --robot 0 "
        f"--mesh-topics {str(mesh_enabled).lower()}",
        timeout=240,
    )
    assert result.returncode == 0, result.stdout[-4000:] + result.stderr[-4000:]
    return json.loads(result.stdout)["endpoints"]


def split(endpoints):
    topics = sorted((e["node"], e["kind"], e["topic"], e["type"]) for e in endpoints)
    qos = sorted(
        (e["node"], e["kind"], e["topic"], e["durability"], e["reliability"])
        for e in endpoints
    )
    return topics, qos


@pytest.mark.docker
def test_disabled_keeps_legacy_topics_and_qos():
    legacy = json.loads(LEGACY_GRAPH.read_text())
    legacy_topics, legacy_qos = split(legacy["endpoints"])
    actual_topics, actual_qos = split(probe_graph(False))
    assert actual_topics == legacy_topics
    assert actual_qos == legacy_qos


@pytest.mark.docker
def test_enabled_uses_directional_volatile_topics(checker):
    legacy = json.loads(LEGACY_GRAPH.read_text())
    manifest = checker.load_manifest(MANIFEST)
    expected = checker.mesh_graph(
        legacy["endpoints"], manifest, legacy["robot"], legacy["robots"]
    )
    actual = probe_graph(True)
    expected_topics, expected_qos = split(expected)
    actual_topics, actual_qos = split(actual)
    assert actual_topics == expected_topics
    assert actual_qos == expected_qos
    peer_topics = {
        (entry["message_type"], entry["logical_topic"])
        for entry in manifest["endpoints"]
        if entry["scope"] == "peer"
    }
    for endpoint in actual:
        template = re.sub(r"^/r\d+/", "/r{N}/", endpoint["topic"])
        assert (endpoint["type"], template) not in peer_topics, endpoint
        if endpoint["topic"].startswith("/swarmdeck/mesh/"):
            assert endpoint["durability"] == "volatile", endpoint
    assert any(e["topic"].startswith("/swarmdeck/mesh/tx/robot_0/") for e in actual)
    assert any(
        e["topic"].startswith("/swarmdeck/mesh/rx/robot_0/robot_1/") for e in actual
    )
