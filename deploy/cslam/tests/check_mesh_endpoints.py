#!/usr/bin/env python3
"""Audit Swarm-SLAM's ROS endpoints against deploy/cslam/mesh_endpoints.json.

Static audit (the C-SLAM image build runs this and fails on any error):

    check_mesh_endpoints.py --source /cslam_ws/src/cslam --manifest mesh_endpoints.json

Every ``create_publisher`` / ``create_subscription`` in the patched C++ and
Python sources must match a manifest entry by message type and logical topic.
A ``peer`` endpoint must pass its topic through ``mesh_publish_topic`` (a
publisher) or ``mesh_receive_topic`` (a subscription) inline, and wrap a
transient-local legacy QoS in ``mesh_qos``; ``local`` and ``operator``
endpoints must not use the helpers. Errors are reported as ``file:line``.
Prints a JSON summary on success.

Live graph (inside the C-SLAM image, ``--network none``):

    check_mesh_endpoints.py --graph --robots 2 --robot 0 --mesh-topics false

starts the three C-SLAM nodes of one peer as ``peer.launch.py`` configures
them and prints every endpoint they open, with its durability and reliability.
"""

import argparse
import json
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import time

SOURCE_SUFFIXES = {".py", ".cpp", ".h", ".hpp"}
SKIPPED_DIRECTORIES = {
    "tests",
    "test",
    "build",
    "install",
    "log",
    "models",
    "__pycache__",
}
HELPER_FILES = {"mesh_topics.py", "mesh_topics.h"}
SCOPES = {"local", "operator", "peer"}
OWNER_SHAPES = {
    "peer": {("any", ("any",)), ("robot_N", ("any",)), ("any", ("robot_N",))},
    "local": {("robot_N", ("robot_N",))},
    "operator": {("robot_N", ("operator",))},
}
CALL = re.compile(r"\bcreate_(publisher|subscription)\b\s*")
CPP_TO_STRING = re.compile(r"^(?:std::)?to_string\(.*\)$")
PY_STR = re.compile(r"^str\(.*\)$")
HELPER = re.compile(
    r"^(?:cslam::)?(?:mesh_topics\.)?mesh_(publish|receive)_topic\((.*)\)$", re.S
)
MESH_QOS = re.compile(r"^(?:cslam::)?(?:mesh_topics\.)?mesh_qos\((.*)\)$", re.S)
ROBOT_PREFIX = re.compile(r"^/r(\d+)/")
# The helpers' switch must be the runtime swarmdeck.mesh_topics value.
CONSTANT_SWITCHES = {"true", "false", "True", "False", "0", "1"}


class AuditError(Exception):
    pass


# ------------------------------------------------------------------ manifest


def load_manifest(path):
    manifest = json.loads(Path(path).read_text())
    seen = set()
    for entry in manifest["endpoints"]:
        key = (entry["message_type"], entry["logical_topic"])
        if key in seen:
            raise ValueError(f"duplicate manifest entry {key}")
        seen.add(key)
        if entry["scope"] not in SCOPES:
            raise ValueError(f"{key}: unknown scope {entry['scope']!r}")
        owners = (entry["publisher_owner"], tuple(entry["subscriber_owners"]))
        if owners not in OWNER_SHAPES[entry["scope"]]:
            raise ValueError(
                f"{key}: owners {owners} do not fit scope {entry['scope']}"
            )
        if not entry["logical_topic"].startswith("/"):
            raise ValueError(f"{key}: logical topics are absolute")
        if entry["channel"] != entry["logical_topic"][1:].replace("/", "_"):
            raise ValueError(
                f"{key}: channel {entry['channel']!r} is not the mesh channel"
            )
        qos = entry["qos"]
        if qos["durability"] not in {"volatile", "transient_local"} or qos[
            "reliability"
        ] not in {"reliable", "best_effort"}:
            raise ValueError(f"{key}: invalid qos {qos}")
    return manifest


# ------------------------------------------------------------------- parsing


def matching(text, start, opening, closing):
    """Index just past the bracket closing ``text[start]``, skipping strings."""
    depth = 0
    index = start
    quote = None
    while index < len(text):
        char = text[index]
        if quote:
            if char == "\\":
                index += 2
                continue
            if char == quote:
                quote = None
        elif char in "\"'":
            quote = char
        elif char == opening:
            depth += 1
        elif char == closing:
            depth -= 1
            if depth == 0:
                return index + 1
        index += 1
    raise AuditError("unbalanced call")


def split_top_level(text, separator):
    parts, depth, quote, current = [], 0, None, []
    index = 0
    while index < len(text):
        char = text[index]
        if quote:
            current.append(char)
            if char == "\\" and index + 1 < len(text):
                current.append(text[index + 1])
                index += 2
                continue
            if char == quote:
                quote = None
        elif char in "\"'":
            quote = char
            current.append(char)
        elif char in "([{":
            depth += 1
            current.append(char)
        elif char in ")]}":
            depth -= 1
            current.append(char)
        elif char == separator and depth == 0:
            parts.append("".join(current).strip())
            current = []
        else:
            current.append(char)
        index += 1
    tail = "".join(current).strip()
    if tail:
        parts.append(tail)
    return parts


def without_comment(line, python):
    """``line`` up to a ``#`` (Python) or ``//`` (C++) comment outside strings."""
    marker = "#" if python else "//"
    quote = None
    index = 0
    while index < len(line):
        char = line[index]
        if quote:
            if char == "\\":
                index += 1
            elif char == quote:
                quote = None
        elif char in "\"'":
            quote = char
        elif line.startswith(marker, index):
            return line[:index]
        index += 1
    return line


def arguments(text, python):
    """Top-level arguments of a call's parenthesized text, comments removed."""
    text = "\n".join(without_comment(line, python) for line in text.splitlines())
    return [re.sub(r"\s+", " ", arg) for arg in split_top_level(text, ",")]


def literal(part):
    match = re.fullmatch(r"(f?)(['\"])(.*)\2", part, re.S)
    if not match:
        return None
    value = match.group(3)
    if match.group(1):
        value = re.sub(r"\{[^}]*\}", "{N}", value)
    return value


def logical_topic(expression, manifest):
    """The normalized logical topic of a topic expression, or None."""
    key = expression.replace(" ", "")
    expressions = {
        source.replace(" ", ""): topic
        for source, topic in manifest.get("topic_expressions", {}).items()
    }
    if key in expressions:
        return expressions[key]
    pieces = []
    for part in split_top_level(expression, "+"):
        value = literal(part)
        if value is None and (CPP_TO_STRING.match(part) or PY_STR.match(part)):
            value = "{N}"
        if value is None:
            return None
        pieces.append(value)
    topic = "".join(pieces)
    if not topic:
        return None
    if not topic.startswith("/"):
        topic = "/r{N}/" + topic
    return ROBOT_PREFIX.sub("/r{N}/", topic)


def qos_profile(expression):
    """(qos dict, wrapped in mesh_qos) of a QoS expression, or (None, _)."""
    wrapped = False
    match = MESH_QOS.match(expression)
    if match:
        wrapped = True
        inner = split_top_level(match.group(1), ",")
        if len(inner) != 2:
            return None, wrapped
        expression = inner[0]
    expression = expression.strip()
    if re.fullmatch(r"\d+", expression):
        return {
            "depth": int(expression),
            "durability": "volatile",
            "reliability": "reliable",
        }, wrapped
    match = re.fullmatch(
        r"rclcpp::QoS\((\d+)\)((?:\.\w+\(\))*)", expression.replace(" ", "")
    )
    if match:
        qos = {
            "depth": int(match.group(1)),
            "durability": "volatile",
            "reliability": "reliable",
        }
        for call in re.findall(r"\.(\w+)\(\)", match.group(2)):
            if call == "transient_local":
                qos["durability"] = "transient_local"
            elif call == "durability_volatile":
                qos["durability"] = "volatile"
            elif call == "reliable":
                qos["reliability"] = "reliable"
            elif call == "best_effort":
                qos["reliability"] = "best_effort"
            else:
                return None, wrapped
        return qos, wrapped
    match = re.fullmatch(r"QoSProfile\((.*)\)", expression, re.S)
    if match:
        qos = {"depth": None, "durability": "volatile", "reliability": "reliable"}
        for argument in split_top_level(match.group(1), ","):
            name, _, value = (item.strip() for item in argument.partition("="))
            if name == "depth" and value.isdigit():
                qos["depth"] = int(value)
            elif name == "durability" and value.endswith(".TRANSIENT_LOCAL"):
                qos["durability"] = "transient_local"
            elif name == "durability" and value.endswith(".VOLATILE"):
                qos["durability"] = "volatile"
            elif name == "reliability" and value.endswith(".BEST_EFFORT"):
                qos["reliability"] = "best_effort"
            elif name == "reliability" and value.endswith(".RELIABLE"):
                qos["reliability"] = "reliable"
            elif name != "history":
                return None, wrapped
        return qos, wrapped
    return None, wrapped


def python_message_types(text):
    types = {}
    for package, names in re.findall(
        r"^\s*from\s+([\w\.]+)\.msg\s+import\s+(\([^)]*\)|[^\n]+)", text, re.M
    ):
        for name in names.strip("()").replace("\n", " ").split(","):
            name = name.strip()
            if not name:
                continue
            original, _, alias = name.partition(" as ")
            types[(alias or original).strip()] = f"{package}/msg/{original.strip()}"
    return types


def sites(root):
    """Every endpoint creation under ``root`` as dicts."""
    root = Path(root)
    found = []
    files = 0
    for path in sorted(root.rglob("*")):
        relative = path.relative_to(root)
        if (
            path.suffix not in SOURCE_SUFFIXES
            or not path.is_file()
            or path.name in HELPER_FILES
            or SKIPPED_DIRECTORIES & set(relative.parts[:-1])
        ):
            continue
        files += 1
        text = path.read_text(errors="replace")
        python = path.suffix == ".py"
        message_types = python_message_types(text) if python else {}
        for match in CALL.finditer(text):
            line = text.count("\n", 0, match.start()) + 1
            line_text = text.splitlines()[line - 1].strip()
            if line_text.startswith(("#", "//", "*")):
                continue
            site = {"file": str(relative), "line": line, "kind": match.group(1)}
            found.append(site)
            index = match.end()
            try:
                if not python:
                    if text[index] != "<":
                        raise AuditError("C++ endpoint without a message type")
                    end = matching(text, index, "<", ">")
                    site["message_type"] = re.sub(
                        r"\s+", "", text[index + 1 : end - 1]
                    ).replace("::", "/")
                    index = end
                    while text[index].isspace():
                        index += 1
                if text[index] != "(":
                    raise AuditError("unparsed endpoint call")
                end = matching(text, index, "(", ")")
                args = arguments(text[index + 1 : end - 1], python)
                if python:
                    name = args[0]
                    if name not in message_types:
                        raise AuditError(
                            f"message type {name} is not imported from a msg package"
                        )
                    site["message_type"] = message_types[name]
                    keywords = {
                        arg.partition("=")[0].strip(): arg.partition("=")[2].strip()
                        for arg in args
                        if re.match(r"^\w+\s*=", arg)
                    }
                    positional = [arg for arg in args if not re.match(r"^\w+\s*=", arg)]
                    site["topic_expression"] = positional[1]
                    qos_index = 2 if site["kind"] == "publisher" else 3
                    site["qos_expression"] = keywords.get(
                        "qos_profile",
                        positional[qos_index] if len(positional) > qos_index else "",
                    )
                else:
                    site["topic_expression"] = args[0]
                    site["qos_expression"] = args[1]
            except (AuditError, IndexError) as error:
                site["error"] = str(error) or "unparsed endpoint call"
    return found, files


# --------------------------------------------------------------------- audit


def audit(root, manifest, require_all=True):
    """(errors, summary) for the sources under ``root``."""
    entries = {
        (entry["message_type"], entry["logical_topic"]): entry
        for entry in manifest["endpoints"]
    }
    errors = []
    matched = set()
    peer = through_helper = 0
    found, files = sites(root)
    for site in found:
        where = f"{site['file']}:{site['line']}"
        if "error" in site:
            errors.append(f"{where}: {site['error']}")
            continue
        expression = site["topic_expression"]
        helper = HELPER.match(expression)
        if helper:
            helper_args = split_top_level(helper.group(2), ",")
            position = 1 if helper.group(1) == "publish" else 2
            if len(helper_args) != position + 2:
                errors.append(f"{where}: malformed mesh_{helper.group(1)}_topic call")
                continue
            if helper_args[-1] in CONSTANT_SWITCHES:
                errors.append(
                    f"{where}: mesh helper switch is the constant {helper_args[-1]}"
                )
                continue
            expression = helper_args[position]
        topic = logical_topic(expression, manifest)
        if topic is None:
            errors.append(f"{where}: unresolved topic expression {expression!r}")
            continue
        key = (site["message_type"], topic)
        entry = entries.get(key)
        if entry is None:
            errors.append(
                f"{where}: unknown endpoint {site['kind']} {site['message_type']} on {topic}"
            )
            continue
        matched.add(key)
        qos, wrapped = qos_profile(site["qos_expression"])
        if qos is None:
            errors.append(f"{where}: unrecognized QoS {site['qos_expression']!r}")
            continue
        expected = entry["qos"]
        if (qos["durability"], qos["reliability"]) != (
            expected["durability"],
            expected["reliability"],
        ) or (site["kind"] == "publisher" and qos["depth"] != expected["depth"]):
            errors.append(
                f"{where}: legacy QoS {qos} differs from the manifest {expected}"
            )
        if entry["scope"] == "peer":
            peer += 1
            wanted = "publish" if site["kind"] == "publisher" else "receive"
            if not helper or helper.group(1) != wanted:
                errors.append(
                    f"{where}: peer endpoint {topic} must use the mesh helper "
                    f"mesh_{wanted}_topic"
                )
                continue
            if qos["durability"] == "transient_local" and not wrapped:
                errors.append(
                    f"{where}: transient-local peer endpoint {topic} must use mesh_qos"
                )
                continue
            through_helper += 1
        elif helper or wrapped:
            errors.append(
                f"{where}: {entry['scope']} endpoint {topic} must not use the mesh helper"
            )
    if require_all:
        for key in sorted(set(entries) - matched):
            errors.append(f"mesh_endpoints.json: entry {key} matches no endpoint")
    summary = {
        "files": files,
        "endpoints": len(found),
        "peer": peer,
        "through_helper": through_helper,
        "entries_matched": len(matched),
    }
    return errors, summary


# --------------------------------------------------------------------- graph


def mesh_graph(endpoints, manifest, robot, robots):
    """The graph ``endpoints`` (legacy) become with mesh topics enabled."""
    peers = {
        (entry["message_type"], entry["logical_topic"]): entry
        for entry in manifest["endpoints"]
        if entry["scope"] == "peer"
    }
    result = []
    for endpoint in endpoints:
        match = ROBOT_PREFIX.match(endpoint["topic"])
        template = ROBOT_PREFIX.sub("/r{N}/", endpoint["topic"])
        entry = peers.get((endpoint["type"], template))
        if entry is None:
            result.append(dict(endpoint))
            continue
        channel = endpoint["topic"][1:].replace("/", "_")
        changed = dict(endpoint, durability="volatile")
        if endpoint["kind"] == "publisher":
            result.append(
                dict(changed, topic=f"/swarmdeck/mesh/tx/robot_{robot}/{channel}")
            )
            continue
        if entry["publisher_owner"] == "robot_N":
            sources = [int(match.group(1))]
        else:
            sources = range(robots)
        for source in sources:
            result.append(
                dict(
                    changed,
                    topic=f"/swarmdeck/mesh/rx/robot_{robot}/robot_{source}/{channel}",
                )
            )
    return result


def probe_graph(robot, robots, mesh_topics, config, settle_s=4.0, timeout_s=150.0):
    import rclpy
    from rclpy.node import Node

    namespace = f"/r{robot}"
    state = tempfile.mkdtemp(prefix="mesh-endpoints-")
    common = [
        "--ros-args",
        "-r",
        f"__ns:={namespace}",
        "--params-file",
        config,
        "-p",
        f"robot_id:={robot}",
        "-p",
        f"max_nb_robots:={robots}",
        "-p",
        "swarmdeck.mission_id:=6f6afc5c-9a34-4eb4-8243-731629872d25",
        "-p",
        "swarmdeck.map_epoch:=1",
        "-p",
        f"swarmdeck.epoch_state_path:={state}/peer-epochs",
        "-p",
        f"swarmdeck.mesh_topics:={'true' if mesh_topics else 'false'}",
        "-p",
        f"frontend.odom_topic:=/r{robot}/normalized_odom",
        "-p",
        f"frontend.pointcloud_topic:=/r{robot}/normalized_cloud",
        "-p",
        "backend.enable_broadcast_tf_frames:=false",
        "-p",
        "visualization.enable:=false",
    ]
    processes = [
        subprocess.Popen(
            ["ros2", "run", "cslam", executable, *common],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        for executable in (
            "lidar_handler_node.py",
            "loop_closure_detection_node.py",
            "pose_graph_manager",
        )
    ]
    rclpy.init()
    probe = Node("mesh_endpoint_probe")
    try:
        deadline = time.monotonic() + timeout_s
        previous, stable_since = None, None
        while time.monotonic() < deadline:
            rclpy.spin_once(probe, timeout_sec=0.5)
            for process in processes:
                if process.poll() is not None:
                    raise RuntimeError(
                        f"{process.args[3]} exited with {process.returncode}"
                    )
            current = graph_endpoints(probe, namespace)
            nodes = {endpoint["node"] for endpoint in current}
            if current != previous or len(nodes) < 3:
                previous, stable_since = current, time.monotonic()
            elif time.monotonic() - stable_since >= settle_s:
                return current
        raise RuntimeError("the C-SLAM graph did not settle")
    finally:
        probe.destroy_node()
        rclpy.shutdown()
        for process in processes:
            process.terminate()
        for process in processes:
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                process.kill()


def graph_endpoints(probe, namespace):
    from rclpy.qos import DurabilityPolicy, ReliabilityPolicy

    infrastructure = {"/rosout", "/parameter_events"}
    endpoints = []
    for name, node_namespace in probe.get_node_names_and_namespaces():
        if node_namespace != namespace:
            continue
        for kind, by_node, info in (
            (
                "publisher",
                probe.get_publisher_names_and_types_by_node,
                probe.get_publishers_info_by_topic,
            ),
            (
                "subscription",
                probe.get_subscriber_names_and_types_by_node,
                probe.get_subscriptions_info_by_topic,
            ),
        ):
            for topic, _ in by_node(name, node_namespace):
                if topic in infrastructure:
                    continue
                for endpoint in info(topic):
                    if (endpoint.node_name, endpoint.node_namespace) != (
                        name,
                        node_namespace,
                    ):
                        continue
                    qos = endpoint.qos_profile
                    endpoints.append(
                        {
                            "node": name,
                            "kind": kind,
                            "topic": topic,
                            "type": endpoint.topic_type,
                            "durability": {
                                DurabilityPolicy.TRANSIENT_LOCAL: "transient_local",
                                DurabilityPolicy.VOLATILE: "volatile",
                            }.get(qos.durability, str(qos.durability)),
                            "reliability": {
                                ReliabilityPolicy.RELIABLE: "reliable",
                                ReliabilityPolicy.BEST_EFFORT: "best_effort",
                            }.get(qos.reliability, str(qos.reliability)),
                        }
                    )
    return sorted(endpoints, key=lambda e: tuple(e.values()))


# ---------------------------------------------------------------------- main


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--source", type=Path)
    parser.add_argument("--manifest", type=Path)
    parser.add_argument("--graph", action="store_true")
    parser.add_argument("--robot", type=int, default=0)
    parser.add_argument("--robots", type=int, default=2)
    parser.add_argument("--mesh-topics", choices=("true", "false"), default="false")
    parser.add_argument(
        "--config",
        default="/cslam_ws/install/swarmdeck_cslam/share/swarmdeck_cslam/config/cslam_lidar.yaml",
    )
    options = parser.parse_args(argv)
    if options.graph:
        endpoints = probe_graph(
            options.robot, options.robots, options.mesh_topics == "true", options.config
        )
        print(
            json.dumps(
                {
                    "robot": options.robot,
                    "robots": options.robots,
                    "endpoints": endpoints,
                },
                indent=1,
            )
        )
        return 0
    if options.source is None or options.manifest is None:
        parser.error("--source and --manifest are required without --graph")
    errors, summary = audit(options.source, load_manifest(options.manifest))
    for error in errors:
        print(error, file=sys.stderr)
    if errors:
        print(f"{len(errors)} C-SLAM mesh endpoint error(s)", file=sys.stderr)
        return 1
    print(json.dumps(summary))
    return 0


if __name__ == "__main__":
    sys.exit(main())
