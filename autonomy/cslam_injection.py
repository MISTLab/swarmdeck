"""One-shot, epoch-fenced false-closure injection, exclusively for simulation.

Run inside the C-SLAM peer with --manifest - --simulation --confirm-injection ID.
A durable claim precedes publishing: a crash may lose an experiment, never replay
it. A transmit claim is NOT proof of delivery. See the phase-0 acceptance guide.
"""

from __future__ import annotations

import argparse
import copy
import hashlib
import json
import math
import os
from pathlib import Path
import sys
import time


def build_injected_closure(
    baseline: dict,
    translation_error_m: tuple[float, float, float],
    yaw_error_rad: float,
    experiment_id: str,
    *,
    registration_ns: int | None = None,
) -> dict:
    """Add translation in the measurement frame and pre-multiply its yaw.

    stamp_ns uses the simulated node clock, like real C-SLAM registrations,
    so later real closures do not sort before the injected edge merely because
    it used wall time. A missing or invalid clock fails closed; the baseline
    increment guard only applies after a positive integer clock is supplied.
    """
    if type(registration_ns) is not int or registration_ns <= 0:
        raise ValueError(
            "registration_ns must be a positive simulated nanosecond integer"
        )
    if not isinstance(experiment_id, str) or not experiment_id.strip():
        raise ValueError("experiment_id is required")
    if len(translation_error_m) != 3 or not all(
        math.isfinite(v) for v in (*translation_error_m, yaw_error_rad)
    ):
        raise ValueError("nonfinite perturbation")
    result = copy.deepcopy(baseline)
    transform = result["transform"]
    q = transform["rotation"]
    x, y, z, w = (q[k] for k in "xyzw")
    if not all(math.isfinite(v) for v in (x, y, z, w)) or not math.isclose(
        x * x + y * y + z * z + w * w, 1, abs_tol=1e-6
    ):
        raise ValueError("baseline quaternion is not normalized")
    c, s = math.cos(yaw_error_rad / 2), math.sin(yaw_error_rad / 2)
    transform["rotation"] = dict(
        x=c * x - s * y, y=c * y + s * x, z=c * z + s * w, w=c * w - s * z
    )
    for k, error in zip("xyz", translation_error_m):
        value = transform["translation"][k] + error
        if not math.isfinite(value):
            raise ValueError("nonfinite baseline translation")
        transform["translation"][k] = float(value)
    result["stamp_ns"] = max(registration_ns, baseline["stamp_ns"] + 1)
    if not 0 < result["stamp_ns"] < 2**64:
        raise ValueError("registration identity overflow")
    return result


def validate_injection(manifest, runtime, *, simulation, confirmation):
    if not simulation or confirmation != manifest["experiment_id"]:
        raise ValueError("explicit simulation confirmation required")
    if (
        manifest["capture_provider"] != "simulation"
        or runtime["capture_provider"] != "simulation"
        or runtime["use_sim_time"] is not True
        or runtime["mesh_topics"] is not True
    ):
        raise ValueError("requires live simulation provider and mesh configuration")
    baseline = manifest["baseline"]
    for key in ("mission_id", "robot_map_epochs"):
        if baseline[key] != manifest[key] or manifest[key] != runtime[key]:
            raise ValueError(f"mismatched {key}")
    epochs = runtime["robot_map_epochs"]
    if not epochs or any(type(e) is not int or not 0 <= e < 2**64 for e in epochs):
        raise ValueError("invalid epochs")
    for key in ("robot0_id", "robot1_id", "publisher_robot_id"):
        rid = baseline[key]
        if type(rid) is not int or not 0 <= rid < len(epochs):
            raise ValueError("invalid robot index")
    for key in ("robot0_keyframe_id", "robot1_keyframe_id"):
        if type(baseline[key]) is not int or not 0 <= baseline[key] < 2**32:
            raise ValueError("invalid keyframe index")
    if (
        baseline["robot0_id"] == baseline["robot1_id"]
        or baseline["success"] is not True
        or baseline["publisher_robot_id"] != runtime["publisher_robot_id"]
        or baseline["map_epoch"] != epochs[runtime["publisher_robot_id"]]
    ):
        raise ValueError("baseline is not a successful closure from this peer epoch")
    known = runtime.get("existing_closures")
    if known is None:
        raise ValueError("current-epoch closure evidence unavailable")
    pair = endpoint_pair(baseline)
    if pair in {tuple(sorted(map(tuple, endpoints))) for endpoints in known}:
        raise ValueError("endpoint pair already has a closure; C-SLAM deduplicates it")


def endpoint_pair(wire):
    return tuple(
        sorted(
            (
                (wire["robot0_id"], wire["robot0_keyframe_id"]),
                (wire["robot1_id"], wire["robot1_keyframe_id"]),
            )
        )
    )


def archived_closure_pairs(root, runtime):
    """Conservative solved-graph evidence; not an atomic unsolved-edge oracle."""
    known, available = set(), False
    for path in (Path(root) / "closure_records").rglob("*.json"):
        archive = json.loads(path.read_text())
        if (
            archive.get("mission_id") != runtime["mission_id"]
            or archive.get("robot_map_epochs") != runtime["robot_map_epochs"]
        ):
            continue
        available = True
        for record in archive["records"]:
            known.add(tuple(sorted((tuple(record["from"]), tuple(record["to"])))))
    if not available:
        raise ValueError("current-epoch closure evidence unavailable")
    return known


def claim_path(directory, manifest):
    identity = json.dumps([manifest["mission_id"], manifest["experiment_id"]])
    return Path(directory) / (hashlib.sha256(identity.encode()).hexdigest() + ".json")


def inject_once(manifest, runtime, publish, directory, *, simulation, confirmation):
    """Return the claimed wire message, or None when already claimed.

    Validation also runs on repeated attempts. An O_EXCL claim fences concurrent
    CLI processes and is retained even if publication fails.
    """
    validate_injection(
        manifest, runtime, simulation=simulation, confirmation=confirmation
    )
    message = build_injected_closure(
        manifest["baseline"],
        manifest["translation_error_m"],
        manifest["yaw_error_rad"],
        manifest["experiment_id"],
        registration_ns=runtime.get("registration_ns"),
    )
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    path = claim_path(directory, manifest)
    try:
        fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    except FileExistsError:
        return None
    with os.fdopen(fd, "w") as stream:
        json.dump(dict(manifest=manifest, wire=message), stream, allow_nan=False)
        stream.flush()
        os.fsync(stream.fileno())
    fd = os.open(directory, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)
    try:
        from cslam.mesh_topics import mesh_publish_topic
    except ModuleNotFoundError:
        from deploy.cslam.mesh_topics import mesh_publish_topic

    topic = mesh_publish_topic(
        runtime["publisher_robot_id"], "/cslam/inter_robot_loop_closure", True
    )
    publish(topic, message)
    return message


def matches_injected_closure(message, wire):
    """A sim-clock tick can identify different endpoint pairs; do not borrow rx."""
    return wire is not None and all(
        getattr(message, field) == wire[field]
        for field in (
            "stamp_ns",
            "robot0_id",
            "robot0_keyframe_id",
            "robot1_id",
            "robot1_keyframe_id",
        )
    )


def _live_runtime(node, environment):
    """Read the running bridge's parameters, not manifest-supplied safety flags."""
    import rclpy
    from rclpy.parameter import parameter_value_to_python
    from rcl_interfaces.srv import GetParameters

    index = int(environment["SWARMDECK_PEER_INDEX"])
    names = json.loads(environment["SWARMDECK_PEER_NAMES"])
    if names[index] != f"robot_{index}":
        raise ValueError("mesh robot names must match peer indices")
    keys = [
        "capture_provider",
        "use_sim_time",
        "swarmdeck.mesh_topics",
        "mission_id",
        "map_epoch",
    ]
    client = node.create_client(
        GetParameters, f"/r{index}/onboard_mapper/get_parameters"
    )
    try:
        if not client.wait_for_service(timeout_sec=5):
            raise ValueError("live peer configuration unavailable")
        future = client.call_async(GetParameters.Request(names=keys))
        rclpy.spin_until_future_complete(node, future, timeout_sec=5)
        if not future.done() or future.result() is None:
            raise ValueError("live peer configuration timed out")
        params = dict(
            zip(keys, [parameter_value_to_python(v) for v in future.result().values])
        )
    finally:
        node.destroy_client(client)
    if (
        environment.get("SWARMDECK_CAPTURE_PROVIDER") != "simulation"
        or environment.get("SWARMDECK_USE_SIM_TIME") != "true"
        or environment.get("SWARMDECK_EXPLORATION_ARCHITECTURE") != "v2"
        or environment["SWARMDECK_MISSION_ID"] != params["mission_id"]
    ):
        raise ValueError("peer environment/config mismatch")
    root = (
        Path(environment.get("SWARMDECK_MAP_STORE", "/maps"))
        / params["mission_id"]
        / names[index]
    )
    epochs = json.loads((root / "peer-epochs.lidar.json").read_text())
    if (
        epochs["mission_id"] != params["mission_id"]
        or epochs["robot_id"] != index
        or len(epochs["robot_map_epochs"]) != len(names)
        or epochs["robot_map_epochs"][index] != params["map_epoch"]
    ):
        raise ValueError("live epoch file/config mismatch")
    return (
        dict(
            capture_provider=params["capture_provider"],
            use_sim_time=params["use_sim_time"],
            mesh_topics=params["swarmdeck.mesh_topics"],
            mission_id=params["mission_id"],
            robot_map_epochs=epochs["robot_map_epochs"],
            publisher_robot_id=index,
        ),
        root,
    )


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", required=True, choices=["-"])
    parser.add_argument("--simulation", action="store_true")
    parser.add_argument("--confirm-injection", required=True)
    args = parser.parse_args(argv)
    manifest = json.load(sys.stdin)
    import rclpy
    from rclpy.parameter import Parameter
    from cslam_common_interfaces.msg import InterRobotLoopClosure
    from rosidl_runtime_py.set_message import set_message_fields
    from cslam.mesh_topics import mesh_publish_topic, mesh_receive_topic

    rclpy.init()
    node = rclpy.create_node(
        "false_closure_injection",
        parameter_overrides=[Parameter("use_sim_time", value=True)],
    )
    try:
        runtime, root = _live_runtime(node, os.environ)
        runtime["existing_closures"] = archived_closure_pairs(root, runtime)
        validate_injection(
            manifest,
            runtime,
            simulation=args.simulation,
            confirmation=args.confirm_injection,
        )
        index = runtime["publisher_robot_id"]
        topic = mesh_publish_topic(index, "/cslam/inter_robot_loop_closure", True)
        publisher = node.create_publisher(InterRobotLoopClosure, topic, 10)
        wire = None
        receipt = None
        observed = set()

        def received(message):
            nonlocal receipt
            if (
                message.mission_id != runtime["mission_id"]
                or list(message.robot_map_epochs) != runtime["robot_map_epochs"]
            ):
                return
            if message.success:
                observed.add(
                    tuple(
                        sorted(
                            (
                                (message.robot0_id, message.robot0_keyframe_id),
                                (message.robot1_id, message.robot1_keyframe_id),
                            )
                        )
                    )
                )
            # Own rx is relay-delivered too; tx alone never reaches this callback.
            if receipt is not None or not matches_injected_closure(message, wire):
                return
            now = node.get_clock().now().nanoseconds / 1e9
            receipt = dict(
                experiment_id=manifest["experiment_id"],
                mission_id=runtime["mission_id"],
                robot_map_epochs=runtime["robot_map_epochs"],
                stamp_ns=message.stamp_ns,
                sim_s=now if now > 0 else None,
                solution_order=None,
                recipient=f"robot_{index}",
                evidence="mesh_rx",
            )
            destination = claim_path(root / "injection_receipts", manifest)
            destination.parent.mkdir(parents=True, exist_ok=True)
            with destination.open("x") as stream:
                json.dump(receipt, stream, allow_nan=False)

        for source in range(len(runtime["robot_map_epochs"])):
            node.create_subscription(
                InterRobotLoopClosure,
                mesh_receive_topic(
                    index, source, "/cslam/inter_robot_loop_closure", True
                ),
                received,
                10,
            )
        deadline = time.monotonic() + 5
        while publisher.get_subscription_count() == 0 and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if publisher.get_subscription_count() == 0:
            raise ValueError("mesh relay unavailable")
        # Re-read epoch/config and solved-graph evidence after discovery.
        runtime, root = _live_runtime(node, os.environ)
        runtime["existing_closures"] = archived_closure_pairs(root, runtime) | observed

        def publish(actual_topic, payload):
            nonlocal wire
            if actual_topic != topic:
                raise ValueError("publisher identity changed")
            wire = payload
            msg = InterRobotLoopClosure()
            set_message_fields(msg, payload)
            publisher.publish(msg)

        runtime["registration_ns"] = node.get_clock().now().nanoseconds
        result = inject_once(
            manifest,
            runtime,
            publish,
            root / "injection_claims",
            simulation=args.simulation,
            confirmation=args.confirm_injection,
        )
        if result is None:
            print("experiment already claimed; no publication", file=sys.stderr)
            return 2
        deadline = time.monotonic() + 5
        while receipt is None and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        print(json.dumps(dict(claimed=True, receipt=receipt)))
        return 0 if receipt is not None else 3
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
