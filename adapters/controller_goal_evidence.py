"""Optional exact FollowPath transport evidence; never changes goal dispatch."""

from __future__ import annotations
import copy
import os
import uuid


class ControllerGoalEvidence:
    def __init__(self, emit, convert, warn):
        self.emit, self.convert, self.warn = emit, convert, warn
        self.boot = uuid.uuid4().hex
        self.sequence = 0

    def _warn(self, message):
        try:
            self.warn(message)
        except Exception:
            pass  # Instrumentation must never alter action dispatch.

    def _emit(self, value):
        try:
            self.emit(value)
        except Exception as exc:
            self._warn(
                f"controller goal evidence incomplete: {type(exc).__name__}: {exc}"
            )

    def submitted(self, request, future, generation, local_path=None, error=None):
        """Snapshot before later route replacement; callback owns this immutable ID."""
        self.sequence += 1
        identity = f"{self.boot}:{self.sequence}"
        lineage = None
        if local_path is not None:
            lineage = {
                k: getattr(local_path, k)
                for k in ("session_id", "epoch", "sequence_id", "map_revision")
            }
        common = dict(submission_id=identity, generation=generation, lineage=lineage)
        try:
            request_fields = copy.deepcopy(self.convert(request))
        except Exception as exc:
            self._emit(
                dict(
                    kind="capture_error", **common, error=f"{type(exc).__name__}: {exc}"
                )
            )
            return
        self._emit(dict(kind="submission_attempt", **common, goal=request_fields))
        if error is not None:
            self._emit(
                dict(
                    kind="submission_error",
                    **common,
                    error=f"{type(error).__name__}: {error}",
                )
            )
            return

        def response(done):
            try:
                handle = done.result()
                self._emit(
                    dict(
                        kind="response",
                        **common,
                        accepted=bool(handle.accepted),
                        goal_uuid=[int(value) for value in handle.goal_id.uuid],
                    )
                )
            except Exception as exc:
                self._emit(
                    dict(
                        kind="response_error",
                        **common,
                        error=f"{type(exc).__name__}: {exc}",
                    )
                )

        try:
            future.add_done_callback(response)
        except Exception as exc:
            self._emit(
                dict(
                    kind="response_capture_error",
                    **common,
                    error=f"{type(exc).__name__}: {exc}",
                )
            )


def make_controller_goal_evidence(node, robot):
    if os.environ.get("SWARMDECK_RECORD_CONTROLLER_GOALS") != "1":
        return None
    import json
    from std_msgs.msg import String
    from rosidl_runtime_py.convert import message_to_ordereddict
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy

    # Bounded ROS history; sequence gaps/capture errors invalidate evidence.
    publisher = node.create_publisher(
        String,
        f"/{robot}/controller_goal_evidence",
        QoSProfile(
            depth=100,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        ),
    )

    def emit(row):
        row = {"robot": robot, **row}
        message = String()
        message.data = json.dumps(row, allow_nan=False, separators=(",", ":"))
        publisher.publish(message)

    return ControllerGoalEvidence(emit, message_to_ordereddict, node.get_logger().warn)


def record_controller_goal(
    bridge, request, future, generation, local_path=None, error=None
):
    recorder = getattr(bridge, "_controller_goal_evidence", None)
    if recorder is None:
        return
    try:
        recorder.submitted(request, future, generation, local_path, error)
    except Exception as exc:
        recorder._warn(
            f"controller goal evidence incomplete: {type(exc).__name__}: {exc}"
        )
