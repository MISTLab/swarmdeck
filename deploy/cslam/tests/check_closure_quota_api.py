"""Run in the built C-SLAM image after sourcing /cslam_ws/install/setup.bash.

Exercises the patched admission block with the real upstream selector, not a
fake edge-key API. No ROS graph, network, simulator, or persistent writes.
"""

import ast
from pathlib import Path
import textwrap
from types import SimpleNamespace as NS

from cslam.algebraic_connectivity_maximization import (
    AlgebraicConnectivityMaximization,
    EdgeInterRobot,
)
from cslam.closure_quota import ClosureQuota
from cslam.epoch_fence import EpochFence
from cslam_common_interfaces.msg import KeyframeOdom


def main():
    root = Path("/cslam_ws/src/cslam/cslam")
    detector = (root / "global_descriptor_loop_closure_detection.py").read_text()
    lidar = (root / "lidar_handler_node.py").read_text()
    start = detector.index("            # Do not permanently")
    end = detector.index("            selection = admitted", start) + len(
        "            selection = admitted"
    )
    admission = textwrap.dedent(detector[start:end])
    now = [0.0]
    quota = ClosureQuota(2, 300, 30, clock=lambda: now[0])
    selector = AlgebraicConnectivityMaximization(
        robot_id=0,
        max_nb_robots=2,
        extra_params={
            "frontend.enable_sparsification": False,
            "evaluation.enable_sparsification_comparison": False,
        },
    )
    edges = [EdgeInterRobot(0, k, 1, k + 10, 1.0 - k * 0.1) for k in range(4)]
    for edge in edges:
        selector.add_candidate_edge(edge)
        assert selector.edge_key(edge) == (
            0,
            edge.robot0_keyframe_id,
            1,
            edge.robot1_keyframe_id,
        )
        assert selector.candidate_edges[selector.edge_key(edge)] == edge
    logs = []
    obj = NS(
        node=NS(get_logger=lambda: NS(info=logs.append)),
        closure_quota=quota,
        lcm=NS(
            candidate_selector=selector, select_candidates=selector.select_candidates
        ),
        params={"frontend.inter_robot_loop_closure_budget": 5, "robot_id": 0},
    )
    scope = {"self": obj, "neighbors_is_in_range": {0: True, 1: True}}
    exec(admission, scope)
    assert len(scope["selection"]) == 2
    assert len(logs) == 2 and all("broker=0" in line for line in logs)
    assert len(selector.candidate_edges) == 2
    assert len(selector.already_considered_matches) == 2
    assert not set(selector.candidate_edges) & selector.already_considered_matches
    exec(admission, scope)
    assert scope["selection"] == [] and len(selector.candidate_edges) == 2
    now[0] = 300
    exec(admission, scope)
    assert len(scope["selection"]) == 2 and not selector.candidate_edges

    # Wire ids originate from the same capture counter used for descriptor ids.
    assert "msg_odom.id = self.nb_local_keyframes" in lidar
    assert "msg_pointcloud.id = self.nb_local_keyframes" in lidar
    assert "self.add_global_descriptor_to_map(embedding, msg.id)" in detector
    assert 'KeyframeOdom, "cslam/keyframe_odom", 100' in lidar
    assert "KeyframeOdom, 'cslam/keyframe_odom', self.quota_odometry" in detector
    callback = next(
        node
        for node in ast.walk(ast.parse(detector))
        if isinstance(node, ast.FunctionDef) and node.name == "quota_odometry"
    )
    namespace = {}
    exec(
        compile(
            ast.Module(body=[callback], type_ignores=[]), "<quota_odometry>", "exec"
        ),
        namespace,
    )
    epochs = EpochFence("quota-api-test", 0, 2, 2)
    msg = epochs.stamp(KeyframeOdom())
    msg.id = edges[0].robot0_keyframe_id
    msg.odom.pose.pose.position.x = 42.0
    namespace["quota_odometry"](
        NS(epochs=epochs, closure_quota=quota, params={"robot_id": 0}), msg
    )
    assert quota.positions[(0, msg.id)] == (42.0, 0.0, 0.0)
    print(
        "PASS: real selector 4-tuple keys, overflow/defer/renewal, considered matches, KeyframeOdom.id and topic"
    )


if __name__ == "__main__":
    main()
