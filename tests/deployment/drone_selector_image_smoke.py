"""Drone selector image smoke (exploration v2 phase 1b Task 7, C7a), run
inside an image.

Phase 1b Task 12 mounts this file at /tmp/smoke.py and runs

    python3 /tmp/smoke.py

in the MGG, sim and robot-ros2 images, with ROS and the image's MGG
workspace sourced and /app on PYTHONPATH. Every image must import the shared
adapters modules and the drone wire's MGG interfaces. An image that ships
adapters/peer_coordination.py must import it; an image that ships
deploy/mgg must launch a v2 drone planner on "v2" with its viewpoint
selector parameters. It prints one line per check and exits non-zero at the
first failure.
"""

import importlib.util
import os
import sys
from pathlib import Path

MISSION_ID = "6f6afc5c-9a34-4eb4-8243-731629872d25"
APP = Path("/app")


def check(name):
    def run(function):
        function()
        print(f"ok {name}", flush=True)
        return function

    return run


def check_shared_adapters():
    @check("adapters.exploration_architecture")
    def _():
        import adapters
        from adapters.exploration_architecture import exploration_architecture

        # C7a: a namespace package, never an adapters/__init__.py.
        assert getattr(adapters, "__file__", None) is None, adapters.__file__
        assert exploration_architecture({"exploration_architecture": "v2"}) == "v2"

    @check("adapters.ego_route")
    def _():
        from adapters.ego_route import lookahead_distance_m

        assert lookahead_distance_m(3.0) > 0.0

    @check("adapters.drone_config")
    def _():
        import adapters.drone_config  # noqa: F401


def check_drone_wire():
    @check("mgg_msgs.msg.LocalPlannerStatus")
    def _():
        from mgg_msgs.msg import LocalPlannerStatus

        status = LocalPlannerStatus()
        assert hasattr(status, "session_id") and hasattr(status, "request_id")

    @check("mgg_msgs.msg.IdentifiedPath")
    def _():
        from mgg_msgs.msg import IdentifiedPath

        path = IdentifiedPath()
        for field in ("poses", "session_id", "request_id", "goal_id", "continuation"):
            assert hasattr(path, field), field

    @check("mgg_msgs.srv.PciIdentifiedTrigger")
    def _():
        from mgg_msgs.srv import PciIdentifiedTrigger

        request = PciIdentifiedTrigger.Request()
        for field in ("session_id", "request_id", "continuation"):
            assert hasattr(request, field), field

    @check("mgg_msgs.srv.PlannerSrv.Request.continuation")
    def _():
        from mgg_msgs.srv import PlannerSrv

        assert hasattr(PlannerSrv.Request(), "continuation")


def check_peer_coordination():
    @check("adapters.peer_coordination")
    def _():
        import adapters.peer_coordination  # noqa: F401


def check_drone_planner_v2():
    @check("mgg fleet.launch.py v2: the drone's planner runs the selector")
    def _():
        import launch_ros.actions

        planners = []

        class RecordingNode(launch_ros.actions.Node):
            def __init__(self, **kwargs):
                if kwargs.get("executable") == "mggplanner_node":
                    planners.append(kwargs)
                super().__init__(**kwargs)

        # fleet.launch.py loads robot.launch.py, which takes Node from here.
        launch_ros.actions.Node = RecordingNode
        os.environ["SWARMDECK_CONFIG"] = str(APP / "configs/5robot_subt_drone_v2.yaml")
        os.environ.setdefault("SWARMDECK_MISSION_ID", MISSION_ID)
        path = APP / "deploy/mgg/fleet.launch.py"
        spec = importlib.util.spec_from_file_location("smoke_selector_fleet", path)
        fleet = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(fleet)
        fleet.generate_launch_description()
        drones = [
            kwargs["parameters"][-1]
            for kwargs in planners
            if kwargs["parameters"][-1].get("RobotParams.type") == "kAerialRobot"
        ]
        assert len(drones) == 1, planners
        (drone,) = drones
        assert drone["exploration_architecture"] == "v2", drone
        assert drone["viewpoint_selector.dwell_clearance_m"] == 1.0, drone


def main():
    check_shared_adapters()
    check_drone_wire()
    if (APP / "adapters/peer_coordination.py").is_file():
        check_peer_coordination()
    if (APP / "deploy/mgg").is_dir():
        check_drone_planner_v2()
    print("drone selector image smoke passed", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
