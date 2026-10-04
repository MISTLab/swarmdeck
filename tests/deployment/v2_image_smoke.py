"""Exploration v2 image smoke (phase 1a Task 7, C7/C7a), run inside an image.

tests/deployment/test_v2_images.py mounts this file at /tmp/smoke.py and runs

    python3 /tmp/smoke.py <mgg|sim|robot-ros2|nav2>

with ROS and the image's workspaces sourced and its shared root (/app, or
/opt/swarmdeck_shared on the Nav2 image) on PYTHONPATH. It imports the
modules each image needs, loads the image's launch descriptions with the v2
switch on and, where Nav2 runs, loads the MPPI and costmap plugin libraries.
It prints one line per check and exits non-zero at the first failure.
"""

import ctypes
import importlib.util
import os
import sys
import tempfile
import xml.etree.ElementTree as ElementTree
from pathlib import Path

ROLES = ("mgg", "sim", "robot-ros2", "nav2")
MISSION_ID = "6f6afc5c-9a34-4eb4-8243-731629872d25"


def check(name):
    def run(function):
        function()
        print(f"ok {name}", flush=True)
        return function

    return run


def load(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def context(**configurations):
    from launch import LaunchContext

    result = LaunchContext()
    result.launch_configurations.update(configurations)
    return result


def perform(value, launch_context):
    from launch.utilities import normalize_to_list_of_substitutions
    from launch.utilities import perform_substitutions

    if isinstance(value, str):
        return value
    return perform_substitutions(
        launch_context, normalize_to_list_of_substitutions(value)
    )


def nodes(entities):
    from launch_ros.actions import Node

    return [entity for entity in entities if isinstance(entity, Node)]


def plugin_library(class_type):
    """The shared library pluginlib loads `class_type` from, found through
    the ament index of every sourced prefix."""
    for prefix in os.environ.get("AMENT_PREFIX_PATH", "").split(os.pathsep):
        index = Path(prefix) / "share/ament_index/resource_index"
        for marker in index.glob("*__pluginlib__plugin/*"):
            for line in marker.read_text().split():
                description = Path(prefix) / line
                if not description.is_file():
                    continue
                root = ElementTree.parse(description).getroot()
                libraries = [root] if root.tag == "library" else root.iter("library")
                for library in libraries:
                    if any(
                        c.get("type") == class_type or c.get("name") == class_type
                        for c in library.iter("class")
                    ):
                        name = library.get("path").rsplit("/", 1)[-1]
                        return Path(prefix) / "lib" / f"lib{name}.so"
    raise AssertionError(f"no pluginlib description declares {class_type}")


def check_imports(role):
    @check("adapters.exploration_architecture")
    def _():
        import adapters
        from adapters.exploration_architecture import exploration_architecture

        # C7a: a namespace package, never an adapters/__init__.py.
        assert getattr(adapters, "__file__", None) is None, adapters.__file__
        assert exploration_architecture({"exploration_architecture": "v2"}) == "v2"
        assert exploration_architecture() == "legacy"

    if role in ("mgg", "sim", "robot-ros2"):

        @check("adapters.drone_config")
        def _():
            import adapters.drone_config  # noqa: F401

        @check("mgg_msgs.msg.LocalPlannerStatus")
        def _():
            from mgg_msgs.msg import LocalPlannerStatus

            status = LocalPlannerStatus()
            assert hasattr(status, "session_id") and hasattr(status, "request_id")

    if role in ("sim", "robot-ros2"):

        @check("adapters.peer_coordination")
        def _():
            import adapters.peer_coordination  # noqa: F401


def check_mgg():
    @check("mgg fleet.launch.py v2: four ground local planners")
    def _():
        from ament_index_python.packages import get_package_prefix

        os.environ["SWARMDECK_CONFIG"] = "/app/configs/5robot_subt_drone_v2.yaml"
        os.environ.setdefault("SWARMDECK_MISSION_ID", MISSION_ID)
        fleet = load("/app/deploy/mgg/fleet.launch.py", "smoke_mgg_fleet")
        launch_context = context()
        executables = [
            perform(node.node_executable, launch_context)
            for node in nodes(fleet.generate_launch_description().entities)
        ]
        assert executables.count("mggplanner_node") == 5, executables
        assert executables.count("mgg_local_planner_node") == 4, executables
        binary = Path(get_package_prefix("mgg_ros")) / "lib/mgg_ros"
        assert os.access(binary / "mgg_local_planner_node", os.X_OK)


def check_nav2_plugins():
    for class_type in (
        "nav2_mppi_controller::MPPIController",
        "mppi::critics::CostCritic",
        "nav2_costmap_2d::StaticLayer",
        "nav2_costmap_2d::ObstacleLayer",
        "nav2_costmap_2d::InflationLayer",
    ):

        @check(f"plugin {class_type}")
        def _():
            ctypes.CDLL(str(plugin_library(class_type)))


def check_sim():
    @check("sim session.launch.py v2: ground robots track with nav2_params_v2")
    def _():
        session = load(
            "/app/swarmdeck_ros/src/swarmdeck_bringup/launch/session.launch.py",
            "smoke_session",
        )
        session.generate_launch_description()
        os.environ["SWARMDECK_ROBOT_COUNT"] = "5"
        launch_context = context(
            config="/app/configs/5robot_subt_drone_v2.yaml",
            headless="true",
            runtime_dir=tempfile.mkdtemp(),
            launch_argos="false",
            targets="10",
            odometry="fast_livo2",
        )
        params = []
        for action in session.setup(launch_context):
            for include in getattr(action, "actions", None) or []:
                arguments = {
                    perform(k, launch_context): v
                    for k, v in getattr(include, "launch_arguments", [])
                }
                if "params_file" in arguments:
                    params.append(perform(arguments["params_file"], launch_context))
        assert len(params) == 4, params
        for path in params:
            assert path.endswith("/config/nav2_params_v2.yaml"), path
            assert Path(path).is_file(), path

    check_nav2_plugins()


def check_nav2():
    from ament_index_python.packages import get_package_share_directory

    share = Path(get_package_share_directory("swarmdeck_nav"))
    for robot in ("botman", "aslan"):

        @check(f"nav2 {robot}.launch.py v2: botman_nav2_params_v2")
        def _():
            module = load(share / f"launch/{robot}.launch.py", f"smoke_{robot}")
            module.generate_launch_description()
            launch_context = context(
                exploration_architecture="v2", use_sim_time="false"
            )
            (include,) = module.nav2_include(launch_context)
            arguments = {
                perform(k, launch_context): v for k, v in include.launch_arguments
            }
            path = perform(arguments["params_file"], launch_context)
            assert path.endswith("/config/botman_nav2_params_v2.yaml"), path
            assert Path(path).is_file(), path

    check_nav2_plugins()


def main(argv):
    if len(argv) != 2 or argv[1] not in ROLES:
        print(f"usage: {argv[0]} <{'|'.join(ROLES)}>", file=sys.stderr)
        return 2
    role = argv[1]
    check_imports(role)
    {
        "mgg": check_mgg,
        "sim": check_sim,
        "robot-ros2": lambda: print("ok robot-ros2 has no launch description"),
        "nav2": check_nav2,
    }[role]()
    print(f"v2 image smoke passed: {role}", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
