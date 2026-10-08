"""Static contract for the controller-only ground v2 Nav2 stack (C3).

Under ``exploration_architecture: v2`` MGG's local planner owns the route and
the ground admission; Nav2 only tracks the spliced path (MPPI, which may turn
in place and reverse) and keeps live collision data. The terrain MGG refused
reaches the costmap as a static layer that no live sensor may clear.
"""

import ast
import importlib.util
import sys
from pathlib import Path
from types import ModuleType, SimpleNamespace

import pytest
import yaml

REPO = Path(__file__).resolve().parents[4]
NAV = REPO / "swarmdeck_ros/src/swarmdeck_nav"
CONFIG_DIR = NAV / "config"
NAV_LAUNCH = NAV / "launch/nav.launch.py"
SESSION = REPO / "swarmdeck_ros/src/swarmdeck_bringup/launch/session.launch.py"

# (v2 params, legacy params it replaces, (vx max, vx min, yaw rate max)).
V2_PARAMS = {
    "simulation": (
        CONFIG_DIR / "nav2_params_v2.yaml",
        CONFIG_DIR / "nav2_params.yaml",
        (0.6, -0.15, 1.2),
    ),
    "hardware": (
        CONFIG_DIR / "botman_nav2_params_v2.yaml",
        CONFIG_DIR / "botman_nav2_params.yaml",
        (0.4, -0.2, 0.45),
    ),
}

# nav2_costmap_2d cost values.
FREE_SPACE = 0
LETHAL_OBSTACLE = 254
NO_INFORMATION = 255
# MGG's traversability grid (mgg_ros local_planner_node publishGrid).
GRID_ADMITTED = 0
GRID_REFUSED = 100
GRID_UNKNOWN = -1


def _document(path: Path) -> dict:
    return yaml.safe_load(path.read_text().replace("<robot_namespace>", "robot_0"))


def _costmap(path: Path) -> dict:
    return _document(path)["local_costmap"]["local_costmap"]["ros__parameters"]


def _managed_nodes() -> set:
    for node in ast.walk(ast.parse(NAV_LAUNCH.read_text())):
        if (
            isinstance(node, ast.Assign)
            and isinstance(node.targets[0], ast.Name)
            and node.targets[0].id == "managed_nodes"
        ):
            return set(ast.literal_eval(node.value))
    raise AssertionError("nav.launch.py names no managed_nodes")


def static_layer_cost(costmap: dict, value: int) -> int:
    """nav2_costmap_2d::StaticLayer::interpretValue for one grid value. The
    layer reads each int8 cell as an unsigned char, so -1 is 255."""
    value &= 0xFF
    unknown = costmap["unknown_cost_value"]
    if value == unknown:
        return NO_INFORMATION if costmap["track_unknown_space"] else FREE_SPACE
    if value >= costmap["lethal_cost_threshold"]:
        return LETHAL_OBSTACLE
    if costmap["trinary_costmap"]:
        return FREE_SPACE
    return int(value / costmap["lethal_cost_threshold"] * LETHAL_OBSTACLE)


def combine(combination_method: int, master: int, cost: int) -> int:
    """CostmapLayer::updateWithOverwrite (0) and updateWithMax (1) for one
    cell, as ObstacleLayer applies them to the master grid."""
    if combination_method == 0:
        return master if cost == NO_INFORMATION else cost
    if combination_method == 1:
        if cost == NO_INFORMATION:
            return master
        if master == NO_INFORMATION or master < cost:
            return cost
        return master
    raise AssertionError(f"unmodelled combination_method {combination_method}")


@pytest.mark.parametrize("target", V2_PARAMS)
def test_v2_controller_contract(target):
    path, _, (vx_max, vx_min, wz_max) = V2_PARAMS[target]
    document = _document(path)
    # Controller-only: no planner, behavior tree or recovery server config.
    assert set(document) == {"controller_server", "local_costmap", "velocity_smoother"}
    controller = document["controller_server"]["ros__parameters"]
    assert controller["controller_plugins"] == ["FollowPath"]
    follow = controller["FollowPath"]
    plugin = follow["plugin"]
    managed = _managed_nodes()
    assert plugin == "nav2_mppi_controller::MPPIController"
    assert managed == {"controller_server", "velocity_smoother"}
    assert follow["motion_model"] == "DiffDrive"
    assert (follow["vx_max"], follow["vx_min"], follow["wz_max"]) == (
        vx_max,
        vx_min,
        wz_max,
    )
    assert follow["vy_max"] == 0.0
    # Reverse segments of a path are driven as reverse, not turned around.
    assert follow["enforce_path_inversion"] is True
    # LocalPath quaternions are body headings, including bounded reverse.
    # Mode 1 discards that distinction and can drive forward paths backward.
    if target == "simulation":  # Jazzy supports feasible path orientations.
        assert follow["PathAngleCritic"]["mode"] == 2
    else:  # Humble supports body-yaw scoring in PathAlign, not PathAngle.
        assert "mode" not in follow["PathAngleCritic"]
        assert follow["PathAlignCritic"]["use_path_orientations"] is True
        assert follow["PathAngleCritic"]["forward_preference"] is False
    assert follow["vx_min"] < 0  # Explicit certified reverse remains possible.
    assert "CostCritic" in follow["critics"]
    assert follow["CostCritic"]["consider_footprint"] is True
    # The smoother after the controller never clips its envelope.
    smoother = document["velocity_smoother"]["ros__parameters"]
    assert smoother["max_velocity"][0] >= vx_max
    assert smoother["min_velocity"][0] <= vx_min
    assert smoother["max_velocity"][2] >= wz_max


@pytest.mark.parametrize("target", V2_PARAMS)
def test_path_alignment_can_activate_with_local_planner_sampling(target):
    follow = _document(V2_PARAMS[target][0])["controller_server"]["ros__parameters"][
        "FollowPath"
    ]
    # MGG appendDrivingSegment emits at most 0.25 m between poses. MPPI
    # 1.3.x trims at prune_distance and skips PathAlign entirely until the
    # furthest sampled rollout reaches offset_from_furthest path points.
    # Leave half the retained horizon to score alignment, rather than using
    # the dense-global-plan default (20 points), which never activates here.
    max_pose_spacing_m = 0.25
    alignment_distance = (
        follow["PathAlignCritic"]["offset_from_furthest"] * max_pose_spacing_m
    )
    assert follow["PathAlignCritic"]["enabled"] is True
    assert 0 < alignment_distance <= follow["prune_distance"] / 2


@pytest.mark.parametrize("target", V2_PARAMS)
def test_terrain_cannot_be_cleared_by_live_obstacle(target):
    path, legacy_path, _ = V2_PARAMS[target]
    costmap = _costmap(path)
    assert costmap["rolling_window"] is True
    assert costmap["plugins"] == ["terrain_layer", "obstacle_layer", "inflation_layer"]
    terrain = costmap["terrain_layer"]
    assert terrain["plugin"] == "nav2_costmap_2d::StaticLayer"
    assert terrain["map_topic"] == "/robot_0/mgg/local_planner/traversability"
    # MGG publishes whole grids, latched; the robot standing on refused
    # terrain does not clear it.
    assert terrain["map_subscribe_transient_local"] is True
    assert terrain["subscribe_to_updates"] is False
    assert terrain["footprint_clearing_enabled"] is False
    obstacle = costmap["obstacle_layer"]
    assert obstacle["plugin"] == "nav2_costmap_2d::ObstacleLayer"
    assert costmap["inflation_layer"]["plugin"] == "nav2_costmap_2d::InflationLayer"
    # The live sources are exactly the legacy stack's.
    legacy = _costmap(legacy_path)["obstacle_layer"]
    assert {k: v for k, v in obstacle.items() if k != "combination_method"} == legacy

    refused = static_layer_cost(costmap, GRID_REFUSED)
    merged_cost = combine(obstacle["combination_method"], refused, FREE_SPACE)
    assert merged_cost == 254
    assert static_layer_cost(costmap, GRID_ADMITTED) == FREE_SPACE
    assert static_layer_cost(costmap, GRID_UNKNOWN) == NO_INFORMATION
    # A live obstacle still marks admitted ground lethal.
    assert (
        combine(obstacle["combination_method"], FREE_SPACE, LETHAL_OBSTACLE)
        == LETHAL_OBSTACLE
    )


def _stub_launch(monkeypatch):
    def action(*args, **kwargs):
        return SimpleNamespace(args=args, **kwargs)

    class LaunchConfiguration:
        def __init__(self, name, **kwargs):
            self.name = name

        def perform(self, context):
            return context[self.name]

    for name, attributes in {
        "launch": {"LaunchDescription": list},
        "launch.actions": {
            "DeclareLaunchArgument": action,
            "ExecuteProcess": action,
            "IncludeLaunchDescription": action,
            "OpaqueFunction": action,
            "TimerAction": action,
        },
        "launch.conditions": {"IfCondition": action},
        "launch.launch_description_sources": {"PythonLaunchDescriptionSource": action},
        "launch.substitutions": {
            "LaunchConfiguration": LaunchConfiguration,
            "PathJoinSubstitution": list,
        },
        "launch_ros": {},
        "launch_ros.actions": {"Node": action},
        "launch_ros.substitutions": {"FindPackageShare": action},
    }.items():
        module = ModuleType(name)
        module.__dict__.update(attributes)
        monkeypatch.setitem(sys.modules, name, module)


def _load(path: Path, name: str):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.mark.parametrize("robot", ["botman", "aslan"])
def test_hardware_launch_selects_params_by_architecture(monkeypatch, robot):
    _stub_launch(monkeypatch)
    module = _load(NAV / f"launch/{robot}.launch.py", f"{robot}_v2_launch")
    assert module.nav2_params_file("v2") == "botman_nav2_params_v2.yaml"
    assert module.nav2_params_file("legacy") == "botman_nav2_params.yaml"
    for value in ("v3", ""):
        with pytest.raises(ValueError, match="exploration_architecture"):
            module.nav2_params_file(value)
    arguments = {
        action.args[0]: action.default_value
        for action in module.generate_launch_description()
        if getattr(action, "args", None) and isinstance(action.args[0], str)
    }
    assert arguments["exploration_architecture"] == "legacy"
    (include,) = module.nav2_include(
        {"exploration_architecture": "v2", "use_sim_time": "false"}
    )
    params = dict(include.launch_arguments)["params_file"]
    assert params[-1] == "botman_nav2_params_v2.yaml"
    assert (CONFIG_DIR / params[-1]).is_file()


def _sim_nav_includes(monkeypatch, tmp_path, config):
    _stub_launch(monkeypatch)
    monkeypatch.setenv("SWARMDECK_ROBOT_COUNT", "5")
    module = _load(SESSION, f"session_v2_{config.stem}")
    context = {
        "config": str(config),
        "headless": "true",
        "runtime_dir": str(tmp_path),
        "launch_argos": "false",
        "targets": "10",
        "odometry": "fast_livo2",
    }
    includes = {}
    for action in module.setup(context):
        nested = getattr(action, "actions", None) or []
        for include in nested:
            arguments = dict(getattr(include, "launch_arguments", None) or {})
            if "namespace" in arguments:
                includes[arguments["namespace"]] = arguments
    return includes


def test_simulation_selects_v2_params_from_the_scenario(monkeypatch, tmp_path):
    v2 = _sim_nav_includes(
        monkeypatch, tmp_path, REPO / "configs/5robot_subt_drone_v2.yaml"
    )
    # The drone has no Nav2; every ground robot tracks with the v2 params.
    assert sorted(v2) == [f"robot_{i}" for i in range(4)]
    for arguments in v2.values():
        assert arguments["params_file"][-1] == "/config/nav2_params_v2.yaml"
    assert (CONFIG_DIR / "nav2_params_v2.yaml").is_file()

    legacy = _sim_nav_includes(
        monkeypatch, tmp_path, REPO / "configs/5robot_subt_drone.yaml"
    )
    assert sorted(legacy) == sorted(v2)
    assert all("params_file" not in arguments for arguments in legacy.values())
