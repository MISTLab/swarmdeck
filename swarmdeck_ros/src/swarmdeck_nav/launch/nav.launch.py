"""Launch one namespaced Nav2 trajectory controller and local costmap."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer, LoadComposableNodes, Node
from launch_ros.descriptions import ComposableNode, ParameterFile
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import ReplaceString, RewrittenYaml


def generate_launch_description() -> LaunchDescription:
    namespace = LaunchConfiguration("namespace")
    use_sim_time = LaunchConfiguration("use_sim_time")
    default_params = PathJoinSubstitution(
        [FindPackageShare("swarmdeck_nav"), "config", "nav2_params_v2.yaml"]
    )
    source_params = LaunchConfiguration("params_file")
    tf_topic = LaunchConfiguration("tf_topic")
    tf_static_topic = LaunchConfiguration("tf_static_topic")
    robot_base_frame = LaunchConfiguration("robot_base_frame")
    obstacle_scan_topic = LaunchConfiguration("obstacle_scan_topic")
    obstacle_sensor_frame = LaunchConfiguration("obstacle_sensor_frame")
    controller_cmd_vel_topic = LaunchConfiguration("controller_cmd_vel_topic")
    output_cmd_vel_topic = LaunchConfiguration("output_cmd_vel_topic")

    # TF frame IDs are strings and are not affected by a ROS namespace. Replace
    # the marker before putting the otherwise standard Nav2 YAML under the
    # robot's namespace.
    namespaced_params = ReplaceString(
        source_file=source_params,
        replacements={
            "<robot_namespace>": namespace,
            # Present only in the hardware Bunker template. Simulation keeps
            # its separate planar and proximity scan sources unchanged.
            "<obstacle_scan_topic>": obstacle_scan_topic,
            "<obstacle_sensor_frame>": obstacle_sensor_frame,
        },
    )
    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=namespaced_params,
            root_key=namespace,
            # The fleet is no longer uniform, so footprint cannot live in the
            # shared YAML: a Scout Mini is 0.42 m circumscribed and a Bunker is
            # about 0.77 m from its front-mounted lidar. RewrittenYaml rewrites
            # a bare key wherever it appears,
            # which reaches both the global and local costmap copies.
            #
            # Inflation is passed alongside rather than derived here, because a
            # launch substitution cannot do arithmetic — session.launch.py owns
            # the relationship between the two.
            param_rewrites={
                # `footprint` wins over `robot_radius` wherever it parses to a
                # valid polygon, and that is the point: a circle has to
                # circumscribe, which makes a 0.778 m wide Bunker into a 1.285 m
                # disc and every cell within 0.643 m of a wall lethal. The
                # rectangle gives Nav2 the real 0.389 m inscribed radius.
                # robot_radius is still passed as the fallback for anything that
                # cannot parse the polygon.
                "footprint": LaunchConfiguration("footprint"),
                "robot_radius": LaunchConfiguration("robot_radius"),
                "inflation_radius": LaunchConfiguration("inflation_radius"),
                # Hardware SLAM may report a physical-forward pose under a
                # misleading sensor-frame child ID. Keep the planning base an
                # explicit launch contract instead of trusting that label.
                "robot_base_frame": robot_base_frame,
            },
            convert_types=True,
        ),
        allow_substs=True,
    )
    common = {
        "namespace": namespace,
        "output": "screen",
        "parameters": [configured_params, {"use_sim_time": use_sim_time}],
        "remappings": [("/tf", tf_topic), ("/tf_static", tf_static_topic)],
    }

    use_composition = LaunchConfiguration("use_composition")
    controller_remappings = common["remappings"] + [
        ("cmd_vel", controller_cmd_vel_topic)
    ]
    smoother_remappings = common["remappings"] + [
        ("cmd_vel", controller_cmd_vel_topic),
        ("cmd_vel_smoothed", output_cmd_vel_topic),
    ]
    container = ComposableNodeContainer(
        package="rclcpp_components",
        executable="component_container_isolated",
        name="nav_container",
        # The controller constructs its costmap internally; that child needs
        # the whole YAML in process arguments, not only component overrides.
        **common,
        condition=IfCondition(use_composition),
    )
    # One load action per node. Fast DDS drops a load_node reply when the
    # container has not yet matched the launch client's reply reader ("client
    # will not receive response"; seen on a freshly started container under
    # fleet startup load). The node is loaded regardless, but launch_ros waits
    # for that reply without a timeout before requesting the next node of the
    # same action, so a batched container silently never got its smoother.
    loads = [
        LoadComposableNodes(
            target_container=[namespace, "/nav_container"],
            condition=IfCondition(use_composition),
            composable_node_descriptions=[description],
        )
        for description in (
            ComposableNode(
                package="nav2_controller",
                plugin="nav2_controller::ControllerServer",
                name="controller_server",
                namespace=namespace,
                parameters=common["parameters"],
                remappings=controller_remappings,
            ),
            ComposableNode(
                package="nav2_velocity_smoother",
                plugin="nav2_velocity_smoother::VelocitySmoother",
                name="velocity_smoother",
                namespace=namespace,
                parameters=common["parameters"],
                remappings=smoother_remappings,
            ),
        )
    ]
    controller = Node(
        package="nav2_controller",
        executable="controller_server",
        name="controller_server",
        condition=UnlessCondition(use_composition),
        **{**common, "remappings": controller_remappings},
    )
    velocity_smoother = Node(
        package="nav2_velocity_smoother",
        executable="velocity_smoother",
        name="velocity_smoother",
        condition=UnlessCondition(use_composition),
        **{**common, "remappings": smoother_remappings},
    )
    bounded_startup = LaunchConfiguration("bounded_startup")
    managed_nodes = ["controller_server", "velocity_smoother"]
    startup = Node(
        package="swarmdeck_nav",
        executable="lifecycle_startup",
        name="navigation_startup",
        namespace=namespace,
        output="screen",
        condition=IfCondition(bounded_startup),
        parameters=[{"node_names": managed_nodes, "startup_timeout_s": 60.0}],
    )
    lifecycle = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_navigation",
        condition=UnlessCondition(bounded_startup),
        namespace=namespace,
        output="screen",
        parameters=[
            {
                "use_sim_time": use_sim_time,
                "autostart": True,
                "bond_timeout": 0.0,
                "node_names": managed_nodes,
            }
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("namespace", default_value="robot_0"),
            # Simulation opts in; hardware retains separate processes.
            DeclareLaunchArgument("use_composition", default_value="false"),
            # Exactly one lifecycle owner: simulation uses bounded state-based
            # startup; hardware retains its existing Nav2 lifecycle manager.
            DeclareLaunchArgument("bounded_startup", default_value="false"),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("params_file", default_value=default_params),
            # Circumscribed chassis radius, and the inflation built on it.
            # RewrittenYaml always overwrites the YAML copies of these keys, so
            # a caller that omits them does not "keep the YAML values" — it
            # gets these defaults. They are the smallest platform (Scout Mini)
            # so a forgotten override plans too tightly rather than refusing to
            # plan. On a Bunker that is fatal in a different way: the lidar
            # sees the deck as an obstacle and can make forward planning fail.
            # Hardware launches MUST pass robot_radius / footprint.
            DeclareLaunchArgument("robot_radius", default_value="0.422"),
            DeclareLaunchArgument("inflation_radius", default_value="0.70"),
            # Chassis rectangle. Empty means "fall back to robot_radius".
            DeclareLaunchArgument("footprint", default_value="[]"),
            DeclareLaunchArgument(
                "robot_base_frame",
                default_value=[LaunchConfiguration("namespace"), "/base_link"],
            ),
            DeclareLaunchArgument("obstacle_scan_topic", default_value="/ouster/scan"),
            DeclareLaunchArgument("obstacle_sensor_frame", default_value="os_lidar"),
            # Simulation keeps TF namespaced. Hardware can opt into the
            # machine-wide TF graph without duplicating this Nav2 bring-up.
            DeclareLaunchArgument("tf_topic", default_value="tf"),
            DeclareLaunchArgument("tf_static_topic", default_value="tf_static"),
            # Keep the controller -> smoother -> driver chain configurable so
            # hardware can put the final velocity behind an external safety
            # arbiter. The simulation defaults remain unchanged.
            DeclareLaunchArgument(
                "controller_cmd_vel_topic", default_value="cmd_vel_nav"
            ),
            DeclareLaunchArgument("output_cmd_vel_topic", default_value="cmd_vel"),
            container,
            *loads,
            controller,
            velocity_smoother,
            lifecycle,
            startup,
        ]
    )
