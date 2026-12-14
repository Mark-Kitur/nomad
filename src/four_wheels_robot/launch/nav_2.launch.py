import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    # Robot namespace
    declare_namespace = DeclareLaunchArgument(
        "four_wheels_namespace",
        default_value="four_wheels_robot",
        description="Namespace for Four Wheels robot"
    )
    robot_namespace = LaunchConfiguration("four_wheels_namespace")

    # Simulation time
    declare_use_sim_time = DeclareLaunchArgument(
        "use_sim_time",
        default_value="true",
        description="Use simulation time"
    )
    use_sim_time = LaunchConfiguration("use_sim_time")

    # Configuration files
    pkg_share_dir = get_package_share_directory("four_wheels_robot")

    amcl_yaml = os.path.join(pkg_share_dir, "config", "amcl.yaml")
    nav_params = os.path.join(pkg_share_dir, "config", "nav2_params.yaml")

    common_parameters = [
        nav_params,
        {"use_sim_time": use_sim_time}
    ]

    # AMCL
    amcl_node = Node(
        package="nav2_amcl",
        executable="amcl",
        namespace=robot_namespace,
        name="amcl",
        output="screen",
        parameters=[
            amcl_yaml,
            {"use_sim_time": use_sim_time}
        ]
    )

    # Controller Server
    nav2_controller = Node(
        package="nav2_controller",
        executable="controller_server",
        namespace=robot_namespace,
        name="controller_server",
        output="screen",
        parameters=common_parameters,
        remappings=[
            ("cmd_vel", "cmd_vel_nav")
        ],
        arguments=["--ros-args", "--log-level", "info"]
    )

    # Smoother Server
    nav2_smoother = Node(
        package="nav2_smoother",
        executable="smoother_server",
        namespace=robot_namespace,
        name="smoother_server",
        output="screen",
        parameters=common_parameters
    )

    # Planner Server
    nav2_planner = Node(
        package="nav2_planner",
        executable="planner_server",
        namespace=robot_namespace,
        name="planner_server",
        output="screen",
        parameters=common_parameters
    )

    # Behavior Server
    nav2_behaviour = Node(
        package="nav2_behaviors",
        executable="behavior_server",
        namespace=robot_namespace,
        name="behavior_server",
        output="screen",
        parameters=common_parameters
    )

    # Behavior Tree Navigator
    nav2_navigator = Node(
        package="nav2_bt_navigator",
        executable="bt_navigator",
        namespace=robot_namespace,
        name="bt_navigator",
        output="screen",
        parameters=common_parameters,
         remappings=[                        
            ("goal_pose", "goal_pose_direct")
        ]
    )

    # Waypoint Follower
    nav2_waypoint_follower = Node(
        package="nav2_waypoint_follower",
        executable="waypoint_follower",
        namespace=robot_namespace,
        name="waypoint_follower",
        output="screen",
        parameters=common_parameters
    )

    # Collision Monitor
    nav2_collision_monitor = Node(
        package="nav2_collision_monitor",
        executable="collision_monitor",
        namespace=robot_namespace,
        name="collision_monitor",
        output="screen",
        parameters=common_parameters,
        remappings=[
            ("cmd_vel", "velocity_controller/cmd_vel")
        ]
    )

    # Lifecycle Manager
    lifecycle_manager = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        namespace=robot_namespace,
        name="lifecycle_manager_navigation",
        output="screen",
        parameters=[{
            "use_sim_time": use_sim_time,
            "autostart": True,
            "bond_timeout":60.0,
            "node_names": [
                "amcl",
                "planner_server",
                "controller_server",
                "smoother_server",
                "behavior_server",
                "bt_navigator",
                "waypoint_follower",
                "collision_monitor"
            ]
        }]
    )

    return LaunchDescription([
        declare_namespace,
        declare_use_sim_time,
        amcl_node,
        nav2_planner,
        nav2_controller,
        nav2_behaviour,
        nav2_navigator,
        nav2_smoother,
        nav2_waypoint_follower,
        nav2_collision_monitor,
        lifecycle_manager
    ])