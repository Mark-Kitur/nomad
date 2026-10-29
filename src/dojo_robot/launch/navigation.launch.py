import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("dojo_robot")

    namespace = LaunchConfiguration("namespace")
    use_sim_time = LaunchConfiguration("use_sim_time")

    nav_params = os.path.join(
        pkg_share, "config", "nav2_params.yaml"
    )
    amcl_params = os.path.join(
        pkg_share, "config", "amcl.yaml"
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "namespace",
            default_value="dojo_robot",
        ),
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="true",
        ),

        Node(
            package="nav2_amcl",
            executable="amcl",
            namespace=namespace,
            name="amcl",
            output="screen",
            parameters=[
                amcl_params,
                {
                    "use_sim_time": use_sim_time,
                    "global_frame_id": "map",
                    "odom_frame_id": "dojo_robot/odom",
                    "base_frame_id": "dojo_robot/base_footprint",
                    "scan_topic": "/dojo_robot/scan",
                    "map_topic": "/map",
                },
            ],
        ),

        Node(
            package="nav2_controller",
            executable="controller_server",
            namespace=namespace,
            name="controller_server",
            output="screen",
            parameters=[
                nav_params,
                {
                    "use_sim_time": use_sim_time,
                    "enable_stamped_cmd_vel": True,
                    "odom_topic": "/dojo_robot/velocity_controller/odom",
                },
            ],
            remappings=[
                ("cmd_vel", "cmd_vel_nav"),
            ],
        ),

        Node(
            package="nav2_smoother",
            executable="smoother_server",
            namespace=namespace,
            name="smoother_server",
            output="screen",
            parameters=[nav_params, {"use_sim_time": use_sim_time}],
        ),

        Node(
            package="nav2_planner",
            executable="planner_server",
            namespace=namespace,
            name="planner_server",
            output="screen",
            parameters=[nav_params, {"use_sim_time": use_sim_time}],
        ),

        Node(
            package="nav2_behaviors",
            executable="behavior_server",
            namespace=namespace,
            name="behavior_server",
            output="screen",
            parameters=[nav_params, {"use_sim_time": use_sim_time}],
            remappings=[
                ("cmd_vel", "cmd_vel_nav"),
            ],
        ),

        Node(
            package="nav2_bt_navigator",
            executable="bt_navigator",
            namespace=namespace,
            name="bt_navigator",
            output="screen",
            parameters=[nav_params, {"use_sim_time": use_sim_time}],
        ),

        Node(
            package="nav2_waypoint_follower",
            executable="waypoint_follower",
            namespace=namespace,
            name="waypoint_follower",
            output="screen",
            parameters=[nav_params, {"use_sim_time": use_sim_time}],
        ),

        Node(
            package="nav2_velocity_smoother",
            executable="velocity_smoother",
            namespace=namespace,
            name="velocity_smoother",
            output="screen",
            parameters=[nav_params, {"use_sim_time": use_sim_time}],
            remappings=[
                ("cmd_vel", "cmd_vel_nav"),
                ("cmd_vel_smoothed", "cmd_vel_smoothed"),
            ],
        ),

        Node(
            package="nav2_collision_monitor",
            executable="collision_monitor",
            namespace=namespace,
            name="collision_monitor",
            output="screen",
            parameters=[nav_params, {"use_sim_time": use_sim_time}],
            remappings=[
                ("cmd_vel", "/dojo_robot/velocity_controller/cmd_vel"),
                ("cmd_vel_smoothed", "cmd_vel_smoothed"),
            ],
        ),

        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            namespace=namespace,
            name="lifecycle_manager_navigation",
            output="screen",
            parameters=[{
                "use_sim_time": use_sim_time,
                "autostart": True,
                "node_names": [
                    "amcl",
                    "controller_server",
                    "smoother_server",
                    "planner_server",
                    "behavior_server",
                    "bt_navigator",
                    "waypoint_follower",
                    "velocity_smoother",
                    "collision_monitor",
                ],
            }],
        ),
    ])