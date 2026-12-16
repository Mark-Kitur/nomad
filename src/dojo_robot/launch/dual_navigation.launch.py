import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    dojo_share = get_package_share_directory("dojo_robot")
    four_wheels_share = get_package_share_directory("four_wheels_robot")

    map_launch = os.path.join(
        dojo_share, "launch", "map_server.launch.py"
    )

    dojo_nav_launch = os.path.join(
        dojo_share, "launch", "navigation.launch.py"
    )

    four_wheels_nav_launch = os.path.join(
        four_wheels_share, "launch", "nav_2.launch.py"
    )

    rviz_config = os.path.join(
        dojo_share, "config", "dual_robot.rviz"
    )

    return LaunchDescription([
        # Shared map server
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(map_launch)
        ),

        # Dojo navigation
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(dojo_nav_launch),
            launch_arguments={
                "dojo_namespace": "dojo_robot",
            }.items(),
        ),

        # Four-wheel robot navigation
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(four_wheels_nav_launch),
            launch_arguments={
                "four_wheels_namespace": "four_wheels_robot",
            }.items(),
        ),

        # RViz for both robots
        # Node(
        #     package="rviz2",
        #     executable="rviz2",
        #     name="dual_robot_rviz",
        #     arguments=["-d", rviz_config],
        #     parameters=[{"use_sim_time": False}],
        #     output="screen",
        # ),
    ])