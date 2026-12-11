from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    share = get_package_share_directory('multi_robot_coordination')
    single_launch = os.path.join(share, 'launch', 'coordinator.launch.py')

    dojo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(single_launch),
        launch_arguments={
            'robot_id': 'dojo_robot',
            'peer_robot_id': 'four_wheels_robot',
            'namespace': 'dojo_robot',
            'base_frame': 'dojo_robot/base_footprint',
            'peer_base_frame': 'four_wheels_robot/base_footprint',
            'navigate_to_pose_action': '/dojo_robot/navigate_to_pose',
            'navigate_through_poses_action':
                '/dojo_robot/navigate_through_poses',
            'compute_path_to_pose_action':
                '/dojo_robot/compute_path_to_pose',
            'compute_path_through_poses_action':
                '/dojo_robot/compute_path_through_poses',
        }.items(),
    )

    four_wheels = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(single_launch),
        launch_arguments={
            'robot_id': 'four_wheels_robot',
            'peer_robot_id': 'dojo_robot',
            'namespace': 'four_wheels_robot',
            'base_frame': 'four_wheels_robot/base_footprint',
            'peer_base_frame': 'dojo_robot/base_footprint',
            'navigate_to_pose_action':
                '/four_wheels_robot/navigate_to_pose',
            'navigate_through_poses_action':
                '/four_wheels_robot/navigate_through_poses',
            'compute_path_to_pose_action':
                '/four_wheels_robot/compute_path_to_pose',
            'compute_path_through_poses_action':
                '/four_wheels_robot/compute_path_through_poses',
        }.items(),
    )

    return LaunchDescription([dojo, four_wheels])