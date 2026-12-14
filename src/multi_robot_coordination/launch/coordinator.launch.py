from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    share = get_package_share_directory('multi_robot_coordination')
    config_file = os.path.join(share, 'config', 'shared_areas.yaml')

    robot_id = LaunchConfiguration('robot_id')
    peer_robot_id = LaunchConfiguration('peer_robot_id')
    base_frame = LaunchConfiguration('base_frame')
    peer_base_frame = LaunchConfiguration('peer_base_frame')
    namespace = LaunchConfiguration('namespace')

    nav_to = LaunchConfiguration('navigate_to_pose_action')
    nav_through = LaunchConfiguration('navigate_through_poses_action')
    path_to = LaunchConfiguration('compute_path_to_pose_action')
    path_through = LaunchConfiguration('compute_path_through_poses_action')

    return LaunchDescription([
        DeclareLaunchArgument('robot_id', default_value='dojo_robot'),
        DeclareLaunchArgument(
            'peer_robot_id', default_value='four_wheels_robot'),
        DeclareLaunchArgument('namespace', default_value='dojo_robot'),
        DeclareLaunchArgument(
            'base_frame', default_value='dojo_robot/base_footprint'),
        DeclareLaunchArgument(
            'peer_base_frame',
            default_value='four_wheels_robot/base_footprint'),

        DeclareLaunchArgument(
            'navigate_to_pose_action',
            default_value='/dojo_robot/navigate_to_pose'),
        DeclareLaunchArgument(
            'navigate_through_poses_action',
            default_value='/dojo_robot/navigate_through_poses'),
        DeclareLaunchArgument(
            'compute_path_to_pose_action',
            default_value='/dojo_robot/compute_path_to_pose'),
        DeclareLaunchArgument(
            'compute_path_through_poses_action',
            default_value='/dojo_robot/compute_path_through_poses'),

        Node(
            package='multi_robot_coordination',
            executable='coordinator_node',
            namespace=namespace,
            name='coordinator_node',
            output='screen',
            parameters=[{
                'robot_id': robot_id,
                'peer_robot_id': peer_robot_id,
                'base_frame': base_frame,
                # Needed for automatic dead-peer handling: the peer's TF
                # (frozen = robot dead) and the doorway zones.
                'peer_base_frame': peer_base_frame,
                'config_file': config_file,
                'map_frame': 'map',
                'heartbeat_period_sec': 0.5,
                'heartbeat_timeout_sec': 2.0,
                'request_collection_window_sec': 0.25,
                'request_timeout_sec': 3.0,
            }],
        ),

        Node(
            package='multi_robot_coordination',
            executable='navigation_gateway',
            namespace=namespace,
            name='navigation_gateway',
            output='screen',
            parameters=[{
                'robot_id': robot_id,
                'config_file': config_file,
                'base_frame': base_frame,
                'map_frame': 'map',
                'navigate_to_pose_action': nav_to,
                'navigate_through_poses_action': nav_through,
                'compute_path_to_pose_action': path_to,
                'compute_path_through_poses_action': path_through,
            }],
        ),
        
        Node(
            package='multi_robot_coordination',
            executable='goal_relay',
            namespace=namespace,
            name='goal_relay',
            output='screen',
            parameters=[{'map_frame': 'map'}],
        ),
        
        Node(
            package='multi_robot_coordination',
            executable='clearance_monitor',
            namespace=namespace,
            name='clearance_monitor',
            output='screen',
            parameters=[{
                'robot_id': robot_id,
                'config_file': config_file,
                'base_frame': base_frame,
                'map_frame': 'map',
            }],
        ),
    ])