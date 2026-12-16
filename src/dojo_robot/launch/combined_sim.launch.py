import os

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, AppendEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory
from launch.actions import TimerAction


def generate_launch_description():

    # Package locations
    dojo_share = get_package_share_directory('dojo_robot')
    four_wheels_share = get_package_share_directory('four_wheels_robot')

    ros_gz_share = get_package_share_directory('ros_gz_sim')

    # Simple world from four_wheels_robot
    world_path = os.path.join(
        four_wheels_share, 'world', 'simple_.sdf'
    )

    models_path = os.path.join(dojo_share, 'models')

    # Robot descriptions
    dojo_xacro = os.path.join(
        dojo_share, 'urdf', 'dojo_robot.xacro'
    )
    four_wheels_xacro = os.path.join(
        four_wheels_share, 'urdf', 'model.urdf.xacro'
    )

    # Make Gazebo find the game-field model
    set_model_path = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH',
        models_path
    )

    # Start Gazebo only once
    # gazebo = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource(
    #         os.path.join(ros_gz_share, 'launch', 'gz_sim.launch.py')
    #     ),
    #     launch_arguments={
    #         'gz_args': f'-r {world_path}'
    #     }.items()
    # )

    # # Bridge Gazebo topics to ROS 2
    # bridge = Node(
    #     package='ros_gz_bridge',
    #     executable='parameter_bridge',
    #     parameters=[{
    #         'config_file': os.path.join(
    #             dojo_share,
    #             'config',
    #             'bridge.yaml'
    #         )
    #     }],
    #     output='screen'
    # )

    # Generate the Dojo robot description
    dojo_description = ParameterValue(
        Command(['xacro ', dojo_xacro]),
        value_type=str
    )

    # Generate the four-wheel robot description
    four_wheels_description = ParameterValue(
        Command(['xacro ', four_wheels_xacro]),
        value_type=str
    )

    # Dojo EKF
    dojo_ekf = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        namespace='dojo_robot',
        output='screen',
        parameters=[
            os.path.join(
                dojo_share,
                'config',
                'ekf.yaml'
            ),
            {'use_sim_time': False}
        ]
    )

    # Four-wheel robot EKF
    four_wheels_ekf = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        namespace='four_wheels_robot',
        output='screen',
        parameters=[
            os.path.join(
                four_wheels_share,
                'config',
                'ekf.yaml'
            ),
            {'use_sim_time': False}
        ]
    )

    # Publish Dojo robot TF
    dojo_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace='dojo_robot',
        parameters=[{
            'robot_description': dojo_description,
            'frame_prefix': 'dojo_robot/'
        }],
        output='screen'
    )

    # Publish four-wheel robot TF
    four_wheels_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace='four_wheels_robot',
        parameters=[{
            'robot_description': four_wheels_description,
            'frame_prefix': 'four_wheels_robot/'
        }],
        output='screen'
    )

    # Spawn the Dojo robot
    spawn_dojo = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', '/dojo_robot/robot_description',
            '-name', 'dojo_robot',
            '-x', '-0.1',
            '-y', '0',
            '-z', '0.30'
        ],
        output='screen'
    )

    # Spawn the four-wheel robot from its namespaced description
    spawn_four_wheels = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', '/four_wheels_robot/robot_description',
            '-name', 'four_wheels_robot',
            '-x', '2.0',
            '-y', '0.2',
            '-z', '0.30'
        ],
        output='screen'
    )

    # Spawn the four-wheel controllers after Gazebo has initialized
    spawn_joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            '-c', '/four_wheels_robot/controller_manager'
        ],
        output='screen'
    )

    spawn_velocity_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'velocity_controller',
            '-c', '/four_wheels_robot/controller_manager',
            '--param-file',
            os.path.join(
                four_wheels_share,
                'config',
                'wheels_controllers.yaml'
            )
        ],
        output='screen'
    )

    # Spawn Dojo controllers after Gazebo has initialized
    spawn_dojo_joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            '-c', '/dojo_robot/controller_manager'
        ],
        output='screen'
    )

    spawn_dojo_velocity_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'velocity_controller',
            '-c', '/dojo_robot/controller_manager',
            '--param-file',
            os.path.join(
                dojo_share,
                'config',
                'dojo_controllers.yaml'
            )
        ],
        output='screen'
    )

    # Delay controller startup until both robots have been spawned
    delayed_controller_spawners = TimerAction(
        period=8.0,
        actions=[
            spawn_joint_state_broadcaster,
            spawn_velocity_controller,
            spawn_dojo_joint_state_broadcaster,
            spawn_dojo_velocity_controller
        ]
    )

    return LaunchDescription([
        #set_model_path,
        #gazebo,
        #bridge,
        dojo_state_publisher,
        four_wheels_state_publisher,
        #dojo_ekf,
        #four_wheels_ekf,
        #spawn_dojo,
        #spawn_four_wheels,
        delayed_controller_spawners
    ])