import os

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, AppendEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.substitutions import Command
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    # Our single package
    pkg_share = get_package_share_directory('dojo_robot')

    # Paths inside our package
    world_path = os.path.join(
        pkg_share,
        'worlds',
        'gamefield.world'
    )

    models_path = os.path.join(
        pkg_share,
        'models'
    )

    xacro_file = os.path.join(
        pkg_share,
        'urdf',
        'dojo_robot.xacro'
    )

    # Make Gazebo find the game-field model
    set_model_path = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH',
        models_path
    )

    # Gazebo Harmonic
    pkg_ros_gz_sim = get_package_share_directory(
        'ros_gz_sim'
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                pkg_ros_gz_sim,
                'launch',
                'gz_sim.launch.py'
            )
        ),
        launch_arguments={
            'gz_args': f'-r {world_path}'
        }.items()
    )

    # Generate robot description from Xacro
    robot_description = ParameterValue(
        Command(['xacro ', xacro_file]),
        value_type=str
    )

    # Publish robot TF
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[
            {
                'robot_description': robot_description
            }
        ],
        output='screen'
    )

    # Bridge ROS 2 and Gazebo
    bridge = Node(
    package='ros_gz_bridge',
    executable='parameter_bridge',
    parameters=[
        {
            'config_file': os.path.join(
                pkg_share,
                'config',
                'bridge.yaml'
            )
        }
    ],
    output='screen'
)
    # Spawn robot into Gazebo
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic',
            'robot_description',
            '-name',
            'dojo_robot',
            '-x',
            '0',
            '-y',
            '0',
            '-z',
            '0.05'
        ],
        output='screen'
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=[
            '-d',
            os.path.join(
                pkg_share,
                'config',
                'dojo.rviz'
            )
        ],
        output='screen'
    )
    return LaunchDescription([
        #set_model_path,
        #gazebo,
        robot_state_publisher,
        #bridge,
        spawn_robot,
        #rviz
    ])