import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, TextSubstitution


def generate_launch_description():

    world_arg = DeclareLaunchArgument(
        'world',
        default_value='world.sdf',
        description='Gazebo world file'
    )

    pkg_ros2_simple_arm = get_package_share_directory('ros2_simple_arm')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')

    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                pkg_ros_gz_sim,
                'launch',
                'gz_sim.launch.py'
            )
        ),
        launch_arguments={
            'gz_args': [
                PathJoinSubstitution([
                    pkg_ros2_simple_arm,
                    'worlds',
                    LaunchConfiguration('world')
                ]),
                TextSubstitution(
                    text=' -r -v 1 --render-engine ogre'
                )
            ],
            'on_exit_shutdown': 'true'
        }.items()
    )

    launch_description = LaunchDescription()

    launch_description.add_action(world_arg)
    launch_description.add_action(gazebo_launch)

    return launch_description