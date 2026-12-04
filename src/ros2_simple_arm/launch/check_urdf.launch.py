from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare




def generate_launch_description():

    package_share = FindPackageShare('ros2_simple_arm')

    # Default path after configuration and saving
    default_rviz_config = PathJoinSubstitution([
        package_share,
        'rviz',
        'urdf.rviz',
    ])

    # URDF model path within the bme_ros2_simple_arm package
    model_argument = DeclareLaunchArgument(
        'model',
        default_value='simon_arm.xacro',
        description='Xacro model located inside the urdf directory',
    )

    # Show joint state publisher GUI for joints
    gui_argument = DeclareLaunchArgument(
        'gui',
        default_value='true',
        choices=['true', 'false'],
        description='Start joint_state_publisher_gui',
    )

    rviz_config_argument = DeclareLaunchArgument(
        'rvizconfig',
        default_value=default_rviz_config,
        description='RViz configuration file',
    )
    
    model_path = PathJoinSubstitution([
        package_share,
        'urdf',
        LaunchConfiguration('model'),
    ])

    robot_description = {
        'robot_description': Command([
            FindExecutable(name='xacro'),
            ' ',
            model_path,
        ])
    }

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[robot_description],
    )

    # GUI
    joint_state_publisher_gui_node = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui',
        output='screen',
        condition=IfCondition(LaunchConfiguration('gui')),
    )

    # Non-GUI
    joint_state_publisher_node = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        output='screen',
        condition=UnlessCondition(LaunchConfiguration('gui')),
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=[
            '-d',
            LaunchConfiguration('rvizconfig'),
        ],
    )

    return LaunchDescription([
        model_argument,
        gui_argument,
        rviz_config_argument,
        robot_state_publisher_node,
        joint_state_publisher_gui_node,
        joint_state_publisher_node,
        rviz_node,
    ])