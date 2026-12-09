import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    pkg_ros2_simple_arm = get_package_share_directory('ros2_simple_arm')

    gazebo_models_path, ignored_directory = os.path.split(pkg_ros2_simple_arm)
    os.environ['GZ_SIM_RESOURCE_PATH'] = (
        os.environ.get('GZ_SIM_RESOURCE_PATH', '') + os.pathsep + gazebo_models_path
    )

    # Launch RViz
    rviz_launch_arg = DeclareLaunchArgument(
        'rviz',
        default_value='true',
        description='Open RViz'
    )

    rviz_config_arg = DeclareLaunchArgument(
        'rviz_config',
        default_value='urdf.rviz',
        description='RViz configuration file'
    )

    # Gazebo World
    world_arg = DeclareLaunchArgument(
        'world',
        default_value='world.sdf',
        description='Gazebo world file'
    )

    model_arg = DeclareLaunchArgument(
        'model',
        default_value='simon_arm.xacro',
        description='Robot xacro file'
    )

    # Spawning robot Position
    x_arg = DeclareLaunchArgument(
        'x',
        default_value='0.0',
        description='Initial X Position'
    )

    y_arg = DeclareLaunchArgument(
        'y',
        default_value='0.0',
        description='Initial Y Position'
    )

    # 1.04 because the arm sat on the table in world
    z_arg = DeclareLaunchArgument(
        'z',
        default_value='1.04',
        description='Initial Z Position'
    )

    yaw_arg = DeclareLaunchArgument(
        'yaw',
        default_value='0.0',
        description='Initial yaw rotation'
    )

    # Time simulation
    sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use Gazebo simulation clock'
    )



    urdf_file_path = PathJoinSubstitution(
        [
            pkg_ros2_simple_arm,
            'urdf',
            LaunchConfiguration('model')
        ]
    )

    gz_bridge_params_path = os.path.join(
        pkg_ros2_simple_arm,
        'config',
        'gz_bridge.yaml'
    )

    robot_controllers = PathJoinSubstitution([
        pkg_ros2_simple_arm,
        'config',
        'controller_position.yaml'
    ])

    # World Launch
    world_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                pkg_ros2_simple_arm,
                'launch',
                'world.launch.py'
            )
        ),
        launch_arguments={
            'world': LaunchConfiguration('world')
        }.items()
    )


    # Node

    # Rviz
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=[
            '-d',
            PathJoinSubstitution([
                pkg_ros2_simple_arm,
                'rviz',
                LaunchConfiguration('rviz_config')
            ])
        ],
        condition=IfCondition(
            LaunchConfiguration('rviz')
        ),
        parameters=[
            {
                'use_sim_time': LaunchConfiguration('use_sim_time')
            }
        ],
        output='screen'
    )


    # Robot State Publisher
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[
            {
                'robot_description': Command([
                    'xacro',
                    ' ',
                    urdf_file_path
                ]),
                'use_sim_time': LaunchConfiguration('use_sim_time')
            }
        ],
        remappings=[
            ('/tf', 'tf'),
            ('/tf_static', 'tf_static')
        ]
    )


    spawn_urdf_node = Node(
        # connect ROS2 with Gazebo Sim
        package='ros_gz_sim',
        # to importing robot/model into Gazebo
        executable='create',
        name='spawn_simon_arm',
        output='screen',
        arguments=[
            '-name',
            'simon_arm',
            '-topic',
            'robot_description',
            '-x',
            LaunchConfiguration('x'),
            '-y',
            LaunchConfiguration('y'),
            '-z',
            LaunchConfiguration('z'),
            '-Y',
            LaunchConfiguration('yaw')
        ],
        parameters=[
            {
                'use_sim_time': LaunchConfiguration('use_sim_time')
            }
        ]
    )


    # Gazebo Bridge Node to bridge /cmd_vel and /odom
    gz_bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='gz_bridge',
        output='screen',
        arguments=[
            '--ros-args',
            '-p',
            f'config_file:={gz_bridge_params_path}'
        ],
        parameters=[
            {
                'use_sim_time': LaunchConfiguration('use_sim_time')
            }
        ]
    )

    # Node to bridge camera topics
    gz_image_bridge_node = Node(
        package='ros_gz_image',
        executable='image_bridge',
        arguments=[
            '/gripper_camera/image',
            '/table_camera/image',
        ],
        output='screen',
        parameters=[
            {
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'gripper_camera.image.compressed.jpeg_quality': 75,
                'table_camera.image.compressed.jpeg_quality': 75,
            },
        ],
    )

    # Relay node to republish camera_info to image/camera_info
    relay_gripper_camera_info_node = Node(
        package='topic_tools',
        executable='relay',
        name='relay_camera_info',
        output='screen',
        arguments=[
            'gripper_camera/camera_info',
            'gripper_camera/image/camera_info'
        ],
        parameters=[
            {
                'use_sim_time': LaunchConfiguration('use_sim_time')
            }
        ]
    )

    # Relay node to republish camera_info to image/camera_info
    relay_table_camera_info_node = Node(
        package='topic_tools',
        executable='relay',
        name='relay_table_camera_info',
        output='screen',
        arguments=[
            'table_camera/camera_info',
            'table_camera/image/camera_info',
        ],
        parameters=[
            {
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            },
        ],
    )


    # Slider for controlling joint
    joint_state_publisher_gui_node = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui'
    )


    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        name='joint_state_broadcaster_spawner',
        output='screen',
        arguments=[
            'joint_state_broadcaster'
        ],
        parameters=[
            {
                'use_sim_time': LaunchConfiguration('use_sim_time')
            }
        ]
    )

    # Arm Controller spawner
    arm_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        name='arm_controller_spawner',
        output='screen',
        arguments=[
            'arm_controller',
            '--param-file',
            robot_controllers
        ],
        parameters=[
            {
                'use_sim_time': LaunchConfiguration('use_sim_time')
            }
        ]
    )


    launch_description = LaunchDescription()

    launch_description.add_action(rviz_launch_arg)
    launch_description.add_action(rviz_config_arg)
    launch_description.add_action(world_arg)
    launch_description.add_action(model_arg)
    launch_description.add_action(x_arg)
    launch_description.add_action(y_arg)
    launch_description.add_action(z_arg)
    launch_description.add_action(yaw_arg)
    launch_description.add_action(sim_time_arg)


    launch_description.add_action(world_launch)
    launch_description.add_action(robot_state_publisher_node)
    launch_description.add_action(spawn_urdf_node)

    launch_description.add_action(gz_bridge_node)

    launch_description.add_action(gz_image_bridge_node)
    launch_description.add_action(relay_gripper_camera_info_node)
    launch_description.add_action(relay_table_camera_info_node)


    launch_description.add_action(joint_state_broadcaster_spawner)
    launch_description.add_action(arm_controller_spawner)

    launch_description.add_action(rviz_node)

    # Gazebo will become the source of the real joint states.
    # launch_description.add_action(joint_state_publisher_gui_node)


    return launch_description