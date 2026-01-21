import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():

    pkg_share = get_package_share_directory('sam_bot_description')

    # -------------------------------------------------
    # Paths
    # -------------------------------------------------
    default_world_path = os.path.join(pkg_share, 'world', 'my_world.sdf')
    default_rviz_config_path = os.path.join(pkg_share, 'rviz', 'config.rviz')

    # -------------------------------------------------
    # Robot State Publisher
    # -------------------------------------------------
    rsp = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, 'launch', 'rsp.launch.py')
        ),
        launch_arguments={'use_sim_time': 'true'}.items()
    )

    # -------------------------------------------------
    # Gazebo Harmonic
    # -------------------------------------------------
    gazebo = ExecuteProcess(
        cmd=[
            'gz', 'sim',
            '-r',
            LaunchConfiguration('world')
        ],
        output='screen'
    )

    # -------------------------------------------------
    # Spawn robot from robot_description
    # -------------------------------------------------
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'my_bot',
            '-topic', 'robot_description'
        ],
        output='screen'
    )

    # -------------------------------------------------
    # Gazebo ↔ ROS bridges (JAZZY REQUIRED)
    # -------------------------------------------------

    # Clock bridge (FIXES use_sim_time + warnings)
    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'
        ],
        output='screen'
    )

    # Camera image bridge
    camera_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/camera/image@sensor_msgs/msg/Image[gz.msgs.Image'
        ],
        output='screen'
    )

    # LiDAR scan bridge
    lidar_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan'
        ],
        output='screen'
    )

    # -------------------------------------------------
    # Controllers
    # -------------------------------------------------
    joint_broad_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_broad'],
        output='screen'
    )

    diff_drive_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['diff_cont'],
        output='screen'
    )

    # -------------------------------------------------
    # RViz
    # -------------------------------------------------
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', LaunchConfiguration('rvizconfig')],
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    # -------------------------------------------------
    # Launch order (IMPORTANT)
    # -------------------------------------------------
    return LaunchDescription([
        DeclareLaunchArgument(
            'world',
            default_value=default_world_path,
            description='Path to Gazebo Harmonic world (SDF)'
        ),

        DeclareLaunchArgument(
            'rvizconfig',
            default_value=default_rviz_config_path,
            description='RViz config file'
        ),

        rsp,
        gazebo,
        spawn_robot,

        # Bridges MUST be after Gazebo + spawn
        clock_bridge,
        camera_bridge,
        lidar_bridge,

        joint_broad_spawner,
        diff_drive_spawner,

        rviz
    ])
