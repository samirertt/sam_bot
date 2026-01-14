import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():

    pkg_share = get_package_share_directory('sam_bot_description')

    # ⚠️ Use SDF for Gazebo Harmonic
    default_world_path = os.path.join(pkg_share, 'world', 'my_world.sdf')
    default_rviz_config_path = os.path.join(pkg_share, 'rviz', 'config.rviz')
    twist_mux_params = os.path.join(pkg_share, 'config', 'twist_mux.yaml')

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
    # Gazebo Harmonic (gz sim)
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
    # Twist mux
    # -------------------------------------------------
    twist_mux = Node(
        package='twist_mux',
        executable='twist_mux',
        parameters=[twist_mux_params, {'use_sim_time': True}],
        remappings=[
            ('/cmd_vel_out', '/diff_cont/cmd_vel_unstamped')
        ],
        output='screen'
    )

    # -------------------------------------------------
    # Controllers
    # -------------------------------------------------
    diff_drive_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['diff_cont'],
        output='screen'
    )

    joint_broad_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_broad'],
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
        twist_mux,
        diff_drive_spawner,
        joint_broad_spawner,
        rviz
    ])
