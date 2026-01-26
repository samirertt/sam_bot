import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

from launch.event_handlers import OnProcessStart
from launch.actions import RegisterEventHandler



def generate_launch_description():

    pkg_share = get_package_share_directory('sam_bot_description')
    sdf_file_path = os.path.join(pkg_share, 'worlds', 'my_world.sdf')
    twist_mux_params = os.path.join(pkg_share, 'config', 'twist_mux.yaml')
    # -------------------------------------------------
    # Paths
    # -------------------------------------------------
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
            sdf_file_path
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

    gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',

            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',

            '/depth_camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/depth_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            '/depth_camera/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
        ],
        parameters=[{'use_sim_time': True}],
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
    twist_mux = Node(
        package="twist_mux",
        executable="twist_mux",
        parameters=[twist_mux_params, {'use_sim_time': True}],
        remappings=[('/cmd_vel_out', '/diff_cont/cmd_vel')]
    )

    spawn_after_gazebo = RegisterEventHandler(
    OnProcessStart(
        target_action=gazebo,
        on_start=[spawn_robot]
    )
)


    # -------------------------------------------------
    # Launch order (IMPORTANT)
    # -------------------------------------------------
    return LaunchDescription([
        DeclareLaunchArgument(
            'rvizconfig',
            default_value=default_rviz_config_path,
            description='RViz config file'
        ),

        rsp,
        gazebo,
        spawn_after_gazebo,

        gz_bridge,
        twist_mux,
        joint_broad_spawner,
        diff_drive_spawner,

        rviz
    ])
