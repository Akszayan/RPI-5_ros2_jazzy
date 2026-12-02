import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('ydlidar_x2_mapping')
    slam_pkg_share = get_package_share_directory('slam_toolbox')

    use_rviz = LaunchConfiguration('use_rviz')
    slam_params_file = LaunchConfiguration('slam_params_file')
    costmap_params_file = LaunchConfiguration('costmap_params_file')
    ekf_params_file = LaunchConfiguration('ekf_params_file')
    rviz_config_file = LaunchConfiguration('rviz_config_file')

    declare_use_rviz = DeclareLaunchArgument(
        'use_rviz',
        default_value='true',
        description='Launch RViz2 with SLAM & costmap view',
    )
    declare_slam_params = DeclareLaunchArgument(
        'slam_params_file',
        default_value=os.path.join(pkg_share, 'config', 'slam_toolbox_params.yaml'),
        description='Path to slam_toolbox parameters YAML',
    )
    declare_costmap_params = DeclareLaunchArgument(
        'costmap_params_file',
        default_value=os.path.join(pkg_share, 'config', 'nav2_costmap_2d_params.yaml'),
        description='Path to nav2_costmap_2d parameters YAML',
    )
    declare_ekf_params = DeclareLaunchArgument(
        'ekf_params_file',
        default_value=os.path.join(pkg_share, 'config', 'ekf_odom_imu.yaml'),
        description='Path to robot_localization EKF YAML',
    )
    declare_rviz_config = DeclareLaunchArgument(
        'rviz_config_file',
        default_value=os.path.join(pkg_share, 'config', 'slam_rviz.rviz'),
        description='Path to RViz2 configuration file',
    )

    time_sync_node = Node(
        package='ydlidar_x2_mapping',
        executable='sensor_time_sync.py',
        name='sensor_time_sync',
        output='screen',
    )

    rf2o_node = Node(
        package='rf2o_laser_odometry',
        executable='rf2o_laser_odometry_node',
        name='rf2o_laser_odometry',
        output='screen',
        parameters=[{
            'laser_scan_topic': '/scan_synced',
            'odom_topic': '/odom_rf2o',
            'publish_tf': False,
            'base_frame_id': 'base_link',
            'odom_frame_id': 'odom',
            'init_pose_from_topic': '',
            'freq': 12.0,
        }],
    )

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_params_file],
    )

    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_pkg_share, 'launch', 'online_async_launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'false',
            'slam_params_file': slam_params_file,
        }.items(),
    )

    global_costmap_node = Node(
        package='nav2_costmap_2d',
        executable='nav2_costmap_2d',
        name='global_costmap',
        namespace='global_costmap',
        output='screen',
        parameters=[costmap_params_file],
    )

    local_costmap_node = Node(
        package='nav2_costmap_2d',
        executable='nav2_costmap_2d',
        name='local_costmap',
        namespace='local_costmap',
        output='screen',
        parameters=[costmap_params_file],
    )

    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_costmap',
        output='screen',
        parameters=[
            {'use_sim_time': False},
            {'autostart': True},
            {'bond_timeout': 0.0},
            {
                'node_names': [
                    '/global_costmap/global_costmap',
                    '/local_costmap/local_costmap',
                ]
            },
        ],
    )

    trajectory_path_node = Node(
        package='ydlidar_x2_mapping',
        executable='trajectory_path_publisher.py',
        name='trajectory_path_publisher',
        output='screen',
        parameters=[{'base_frame': 'base_link', 'map_frame': 'map'}],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_file],
        additional_env={'QT_QPA_PLATFORM': 'xcb'},
        condition=IfCondition(use_rviz),
    )

    return LaunchDescription([
        declare_use_rviz,
        declare_slam_params,
        declare_costmap_params,
        declare_ekf_params,
        declare_rviz_config,
        time_sync_node,
        rf2o_node,
        ekf_node,
        slam_launch,
        global_costmap_node,
        local_costmap_node,
        lifecycle_manager,
        trajectory_path_node,
        rviz_node,
    ])
