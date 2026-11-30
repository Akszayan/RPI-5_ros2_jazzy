import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg_share = get_package_share_directory('ydlidar_x2_mapping')
    ydlidar_share = get_package_share_directory('ydlidar_ros2_driver')

    use_rviz = LaunchConfiguration('use_rviz')
    lidar_params_file = LaunchConfiguration('lidar_params_file')

    declare_use_rviz = DeclareLaunchArgument(
        'use_rviz',
        default_value='true',
        description='Launch RViz2 with SLAM & costmap view',
    )
    declare_lidar_params = DeclareLaunchArgument(
        'lidar_params_file',
        default_value=os.path.join(ydlidar_share, 'params', 'X2.yaml'),
        description='Path to YDLIDAR X2 driver parameters YAML',
    )

    ydlidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ydlidar_share, 'launch', 'ydlidar_launch.py')
        ),
        launch_arguments={'params_file': lidar_params_file}.items(),
    )

    mapping_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, 'launch', 'slam_mapping_remote.launch.py')
        ),
        launch_arguments={'use_rviz': use_rviz}.items(),
    )

    return LaunchDescription([
        declare_use_rviz,
        declare_lidar_params,
        ydlidar_launch,
        mapping_launch,
    ])
