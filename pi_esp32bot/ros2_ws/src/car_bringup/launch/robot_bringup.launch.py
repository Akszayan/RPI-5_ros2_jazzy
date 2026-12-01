import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    bringup_share = get_package_share_directory('car_bringup')
    ydlidar_share = get_package_share_directory('ydlidar_ros2_driver')

    imu_filter_config = os.path.join(bringup_share, 'config', 'imu_filter.yaml')

    ydlidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ydlidar_share, 'launch', 'ydlidar_launch.py')
        )
    )

    serial_bridge_node = Node(
        package='car_bringup',
        executable='esp32_serial_bridge.py',
        name='esp32_serial_bridge',
        output='screen',
        parameters=[
            {'port': '/dev/esp32_car'},
            {'baudrate': 460800},
            {'imu_frame_id': 'imu_link'},
            {'wheel_separation': 0.18},
            {'max_linear_vel': 0.45},
            {'max_angular_vel': 2.0},
            {'min_pwm': 120},
            {'max_pwm': 255},
            {'cmd_timeout_sec': 0.30},
        ],
    )

    imu_tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_pub_imu',
        arguments=[
            '--x', '0', '--y', '0', '--z', '0.05',
            '--qx', '0', '--qy', '0', '--qz', '0', '--qw', '1',
            '--frame-id', 'base_link', '--child-frame-id', 'imu_link',
        ],
    )

    imu_filter_node = Node(
        package='imu_filter_madgwick',
        executable='imu_filter_madgwick_node',
        name='imu_filter_madgwick',
        output='screen',
        parameters=[imu_filter_config],
    )

    return LaunchDescription([
        ydlidar_launch,
        serial_bridge_node,
        imu_tf_node,
        imu_filter_node,
    ])
