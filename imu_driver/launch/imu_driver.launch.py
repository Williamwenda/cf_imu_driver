import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory('imu_driver'), 'config', 'imu_driver.yaml')

    config_arg = DeclareLaunchArgument(
        'config', default_value=default_config,
        description='Path to the parameter YAML file (edit it to switch '
                    'clock_sync mode and other flags)')

    return LaunchDescription([
        config_arg,
        Node(
            package='imu_driver',
            executable='imu_appchannel_driver',
            name='imu_appchannel_driver',
            output='screen',
            parameters=[LaunchConfiguration('config')],
        ),
    ])
