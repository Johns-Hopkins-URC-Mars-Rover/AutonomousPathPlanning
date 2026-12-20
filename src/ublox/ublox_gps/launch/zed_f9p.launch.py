"""Launch the rover's u-blox ZED-F9P receiver on /gps/fix."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Start the ZED-F9P driver with rover-safe defaults."""
    default_params = os.path.join(
        get_package_share_directory('ublox_gps'), 'config', 'zed_f9p.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='ZED-F9P parameter file.',
        ),
        DeclareLaunchArgument(
            'device',
            default_value='/dev/ttyACM0',
            description='Serial device exposed by the simpleRTK2B receiver.',
        ),
        DeclareLaunchArgument(
            'fix_topic',
            default_value='/gps/fix',
            description='sensor_msgs/msg/NavSatFix output topic.',
        ),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(
            package='ublox_gps',
            executable='ublox_gps_node',
            name='ublox_gps_node',
            namespace='/gps',
            output='screen',
            parameters=[
                LaunchConfiguration('params_file'),
                {
                    'device': LaunchConfiguration('device'),
                    'use_sim_time': LaunchConfiguration('use_sim_time'),
                },
            ],
            remappings=[
                ('~/fix', LaunchConfiguration('fix_topic')),
                ('~/fix_velocity', '/gps/fix_velocity'),
                ('~/navpvt', '/gps/navpvt'),
            ],
        ),
    ])
