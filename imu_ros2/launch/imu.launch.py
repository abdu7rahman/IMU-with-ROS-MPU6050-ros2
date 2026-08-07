"""Bring up the micro-ROS agent and the IMU monitor together."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    serial_port = LaunchConfiguration('serial_port')
    baud = LaunchConfiguration('baud')
    publish_tf = LaunchConfiguration('publish_tf')

    return LaunchDescription([
        DeclareLaunchArgument(
            'serial_port', default_value='/dev/ttyUSB0',
            description='Serial device the board enumerates as.'),
        DeclareLaunchArgument(
            'baud', default_value='115200',
            description='micro-ROS serial transport baud rate.'),
        DeclareLaunchArgument(
            'publish_tf', default_value='true',
            description='Broadcast base_link -> imu_link from the orientation.'),

        Node(
            package='micro_ros_agent',
            executable='micro_ros_agent',
            name='micro_ros_agent',
            output='screen',
            arguments=['serial', '--dev', serial_port, '-b', baud],
        ),

        Node(
            package='imu_ros2',
            executable='imu_monitor',
            name='imu_monitor',
            output='screen',
            parameters=[{
                'publish_tf': ParameterValue(publish_tf, value_type=bool),
            }],
        ),
    ])
