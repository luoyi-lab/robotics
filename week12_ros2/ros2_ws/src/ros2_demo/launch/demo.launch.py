"""W12 Day 2 · 一条命令起 traj_pub + state_sub

跑：
    ros2 launch ros2_demo demo.launch.py
    ros2 launch ros2_demo demo.launch.py amplitude:=0.3 freq:=1.0
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    amplitude = LaunchConfiguration('amplitude')
    freq = LaunchConfiguration('freq')

    return LaunchDescription([
        DeclareLaunchArgument('amplitude', default_value='0.5'),
        DeclareLaunchArgument('freq', default_value='0.5'),

        Node(
            package='ros2_demo',
            executable='traj_pub',
            name='traj_pub',
            output='screen',
            parameters=[{'amplitude': amplitude, 'freq': freq}],
        ),
        Node(
            package='ros2_demo',
            executable='state_sub',
            name='state_sub',
            output='screen',
        ),
    ])
