"""W12 Day 4 · 一条命令起三节点：mpc_node + pid_node + sim_node

跑：
    ros2 launch ros2_py_sim sim_demo.launch.py
"""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='ros2_py_sim',
            executable='mpc_node',
            name='mpc_node',
            output='screen',
        ),
        Node(
            package='ros2_cpp_pid',
            executable='pid_node',
            name='pid_node',
            output='screen',
        ),
        Node(
            package='ros2_py_sim',
            executable='sim_node',
            name='sim_node',
            output='screen',
        ),
    ])
