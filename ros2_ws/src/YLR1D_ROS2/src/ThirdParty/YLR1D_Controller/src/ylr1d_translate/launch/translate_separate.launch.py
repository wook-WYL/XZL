"""转译层独立节点 launch —— translate_server 单进程版（调试 / 分层启动用）。

与默认 composition 版（translate.launch.py）节点同名、接口一致；此处单起一个进程，
适合调试 / 分层启动（下层需已运行）：

    ros2 launch ylr1d_plant gazebo_position.launch.py
    ros2 launch ylr1d_control control.launch.py
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package="ylr1d_translate",
            executable="translate_server",
            name="translate_server",
            output="screen",
        ),
    ])
