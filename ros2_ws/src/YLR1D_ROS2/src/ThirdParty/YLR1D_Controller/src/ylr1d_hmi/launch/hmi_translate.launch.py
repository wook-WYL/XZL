
from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node


def generate_launch_description():
    """转译层 HMI：向 ylr1d_translate 发送 action goal（/chassis_move /arm_move /gripper_move）。"""
    set_env = SetEnvironmentVariable("LIBGL_ALWAYS_SOFTWARE", "1")

    
    # ROS_LOCALHOST_ONLY 与 bringup 一致（2026-08-18 实测定论）
    set_loopback = SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "1")
    return LaunchDescription([
        set_env,
        set_loopback,
        Node(
            package="ylr1d_hmi",
            executable="ylr1d_hmi_translate",
            name="ylr1d_hmi_translate",
            output="screen",
        ),
    ])
