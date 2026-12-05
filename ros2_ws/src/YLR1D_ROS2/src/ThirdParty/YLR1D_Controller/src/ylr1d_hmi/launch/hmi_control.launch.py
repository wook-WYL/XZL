from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node


def generate_launch_description():
    """控制层 HMI：观测 /joint_states，向控制层发 /desired_joint_states。"""
    set_env = SetEnvironmentVariable(
        "LIBGL_ALWAYS_SOFTWARE", "1"
    )
    # ROS_LOCALHOST_ONLY 与 bringup 一致：单独启动的 hmi 须与 bringup 树同组（2026-08-18 实测定论）
    set_loopback = SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "1")
    return LaunchDescription([
        set_env,
        set_loopback,
        Node(
            package="ylr1d_hmi",
            executable="ylr1d_hmi_control",
            name="ylr1d_hmi_control",
            output="screen",
        ),
    ])
