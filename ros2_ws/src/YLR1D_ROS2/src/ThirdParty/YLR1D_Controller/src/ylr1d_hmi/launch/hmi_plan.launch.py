from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node


def generate_launch_description():
    """规划层 HMI：模拟决策层下发 NavigateToPose 目标 + 导航状态显示。

    需 bringup_plan_nav（含定位 + nav2）已起。用法：
        ros2 launch ylr1d_hmi hmi_plan.launch.py
    """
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
            executable="ylr1d_hmi_plan",
            name="ylr1d_hmi_plan",
            output="screen",
        ),
    ])