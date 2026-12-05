
from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node


def generate_launch_description():
    """传感器 HMI：感知层版（ylr1d_hmi_sensor，订阅 /perception/sensors/* +
    /perception/hmi/joints/<组> 5 组分话题，纯原始 position/velocity）。
    bringup 0s 已并感知层，与直连版（订阅 Gazebo 原始话题）内容基本重合，故只起
    一个窗口；直连版可执行仍保留（ros2 run ylr1d_hmi ylr1d_hmi_sensor_direct
    可单独调试）。感知层未启动时面板空转。"""
    set_env = SetEnvironmentVariable("LIBGL_ALWAYS_SOFTWARE", "1")

    
    # ROS_LOCALHOST_ONLY 与 bringup 一致（2026-08-18 实测定论）
    set_loopback = SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "1")
    return LaunchDescription([
        set_env,
        set_loopback,
        Node(
            package="ylr1d_hmi",
            executable="ylr1d_hmi_sensor",
            name="ylr1d_hmi_sensor",
            output="screen",
        ),
    ])
