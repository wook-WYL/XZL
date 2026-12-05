from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node


def generate_launch_description():
    """规划层机械臂 HMI：下发 MoveIt 规划指令（末端位姿 / 夹爪）+ 执行状态（当前位姿 / 规划结果）。

    需 bringup_plan_moveit（物理 + 感知 + 转译 + move_group + moveit_bridge）已起。
    用法：
        ros2 launch ylr1d_hmi hmi_moveit.launch.py
    注意：必须注入 ROS_LOCALHOST_ONLY=1（与 bringup 一致，否则单独启动的 hmi 与
    bringup 树不在同一 DDS 组、看不到 bridge，2026-08-18 实测定论）。
    """
    set_env = SetEnvironmentVariable(
        "LIBGL_ALWAYS_SOFTWARE", "1"
    )
    set_loopback = SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "1")
    return LaunchDescription([
        set_env,
        set_loopback,
        Node(
            package="ylr1d_hmi",
            executable="ylr1d_hmi_moveit",
            name="ylr1d_hmi_moveit",
            output="screen",
        ),
    ])