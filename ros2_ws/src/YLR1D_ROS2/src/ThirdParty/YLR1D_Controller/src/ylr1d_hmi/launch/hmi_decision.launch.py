import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """决策层 HMI：任务下拉框 + 手填参数 -> /decision/mission + 任务状态/健康显示。

    需 bringup_decision（物理+感知+定位+nav2+moveit+决策层）已起。用法：
        ros2 launch ylr1d_hmi hmi_decision.launch.py [rviz:=true]
    参数:
        rviz: 是否起决策状态 rviz2（decision_display.rviz：nav 视图 + DecisionStatusPanel）。
    """
    set_env = SetEnvironmentVariable("LIBGL_ALWAYS_SOFTWARE", "1")
    # 22.5：单独启动的 hmi 须与 bringup 树同 DDS 组（loopback）
    set_loopback = SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "1")
    desc_share = get_package_share_directory("ylr1d_description")
    rviz_cfg = os.path.join(desc_share, "rviz", "decision_display.rviz")
    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="false"),
        set_env,
        set_loopback,
        Node(
            package="ylr1d_hmi",
            executable="ylr1d_hmi_decision",
            name="ylr1d_hmi_decision",
            output="screen",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2_decision",
            arguments=["-d", rviz_cfg],
            condition=IfCondition(LaunchConfiguration("rviz")),
        ),
    ])