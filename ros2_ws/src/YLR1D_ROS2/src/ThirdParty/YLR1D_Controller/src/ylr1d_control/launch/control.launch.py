"""控制层 launch —— 内嵌算法层仿真控制器（composition，默认路径）。

链路：
    上层 /desired_joint_states → 控制层采样保持 → /ctrl/<组>/input
    → 算法层纯控制器（ylr1d_algorithm sim_controller.launch.py，composition）
    → /ctrl/<组>/output（加速度）→ 控制层采样保持转发 /plant/<组>/cmd
    → 物理层仿真组件（plant_sim 积分）→ 5 组命令话题 → Gazebo
    （feedback 由控制层从感知层 /perception/joint_state 提取封装回发 /ctrl/<组>/feedback）

算法层与控制层节点经 composition 捆绑进同一进程（arm/chassis 两容器），
节点名用默认名（torso_sim / left_arm_sim / right_arm_sim / arm_control /
steering_sim / wheels_sim / chassis_control），与独立节点版一致。

pid 由算法层单一来源（{组}_node.hpp Params），限位/分组由 description joint_config.hpp，
控制层不加载。

用法:
    ros2 launch ylr1d_control control.launch.py            # composition（默认）
    ros2 launch ylr1d_control control_separate.launch.py   # 独立节点（调试/分离，需配算法层独立版）
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def _include(package_name: str, launch_file: str):
    """Include <package>/launch/<launch_file> by share directory."""
    pkg_share = get_package_share_directory(package_name)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, "launch", launch_file)
        ),
    )


def generate_launch_description():
    return LaunchDescription([
        _include("ylr1d_algorithm", "sim_controller.launch.py"),
    ])
