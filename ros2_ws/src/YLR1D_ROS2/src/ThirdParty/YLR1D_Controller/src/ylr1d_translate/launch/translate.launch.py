"""转译层 launch —— composition 捆绑版（默认路径）。

跨包 composition：include 算法层 sim_controller.launch.py（算法层 5 仿真节点 +
控制层 2 采样保持节点，arm/chassis 两容器），再把转译层 translate_server 捆绑进
独立容器。控制层 / 算法层 / 转译层全部节点共享容器内 executor，规避 WSL Fast DDS
跨进程投递/时序抖动：

    arm_sim_container（component_container_mt）：
        torso_sim + left_arm_sim + right_arm_sim + arm_control
    chassis_sim_container（component_container_mt）：
        steering_sim + wheels_sim + chassis_control
    translate_container（component_container_mt）：
        translate_server

translate_server 节点名取自构造函数（TranslateNode 硬编码 translate_server），
与独立版 translate_separate.launch.py 一致，依赖该节点名的 launch/测试/HMI 无需改动。

用法:
    ros2 launch ylr1d_translate translate.launch.py          # composition（默认，含控制层+算法层）
    ros2 launch ylr1d_translate translate_separate.launch.py # 独立节点（调试/分离，需下层已起）
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def _include(package_name: str, launch_file: str):
    """Include <package>/launch/<launch_file> by share directory."""
    pkg_share = get_package_share_directory(package_name)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, "launch", launch_file)
        ),
    )


def generate_launch_description():
    # 算法层 5 仿真节点 + 控制层 2 采样保持节点（arm/chassis 两容器），复用既有组合
    sim = _include("ylr1d_algorithm", "sim_controller.launch.py")

    # 转译层单独容器（translate_server 组件）
    # B3（2026-08-14）：容器级 respawn 看门狗（同 sim_controller.launch.py，见该文件注释）。
    translate_container = ComposableNodeContainer(
        name="translate_container",
        namespace="",
        package="rclcpp_components",
        executable="component_container_mt",
        respawn=True,
        respawn_delay=2.0,
        composable_node_descriptions=[
            ComposableNode(package="ylr1d_translate",
                           plugin="ylr1d_translate::TranslateNode"),
        ],
    )
    return LaunchDescription([sim, translate_container])
