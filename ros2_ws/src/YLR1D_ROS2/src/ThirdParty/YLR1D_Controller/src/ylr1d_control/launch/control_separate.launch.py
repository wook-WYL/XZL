"""控制层 —— 独立节点版（节点分离，调试用）。

与默认 composition 版（control.launch.py，内嵌算法层 sim_controller）不同，
此处单起控制层 2 个采样保持 / 通信节点（chassis_control + arm_control），
不含算法层——需配合算法层独立版一并启动才闭环：

    ros2 launch ylr1d_algorithm sim_controller_separate.launch.py

WSL 下 Fast DDS 跨进程投递/时序抖动较大，正式使用建议走 composition 版
（control.launch.py / translate.launch.py）；本 launch 保留用于单节点调试 /
节点边界排查。

链路：
    上层 /desired_joint_states → 控制层采样保持 → /ctrl/<组>/input
    → 算法层纯控制器（独立可执行）→ /ctrl/<组>/output（加速度）
    → 控制层采样保持转发 /plant/<组>/cmd → 物理层仿真组件（plant_sim 积分）
    （feedback 由控制层从感知层 /perception/joint_state 提取封装回发 /ctrl/<组>/feedback）

用法:
    ros2 launch ylr1d_control control_separate.launch.py
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package="ylr1d_control",
            executable="chassis_control",
            name="chassis_control",
            output="screen",
        ),
        Node(
            package="ylr1d_control",
            executable="arm_control",
            name="arm_control",
            output="screen",
        ),
    ])
