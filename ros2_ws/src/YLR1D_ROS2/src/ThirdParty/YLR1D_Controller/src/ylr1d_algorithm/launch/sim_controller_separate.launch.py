"""算法层仿真控制器 —— 独立节点版（节点分离，调试用）。

与 composition 版（sim_controller.launch.py）等价的控制行为，但 5 个仿真控制器
各为独立进程（独立可执行，各含 main）。WSL 下 Fast DDS 跨进程投递/时序抖动较大，
正式使用建议走 composition 版；本 launch 保留用于单节点调试 / 节点边界排查。

每个控制器 = 一组关节的「组合控制器 + 节点」一体（纯控制器，只算加速度）：
    订阅 /ctrl/<组>/input（期望）、/ctrl/<组>/feedback（感知层位置/速度）
    → 组合控制器（P=1 前馈 → 逐关节 PID，D 项 -kd·v 速度阻尼）
    → 发布 /ctrl/<组>/output（加速度 u）+ /ctrl/<组>/param、/ctrl/<组>/state（10Hz 展示）

组（与 description joint_config.hpp 的 kJointGroups 一致）：
    steering(位置4) wheels(速度4) torso(位置4) left_arm(位置9) right_arm(位置9)

参数：默认值全部编译期常量，在 {组}_node.hpp 的组合控制器 Params 中
（控制参数单一来源，不再有 config/<组>.yaml）；运行期调参经 /ctrl/<组>/command service。

用法:
    ros2 launch ylr1d_algorithm sim_controller_separate.launch.py
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    # (可执行名, 节点名)
    GROUPS = [
        ("steering_sim_node", "steering_sim"),
        ("wheel_sim_node", "wheels_sim"),
        ("torso_sim_node", "torso_sim"),
        ("left_arm_sim_node", "left_arm_sim"),
        ("right_arm_sim_node", "right_arm_sim"),
    ]
    nodes = [
        Node(
            package="ylr1d_algorithm",
            executable=exe,
            name=name,
            output="screen",
        )
        for exe, name in GROUPS
    ]
    return LaunchDescription(nodes)
