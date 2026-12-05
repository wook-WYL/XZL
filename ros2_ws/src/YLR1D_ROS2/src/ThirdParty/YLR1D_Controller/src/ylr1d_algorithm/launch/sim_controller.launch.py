"""算法层仿真控制器 —— composition 捆绑版（默认路径）。

用 rclcpp_components 把算法层 5 个仿真节点 + 控制层 2 个采样保持节点
捆绑进两个进程（容器），容器内共享 executor，规避 WSL Fast DDS 跨进程
投递/时序抖动：

    arm_container（component_container_mt）：
        torso_sim + left_arm_sim + right_arm_sim + arm_control
    chassis_container（component_container_mt）：
        steering_sim + wheels_sim + chassis_control

节点均不指定 name → 用组件构造函数默认节点名（SimNodeBase 硬编码
{组}_sim；控制节点 hardcode arm_control / chassis_control），与独立版
sim_controller_separate.launch.py 一致，依赖这些节点名的 launch/测试/HMI 无需改动。

每个控制器 = 一组关节的「组合控制器 + 节点」一体（纯控制器，只算加速度）：
    订阅 /ctrl/<组>/input（期望）、/ctrl/<组>/feedback（感知层位置/速度）
    → 组合控制器（P=1 前馈 → 逐关节 PID，D 项 -kd·v 速度阻尼）
    → 发布 /ctrl/<组>/output（加速度 u）+ /ctrl/<组>/param、/ctrl/<组>/state（10Hz 展示）

参数：默认值全部编译期常量，在 {组}_node.hpp 的组合控制器 Params 中；
运行期调参经 /ctrl/<组>/command service（set_param），无 ros2 param set 通道。

用法:
    ros2 launch ylr1d_algorithm sim_controller.launch.py          # composition（默认）
    ros2 launch ylr1d_algorithm sim_controller_separate.launch.py # 独立节点（调试/分离）
"""
from launch import LaunchDescription
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def generate_launch_description():
    # B3（2026-08-14）：容器级 respawn 看门狗——任一容器崩溃（段错误等）后 launch
    # 自动重启该容器并重载全部组件（respawn_delay 2s 防崩溃风暴），整条控制链路
    # 免人工拉起（P08/P09）。
    arm_container = ComposableNodeContainer(
        name="arm_sim_container",
        namespace="",
        package="rclcpp_components",
        executable="component_container_mt",
        respawn=True,
        respawn_delay=2.0,
        composable_node_descriptions=[
            ComposableNode(package="ylr1d_algorithm",
                           plugin="ylr1d_algorithm::TorsoSimNode"),
            ComposableNode(package="ylr1d_algorithm",
                           plugin="ylr1d_algorithm::LeftArmSimNode"),
            ComposableNode(package="ylr1d_algorithm",
                           plugin="ylr1d_algorithm::RightArmSimNode"),
            ComposableNode(package="ylr1d_control",
                           plugin="ylr1d_control::ArmControlNode",
                           parameters=[{"loop_hz": 100.0}]),
        ],
    )
    chassis_container = ComposableNodeContainer(
        name="chassis_sim_container",
        namespace="",
        package="rclcpp_components",
        executable="component_container_mt",
        respawn=True,
        respawn_delay=2.0,
        composable_node_descriptions=[
            ComposableNode(package="ylr1d_algorithm",
                           plugin="ylr1d_algorithm::SteeringSimNode"),
            ComposableNode(package="ylr1d_algorithm",
                           plugin="ylr1d_algorithm::WheelSimNode"),
            ComposableNode(package="ylr1d_control",
                           plugin="ylr1d_control::ChassisControlNode",
                           parameters=[{"loop_hz": 100.0}]),
        ],
    )
    return LaunchDescription([arm_container, chassis_container])
