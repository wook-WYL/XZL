"""决策层 composition（三层三节点一容器，v3）。

三个节点：
  mission_server（顶层 外部接口）/ decision（中层 BT 引擎）/ plan_client（下层 规划层对接）
经层间 action 通信（/decision/run、/decision/plan/*），composition 共享 executor（MT）。

用法: ros2 launch ylr1d_decision decision.launch.py
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false",
                              description="真实仿真栈须 true（bringup_decision 传入）"),
        # 22.5：单独启动须与 bringup 树同 DDS 组（loopback）
        SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "1"),
        ComposableNodeContainer(
            name="decision_container",
            namespace="",
            package="rclcpp_components",
            executable="component_container_mt",
            composable_node_descriptions=[
                ComposableNode(package="ylr1d_decision",
                               plugin="ylr1d_decision::MissionServer",
                               name="mission_server",
                               parameters=[{"use_sim_time": use_sim_time}]),
                ComposableNode(package="ylr1d_decision",
                               plugin="ylr1d_decision::DecisionNode",
                               name="decision",
                               parameters=[{"use_sim_time": use_sim_time}]),
                ComposableNode(package="ylr1d_decision",
                               plugin="ylr1d_decision::PlanClient",
                               name="plan_client",
                               parameters=[{"use_sim_time": use_sim_time}]),
            ],
            output="screen",
        ),
    ])