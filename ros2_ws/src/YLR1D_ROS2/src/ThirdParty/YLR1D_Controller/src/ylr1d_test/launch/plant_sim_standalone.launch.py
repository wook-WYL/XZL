"""plant_sim 独立组件容器（B1 故障注入测试用，脱离 Gazebo）。

plant_sim 是纯积分器（不依赖 Gazebo 引擎）：订阅感知层清洗后关节状态
/perception/sensors/joint_states 初始化 + /plant/<组>/cmd 加速度积分，
发布 *_controller/commands 与 /health/plant_sim。此 launch 单独起 plant_container
加载 PlantSim 组件，供 ylr1d_test fault_inject_test 注入 E_STOP 三态验证
（AWAITING_ACCEL / OK / E_STOP），不并入 bringup、不启动 Gazebo。

用法:
    ros2 launch ylr1d_test plant_sim_standalone.launch.py
"""
from launch import LaunchDescription
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def generate_launch_description():
    container = ComposableNodeContainer(
        name="plant_sim_fi_container",
        namespace="",
        package="rclcpp_components",
        executable="component_container_mt",
        composable_node_descriptions=[
            ComposableNode(package="ylr1d_plant",
                           plugin="ylr1d_plant::PlantSim",
                           name="plant_sim"),
        ],
        output="screen",
    )
    return LaunchDescription([container])