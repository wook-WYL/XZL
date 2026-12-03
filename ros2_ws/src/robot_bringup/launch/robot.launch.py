"""机器人系统统一启动入口（第一阶段）。

启动内容：
    * robot_status      —— 发布 /robot/status，提供 /robot/set_mode 服务
    * status_listener   —— 订阅状态并周期性打印摘要（可用 with_listener:=false 关闭）

用法：
    ros2 launch robot_bringup robot.launch.py
    ros2 launch robot_bringup robot.launch.py with_listener:=false
    ros2 launch robot_bringup robot.launch.py log_level:=debug

后续扩展（不在第一阶段实现）：
    设备层、感知层、导航层、任务层节点按模块在本文件追加，
    始终保证"一个入口启动整机"，便于 systemd/docker compose 统一管理。
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """生成启动描述。"""
    bringup_share = FindPackageShare("robot_bringup")
    default_config = PathJoinSubstitution([bringup_share, "config", "robot.yaml"])

    declared_arguments = [
        DeclareLaunchArgument(
            "config_file",
            default_value=default_config,
            description="节点参数文件路径（YAML）",
        ),
        DeclareLaunchArgument(
            "with_listener",
            default_value="true",
            description="是否启动状态监听节点（调试/演示用，生产环境可关闭）",
        ),
        DeclareLaunchArgument(
            "log_level",
            default_value="info",
            description="节点日志级别：debug / info / warn / error",
        ),
    ]

    config_file = LaunchConfiguration("config_file")
    log_level = LaunchConfiguration("log_level")
    with_listener = LaunchConfiguration("with_listener")

    # use_sim_time 固定为 false：第一阶段不使用仿真时钟
    status_node = Node(
        package="robot_demo",
        executable="status_node",
        name="robot_status",
        output="screen",
        parameters=[config_file, {"use_sim_time": False}],
        arguments=["--ros-args", "--log-level", log_level],
    )

    status_listener = Node(
        package="robot_demo",
        executable="status_listener",
        name="status_listener",
        output="screen",
        parameters=[config_file],
        arguments=["--ros-args", "--log-level", log_level],
        condition=IfCondition(with_listener),
    )

    return LaunchDescription(
        declared_arguments
        + [
            LogInfo(msg="启动机器人基础系统：状态链路（robot_status + status_listener）"),
            status_node,
            status_listener,
        ]
    )
