"""纯可视化启动：robot_state_publisher + joint_state_publisher_gui + RViz2。

为什么单独做这个 launch（而不是用框架的 xacro_display / urdf_display）：
    * 框架的 display launch 会起 Gazebo（gzserver/gzclient）并 spawn 实体；
      真机栈不构建 Gazebo（见 YLR1D_ROS2/README 第七节），在容器里也没有 Gazebo；
    * 真机决策 launch（real_robot_decision.launch.py）需要 RobotConSys SDK 服务端在线，
      现场没有控制器时节点会反复重连，不利于"只想看模型"的场景。

本 launch 只做三件事，完全不依赖 SDK / Gazebo：
    1. 由 xacro 生成 URDF，起 robot_state_publisher（发布 Link_Base→… 全链 TF）；
    2. joint_state_publisher_gui 提供 30 关节滑杆（无 GUI 时可用 use_gui:=false）；
    3. RViz2 加载 decision_display.rviz。

RViz 空白问题的关键修复：
    decision_display.rviz 的 Fixed Frame 是 `map`，而纯可视化场景没有任何节点发布
    map→odom→Link_Base。缺少这条链时 RViz 会报 "Fixed Frame [map] does not exist"，
    整屏空白（这是容器/真机环境下"RViz 不显示"的最常见原因）。
    因此本 launch 默认 publish_fake_tf:=true，补一条静态 map→odom→Link_Base 恒等链。
    若与真实导航栈同时运行（真实栈自己发 odom→Link_Base），请设 publish_fake_tf:=false
    以免出现"一个子坐标系两个父节点"的 TF 冲突。

用法：
    ros2 launch bringup viz_only.launch.py
    ros2 launch bringup viz_only.launch.py use_gui:=false publish_fake_tf:=false
"""

import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """生成启动描述。"""
    desc_share = get_package_share_directory("ylr1d_description")

    # 复用框架自带的 xacro 处理逻辑（相对 ylr1d_description 安装路径，无硬编码绝对路径）
    sys.path.insert(0, os.path.join(desc_share, "launch", "python_utils"))
    from xacro_utils import process_xacro_to_urdf  # noqa: E402

    config_dir = os.path.join(desc_share, "config")
    robot_desc, _urdf_tmp_path = process_xacro_to_urdf(
        os.path.join(desc_share, "urdf", "ylr1d.xacro"),
        config_dir,
        os.path.join(config_dir, "controllers.yaml"),
    )

    default_rviz = os.path.join(desc_share, "rviz", "decision_display.rviz")

    declared = [
        DeclareLaunchArgument(
            "rviz_config",
            default_value=default_rviz,
            description="RViz 配置文件路径",
        ),
        DeclareLaunchArgument(
            "use_gui",
            default_value="true",
            description="是否启动 joint_state_publisher_gui 的滑杆窗口（无 GUI 环境设 false）",
        ),
        DeclareLaunchArgument(
            "publish_fake_tf",
            default_value="true",
            description="是否补发静态 map->odom->Link_Base 恒等 TF（RViz Fixed Frame 为 map 时需要）",
        ),
    ]

    # WSL/容器单机：loopback DDS，绕开 multicast 发现慢的问题（与框架 bringup 一致）
    set_loopback = SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "1")

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_desc, "use_sim_time": False}],
    )

    # 有 GUI：滑杆交互；无 GUI：直接发布全零关节位置，保证 TF 完整
    joint_state_publisher_gui = Node(
        package="joint_state_publisher_gui",
        executable="joint_state_publisher_gui",
        output="screen",
        condition=IfCondition(LaunchConfiguration("use_gui")),
    )
    joint_state_publisher = Node(
        package="joint_state_publisher",
        executable="joint_state_publisher",
        output="screen",
        parameters=[{"use_gui": False}],
        # 只在 use_gui:=false 时启动，避免与 GUI 版同时发布 /joint_states（重复发布会导致 TF 抖动）
        condition=UnlessCondition(LaunchConfiguration("use_gui")),
    )

    static_map_odom = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="viz_static_map_odom",
        output="screen",
        arguments=["0", "0", "0", "0", "0", "0", "map", "odom"],
        condition=IfCondition(LaunchConfiguration("publish_fake_tf")),
    )
    static_odom_base = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="viz_static_odom_base",
        output="screen",
        arguments=["0", "0", "0", "0", "0", "0", "odom", "Link_Base"],
        condition=IfCondition(LaunchConfiguration("publish_fake_tf")),
    )

    rviz2 = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", LaunchConfiguration("rviz_config")],
        parameters=[{"use_sim_time": False}],
        additional_env={"LIBGL_ALWAYS_SOFTWARE": "1"},
    )

    return LaunchDescription(
        declared
        + [
            set_loopback,
            robot_state_publisher,
            joint_state_publisher_gui,
            joint_state_publisher,
            static_map_odom,
            static_odom_base,
            rviz2,
        ]
    )
