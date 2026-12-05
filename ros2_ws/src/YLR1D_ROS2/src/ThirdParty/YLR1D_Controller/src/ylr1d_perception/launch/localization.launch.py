"""感知层定位 launch —— EKF 融合 + amcl 静态定位（规划层 P1，2026-08-15）。

在感知层既有节点（perception.launch.py，已出 /perception/odometry + /perception/sensors/radar/scan）
基础上补两级定位：

    map_server（nav2）── /map（nav_test 静态 map）──▶ amcl ── TF: map → odom
    /perception/odometry ──────────▶ ekf_filter_node（robot_localization）
    /perception/sensors/imu_data ──▶ ekf_filter_node
                                    └── /odom + TF: odom → Link_Base

TF 链：map → odom（amcl）→ Link_Base（ekf）→ ...（物理层 rsp 已有 base 下 TF）。
依赖：ros-humble-nav2-map-server / nav2-amcl / robot-localization（2026-08-15 已装）。

用法:
    ros2 launch ylr1d_perception localization.launch.py [loc_rviz:=false]
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _add_rviz(context):
    if LaunchConfiguration("loc_rviz").perform(context) != "true":
        return []
    desc = get_package_share_directory("ylr1d_description")
    # 2026-08-19：原 nav_test.rviz 已删除（死配置——仅本 loc_rviz 引用、从未启用），
    # 定位调试视角复用规划视角 nav_display.rviz（AMCL Pose/粒子云/costmap/scan 全有）。
    return [Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2_localization",
        output="screen",
        arguments=["-d", os.path.join(desc, "rviz", "nav_display.rviz")],
    )]


def generate_launch_description():
    pkg = get_package_share_directory("ylr1d_perception")
    desc = get_package_share_directory("ylr1d_description")

    map_server = Node(
        package="nav2_map_server",
        executable="map_server",
        name="map_server",
        output="screen",
        parameters=[{
            "yaml_filename": os.path.join(desc, "maps", "nav_test.yaml"),
            "use_sim_time": True,
        }],
    )

    # map_server / amcl 是 lifecycle 节点，需 lifecycle_manager 自动激活
    lifecycle_mgr = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_localization",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "autostart": True,
            "node_names": ["map_server", "amcl"],
        }],
    )

    amcl = Node(
        package="nav2_amcl",
        executable="amcl",
        name="amcl",
        output="screen",
        parameters=[os.path.join(pkg, "config", "amcl.yaml")],
    )

    # ekf_node 默认输出 /odometry/filtered → remap 到标准 /odom（nav2 约定）
    ekf = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        output="screen",
        parameters=[os.path.join(pkg, "config", "ekf.yaml")],
        remappings=[("/odometry/filtered", "/odom")],
    )

    return LaunchDescription([
        DeclareLaunchArgument("loc_rviz", default_value="false",
                              description="起 rviz2 查看 map/odom/TF（名 loc_rviz 防与规划层 rviz 冲突——launch include 共享 context，同名会被父层 rviz 覆盖）"),
        map_server,
        lifecycle_mgr,
        amcl,
        ekf,
        OpaqueFunction(function=_add_rviz),
    ])