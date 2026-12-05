"""nav2 底座导航 launch（规划层 P2，2026-08-15）。

组成：
  - nav2 导航栈：planner_server + controller_server + bt_navigator + behavior_server
  - cmd_vel_bridge（本包）：nav2 /cmd_vel → 转译层 /chassis_move
  - rviz2（规划视角，独立实例，Nav2 面板 + map/路径显示）

**不含 localization**（map_server/amcl/EKF）：定位由感知层 localization.launch.py 提供
（bringup_plan_nav 已在 0s 起；独立用本 launch 时需 localization 已起或自行 include）。

前置：物理层（Gazebo）+ 感知层（perception + localization）+ 转译层（translate）已起。
用法:
    ros2 launch ylr1d_plan_nav nav.launch.py [rviz:=false]
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _add_rviz(context):
    if LaunchConfiguration("rviz").perform(context) != "true":
        return []
    desc = get_package_share_directory("ylr1d_description")
    # rviz 配置：优先用户权威文件 <WS_ROOT>/nav_display.rviz（用户在此调布局），
    # 否则包内 ylr1d_description/rviz/nav_display.rviz。WS 根 = install/<pkg>/share/<pkg> 上溯 4 级。
    root_rviz = os.path.join(
        os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(desc)))),
        "nav_display.rviz")
    rviz_cfg = root_rviz if os.path.exists(root_rviz) else os.path.join(desc, "rviz", "nav_display.rviz")
    # 规划视角 rviz（导航观测，无按钮仅显示；WSL 软渲染必须 LIBGL_ALWAYS_SOFTWARE=1）
    return [Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2_nav",
        output="screen",
        parameters=[{"use_sim_time": True}],
        arguments=["-d", rviz_cfg],
        additional_env={"LIBGL_ALWAYS_SOFTWARE": "1"},
    )]


def generate_launch_description():
    pkg = get_package_share_directory("ylr1d_plan_nav")
    params = os.path.join(pkg, "config", "nav2_params.yaml")

    # nav2 核心节点（参数从 nav2_params.yaml 按命名空间加载）
    planner = Node(package="nav2_planner", executable="planner_server",
                   name="planner_server", output="screen",
                   parameters=[params])
    controller = Node(package="nav2_controller", executable="controller_server",
                      name="controller_server", output="screen",
                      parameters=[params])
    bt = Node(package="nav2_bt_navigator", executable="bt_navigator",
              name="bt_navigator", output="screen", parameters=[params])
    behavior = Node(package="nav2_behaviors", executable="behavior_server",
                    name="behavior_server", output="screen", parameters=[params])
    # 生命周期管理器：激活全部 nav2 节点（最小栈：planner/controller/bt/behavior；
    # smoother/velocity_smoother 早期不启用——P2 快速验证优先，bridge 直接订阅 controller /cmd_vel）
    lifecycle = Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
                     name="lifecycle_manager_navigation", output="screen",
                     parameters=[{
                         "use_sim_time": True,
                         "autostart": True,
                         "node_names": ["planner_server", "controller_server",
                                        "bt_navigator", "behavior_server"],
                     }])

    # cmd_vel_bridge：nav2 cmd_vel → 转译层 chassis_move
    bridge = Node(package="ylr1d_plan_nav", executable="cmd_vel_bridge",
                  name="cmd_vel_bridge", output="screen")

    ld = LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true"),
        planner,
        controller,
        bt,
        behavior,
        lifecycle,
        bridge,
        OpaqueFunction(function=_add_rviz),
    ])
    return ld