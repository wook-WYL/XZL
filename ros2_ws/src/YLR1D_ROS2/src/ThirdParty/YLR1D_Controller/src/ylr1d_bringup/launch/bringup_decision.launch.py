"""决策层全栈 bringup（bringup_decision）——决策层演示专用编排（2026-08-21）。

完整任务（底座相对移动 + 机械臂末端相对移动）需要 **nav2 与 MoveIt2 同栈**——
现行 bringup_plan_nav / bringup_plan_moveit 为互斥拆分（都含 Gazebo，受单实例互斥锁保护），
故新增本栈；**原有四个 bringup 保留不动**（用户 2026-08-21 评审确认）。

聚合：
    ylr1d_plant       gazebo_position.launch.py      物理层（Gazebo + ros2_control）
    ylr1d_perception  perception.launch.py           感知层（反馈源 /perception/joint_state）
    ylr1d_perception  localization.launch.py         定位（map_server + amcl + EKF → /odom + TF）
    ylr1d_translate   translate.launch.py            转译层（跨包 composition：控制+算法+转译）
    ylr1d_plan_nav    nav.launch.py                  nav2 导航栈 + cmd_vel_bridge
    ylr1d_plan_moveit moveit.launch.py               move_group + moveit_bridge + moveit_goal_server
    ylr1d_decision    decision.launch.py             决策层（三层 composition：mission_server + decision + plan_client）

启动时序（固定时延分层，与既有 bringup 一致）：
    0s   物理层 + 感知层 + 定位（feedback /odom /map /scan 就绪）
    30s  转译层跨包 composition（控制层 + 算法层 + 转译层）
    40s  nav2 + moveit 同层（完整任务需双栈；move_group 慢初始化 ~100s，
         首个 moveit_move 失败由决策层 BT Retry 兜底）
    50s  决策层 composition（mission_server + decision + plan_client）

链路：决策层 Mission -> /decision/run -> BT 叶子（TF 当前位姿 + 增量 -> 绝对目标）
      -> /decision/plan/* -> plan_client -> /navigate_to_pose 或 /plan/moveit/moveit_move
      -> 转译层 -> 控制层闭环（规划层以下链路与既有 bringup 完全一致）。

用法:
    ros2 launch ylr1d_bringup bringup_decision.launch.py [world:=nav_test.world] [rviz:=false]

参数:
    world: Gazebo 世界文件名（默认 nav_test.world）。
    rviz: 是否起规划 rviz（默认 false——测试优先、省 CPU；演示时可开）。
"""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable, TimerAction
from launch.conditions import IfCondition
from launch_ros.actions import Node
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

# B5：bringup 单实例互斥锁（与四个既有 bringup 共用同一把锁）。
sys.path.insert(0, os.path.join(
    get_package_share_directory("ylr1d_bringup"), "launch", "python_utils"))
from bringup_lock import acquire_bringup_lock, make_release_action


def _include(package_name: str, launch_file: str, launch_arguments=None):
    """Include <package>/launch/<launch_file> by share directory."""
    pkg_share = get_package_share_directory(package_name)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, "launch", launch_file)
        ),
        launch_arguments=list(launch_arguments or []),
    )


def _decision_rviz_node():
    """单一决策 rviz：nav 视图 + RobotModel（/robot_description）+ 决策/plan 状态面板。

    配置归属 description 层（ylr1d_description/rviz/decision_display.rviz，用户可调布局
    的权威文件为 <WS_ROOT>/decision_display.rviz）；WSL 软渲染必须 LIBGL_ALWAYS_SOFTWARE=1。
    """
    desc = get_package_share_directory("ylr1d_description")
    root_rviz = os.path.join(
        os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(desc)))),
        "decision_display.rviz")
    rviz_cfg = root_rviz if os.path.exists(root_rviz) else os.path.join(desc, "rviz", "decision_display.rviz")
    return Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2_decision",
        output="screen",
        parameters=[{"use_sim_time": True}],
        arguments=["-d", rviz_cfg],
        additional_env={"LIBGL_ALWAYS_SOFTWARE": "1"},
        condition=IfCondition(LaunchConfiguration("rviz")),
    )


def generate_launch_description():
    """决策层全栈（物理 + 感知 + 定位 + 转译 + nav2 + moveit + 决策层）。"""
    acquire_bringup_lock()

    world_arg = LaunchConfiguration("world")
    declare_world = DeclareLaunchArgument(
        "world", default_value="nav_test.world",
        description="World file name passed to ylr1d_plant gazebo_position.launch.py")
    declare_rviz = DeclareLaunchArgument(
        "rviz", default_value="true",
        description="起**单一**决策 rviz（nav 视图 + RobotModel + 决策/plan 状态面板；"
                    "nav/moveit 自身的 rviz 恒关闭——'只要一个 rviz'）")
    declare_hmi = DeclareLaunchArgument(
        "hmi", default_value="true",
        description="起决策 HMI（任务下拉框 + 参数表单，Qt 窗口需图形界面）")

    # A5：ROS_LOCALHOST_ONLY 顶层统一注入（与既有 bringup 一致）
    set_loopback = SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "1")
    # 决策层演示不需要相机：与 plan_nav/plan_moveit 一致禁用（gzserver CPU 显著下降）；
    # 后续视觉抓取需要时去掉。
    set_no_cam = SetEnvironmentVariable("YLR1D_DISABLE_CAMERAS", "1")
    return LaunchDescription([
        set_loopback,
        set_no_cam,
        make_release_action(),
        declare_world,
        declare_rviz,
        declare_hmi,
        # 0s：物理层 + 感知层 + 定位
        _include("ylr1d_plant", "gazebo_position.launch.py",
                 [("world", world_arg), ("plant_rviz", "false")]),
        _include("ylr1d_perception", "perception.launch.py"),
        _include("ylr1d_perception", "localization.launch.py"),
        # 30s：转译层跨包 composition（控制层 + 算法层 + 转译层）
        TimerAction(period=30.0, actions=[
            _include("ylr1d_translate", "translate.launch.py"),
        ]),
        # 40s：nav2 + moveit 同层（完整任务需双栈；两者 rviz 恒 false——
        #      单一决策 rviz 在 50s 起，见下）
        TimerAction(period=40.0, actions=[
            _include("ylr1d_plan_nav", "nav.launch.py", [("rviz", "false")]),
            _include("ylr1d_plan_moveit", "moveit.launch.py",
                     [("rviz", "false"), ("use_sim_time", "true")]),
        ]),
        # 50s：决策层 composition
        TimerAction(period=50.0, actions=[
            _include("ylr1d_decision", "decision.launch.py", [("use_sim_time", "true")]),
        ]),
        # 单一决策 rviz（顶层直接起，rviz 是观察者、早起无害——同 plan 层 rviz 即时启动模式；
        # 避免 Node 塞 TimerAction 的装配不确定性）
        _decision_rviz_node(),
        # 55s：决策 HMI（hmi:=true 时起；单一决策 rviz 已在 50s 起）
        TimerAction(period=55.0, actions=[
            _include("ylr1d_hmi", "hmi_decision.launch.py"),
        ], condition=IfCondition(LaunchConfiguration("hmi"))),
    ])