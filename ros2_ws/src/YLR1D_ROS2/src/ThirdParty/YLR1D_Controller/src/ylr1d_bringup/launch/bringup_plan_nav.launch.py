"""规划层导航栈（bringup_plan_nav）——nav2 导航专用编排（2026-08-16 从 bringup_plan 拆分）。

与 bringup_plan_moveit 并列，**互不干扰**（两者都含物理层 Gazebo，受单实例互斥锁保护
不能同时起；单独测试导航只起本栈，不用起 moveit 相关内容）。

与 bringup_control / bringup_translate 并列，**不改动**既有两个（plan 层运行时
translate HMI 会发 action 抢控制权、sensor HMI 也没必要，故不聚合 HMI）。

聚合：
    ylr1d_plant           gazebo_position.launch.py      物理层（Gazebo + ros2_control）
    ylr1d_perception      perception.launch.py           感知层（反馈源 /perception/joint_state）
    ylr1d_perception      localization.launch.py         定位（map_server + amcl + EKF → /odom + TF）
    ylr1d_translate       translate.launch.py            转译层（跨包 composition：控制+算法+转译）
    ylr1d_plan_nav        nav.launch.py                  nav2 导航栈 + cmd_vel_bridge + 规划 rviz2
    ylr1d_hmi             hmi_plan.launch.py            规划 HMI（下发 NavigateToPose + 节点状态 + 运动可视化）

启动时序（固定时延分层，与既有 bringup 一致）：
    0s   物理层 + 感知层 + 定位（EKF/amcl 依赖感知层 odometry/scan，0s 起等数据）
    30s  转译层跨包 composition（控制层 + 算法层 + 转译层）
    40s  nav2 导航栈 + cmd_vel_bridge（依赖 /odom + /map + /scan 就绪）
    50s  规划 HMI（决策层下发 NavigateToPose，依赖 nav2 已激活）

链路：决策/上层 → NavigateToPose → nav2 → /cmd_vel → cmd_vel_bridge
      → ChassisMove action → 转译层 → /desired_joint_states → 控制层闭环

用法:
    ros2 launch ylr1d_bringup bringup_plan_nav.launch.py [world:=nav_test.world] [rviz:=false]

参数:
    world: Gazebo 世界文件名（默认 empty.world；导航用 nav_test.world）。
    rviz: 是否起规划 rviz2（默认 true；起则显示 map/路径/TF）。
"""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

# B5：bringup 单实例互斥锁（并行实例抢 Gazebo 11345 端口，见 Problems.md P21；
# 实现在 launch/python_utils/bringup_lock.py，随 launch 安装）。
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


def generate_launch_description():
    """规划层导航栈（物理 + 感知 + 定位 + 控制/算法/转译 + nav2 + bridge）。"""
    acquire_bringup_lock()

    world_arg = LaunchConfiguration("world")
    declare_world = DeclareLaunchArgument(
        "world", default_value="empty.world",
        description="World file name passed to ylr1d_plant gazebo_position.launch.py")
    declare_rviz = DeclareLaunchArgument(
        "rviz", default_value="true",
        description="起规划 rviz2（nav_display.rviz：map/costmap/scan/路径/定位；nav.launch.py 内 rviz:= 透传）")

    # A5：ROS_LOCALHOST_ONLY 顶层统一注入（与既有 bringup 一致）
    set_loopback = SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "1")
    # nav 测试不需要相机：注入 YLR1D_DISABLE_CAMERAS=1（plant launch 将相机 update_rate
    # 置 0 禁用软渲染，gzserver CPU 从 ~12 核降到 ~2 核；感知层 image/pointcloud 接收
    # 节点会无数据（health 报警），导航核心链路 joint_states/odom/scan/imu 不受影响）。
    set_no_cam = SetEnvironmentVariable("YLR1D_DISABLE_CAMERAS", "1")
    return LaunchDescription([
        set_loopback,
        set_no_cam,
        make_release_action(),
        declare_world,
        declare_rviz,
        # 0s：物理层 + 感知层 + 定位（反馈源与 /odom /map /scan 就绪）。
        # plant 自带 rviz 关闭（plant_rviz:=false）——避免与规划 rviz 重复打开（用户反馈）；
        # 注意：参数名必须用 plant_rviz（plant 独有），不能用 rviz——launch include 共享 context，
        # 传 ("rviz", "false") 会把本 bringup 的 rviz 参数（默认 true，控制 nav rviz）覆盖成 false，
        # 导致 nav.launch.py 的规划 rviz 不启动（2026-08-16 实测踩坑）。
        # 规划视角统一用 nav.launch.py 的 nav_display.rviz（40s 起，纯观测）。
        _include("ylr1d_plant", "gazebo_position.launch.py",
                 [("world", world_arg), ("plant_rviz", "false")]),
        _include("ylr1d_perception", "perception.launch.py"),
        _include("ylr1d_perception", "localization.launch.py"),
        # 30s：转译层跨包 composition（控制层 + 算法层 + 转译层）
        TimerAction(period=30.0, actions=[
            _include("ylr1d_translate", "translate.launch.py"),
        ]),
        # 40s：nav2 导航栈 + cmd_vel_bridge + 规划 rviz2
        TimerAction(period=40.0, actions=[
            _include("ylr1d_plan_nav", "nav.launch.py", [("rviz", LaunchConfiguration("rviz"))]),
        ]),
        # 50s：规划 HMI（决策层下发 NavigateToPose + 节点状态 + 运动可视化；依赖 nav2 已激活）
        TimerAction(period=50.0, actions=[
            _include("ylr1d_hmi", "hmi_plan.launch.py"),
        ]),
    ])