"""规划层机械臂栈（bringup_plan_moveit）——MoveIt2 机械臂规划专用编排（2026-08-16）。

与 bringup_plan_nav 并列，**互不干扰**（两者都含物理层 Gazebo，受单实例互斥锁保护
不能同时起；单独测试机械臂只起本栈，不用起定位/nav2）。

机械臂规划（P3 MoveIt2）**独立**栈：物理层 + 感知层（关节反馈）+ 转译层
（控制+算法+转译，驱动机械臂运动）+ MoveIt 规划（move_group + moveit_bridge + moveit_goal_server）。

聚合：
    ylr1d_plant           gazebo_position.launch.py      物理层（Gazebo + ros2_control，含机器人 rviz）
    ylr1d_perception      perception.launch.py           感知层（反馈源 /perception/joint_state）
    ylr1d_translate       translate.launch.py            转译层（跨包 composition：控制+算法+转译）
    ylr1d_plan_moveit     moveit.launch.py               MoveIt 规划（一次起 move_group + moveit_bridge + moveit_goal_server）

启动时序（固定时延分层）：
    0s   物理层 + 感知层（反馈源 /perception/joint_state 就绪）
    30s  转译层跨包 composition（控制层 + 算法层 + 转译层）
    40s  MoveIt 机械臂规划（moveit.launch.py：move_group + moveit_bridge + moveit_goal_server）

链路：
    MoveIt2 → moveit_bridge → ArmMove/GripperMove action → 转译层 → /desired_joint_states
    → 控制层闭环。也可直接发 ArmMove/GripperMove action 验证机械臂运动。

用法:
    ros2 launch ylr1d_bringup bringup_plan_moveit.launch.py [world:=empty.world]

参数:
    world: Gazebo 世界文件名（默认 empty.world；抓取测试可用 nav_test.world）。
"""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

# B5：bringup 单实例互斥锁（与 bringup_plan_nav / 既有 bringup 共用同一把锁）。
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
    """规划层机械臂栈（物理 + 感知 + 控制/算法/转译 + MoveIt 规划）。"""
    acquire_bringup_lock()

    world_arg = LaunchConfiguration("world")
    declare_world = DeclareLaunchArgument(
        "world", default_value="empty.world",
        description="World file name passed to ylr1d_plant gazebo_position.launch.py")

    # A5：ROS_LOCALHOST_ONLY 顶层统一注入（与既有 bringup 一致）
    set_loopback = SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "1")
    # 机械臂规划（P3 早期预设抓取位姿、无视觉）暂不需要相机：禁用省 CPU，后续视觉抓取
    # 需要时去掉本行（相机 update_rate 由 YLR1D_DISABLE_CAMERAS=1 控制，见 plant launch）。
    set_no_cam = SetEnvironmentVariable("YLR1D_DISABLE_CAMERAS", "1")
    return LaunchDescription([
        set_loopback,
        set_no_cam,
        make_release_action(),
        declare_world,
        # 0s：物理层 + 感知层（反馈源 /perception/joint_state，控制层反馈依赖，须与物理层同起）。
        # plant rviz 关闭（plant_rviz:=false）——机械臂观测用 moveit.launch.py 的
        # moveit_display.rviz（RobotModel + PlanningScene + MoveitStatusPanel，40s 起）。
        _include("ylr1d_plant", "gazebo_position.launch.py",
                 [("world", world_arg), ("plant_rviz", "false")]),
        _include("ylr1d_perception", "perception.launch.py"),
        # 30s：转译层跨包 composition（控制层 + 算法层 + 转译层，驱动机械臂运动）
        TimerAction(period=30.0, actions=[
            _include("ylr1d_translate", "translate.launch.py"),
        ]),
        # 40s：MoveIt 机械臂规划（moveit.launch.py 一次起 move_group + moveit_bridge + moveit_goal_server + rviz；
        #      与 nav 对称：一个包一个 launch 起本包规划内容）
        TimerAction(period=40.0, actions=[
            _include("ylr1d_plan_moveit", "moveit.launch.py"),
        ]),
        # 50s：规划 HMI（MoveitPanel 控制机械臂；依赖 move_group/bridge 40s 就绪，
        #      对称 bringup_plan_nav 的 hmi_plan）
        TimerAction(period=50.0, actions=[
            _include("ylr1d_hmi", "hmi_moveit.launch.py"),
        ]),
    ])