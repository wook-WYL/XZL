"""规划层机械臂 MoveIt2 launch（规划层 P4，2026-08-17）——一次起 moveit 全部内容。

与 ylr1d_plan_nav/nav.launch.py 对称：一个包一个 launch，起本包规划层全部内容。
组成：
  - move_group：MoveIt 逆解 + 运动规划（MoveItConfigsBuilder 加载本包 config）
  - moveit_bridge（本包）：MoveIt 规划（/compute_ik + /plan_kinematic_path 服务）→
    转译层 ArmMove/GripperMove（三组 part 路由 + 抓取序列）
  - rviz2（机械臂观测：RobotModel + PlanningScene + MoveitStatusPanel）

2026-08-19 修复（PlanningScene 警告 + 场景不显示）：
  - move_group 改**手动构造**（原 generate_move_group_launch 不设 use_sim_time 且不 remap
    joint_states）——补 use_sim_time（与仿真时钟一致，否则 planning scene 监控器按墙钟
    查 TF 缓存时间戳错配 → "PlanningScene Requesting initial scene failed" 持续报错、
    /monitored_planning_scene 为空、rviz 场景不显示）；
  - joint_states remap 到感知层清洗话题 /perception/sensors/joint_states（原始话题的
    prismatic NaN 会让 current state 无效，CLAUDE 陷阱 7）；与 rsp / plant_sim / translate /
    bridge 的数据源一致。
  - use_sim_time 作为 launch 参数：bringup（有 /clock）默认 true；无 Gazebo 的 e2e 测试传
    use_sim_time:=false 用墙钟（无 /clock 时 sim 时间冻结）。

前置：物理层（Gazebo）+ 感知层 + 转译层（translate）已起（bringup_plan_moveit 负责聚合）。
用法:
    ros2 launch ylr1d_plan_moveit moveit.launch.py [rviz:=false] [use_sim_time:=true]
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def _add_rviz(context):
    if LaunchConfiguration("rviz").perform(context) != "true":
        return []
    desc = get_package_share_directory("ylr1d_description")
    rviz_cfg = os.path.join(desc, "rviz", "moveit_display.rviz")
    return [Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2_moveit",
        output="screen",
        parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time")}],
        arguments=["-d", rviz_cfg],
        additional_env={"LIBGL_ALWAYS_SOFTWARE": "1"},
    )]


def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder("ylr1d", package_name="ylr1d_plan_moveit")
        .to_moveit_configs()
    )

    # ── move_group（手动构造，2026-08-19）：generate_move_group_launch 的参数集 + 修复 ──
    # 参数 = MoveItConfigsBuilder 全量 dict + 运行配置（publish_planning_scene 等，
    # 与官方生成器一致）+ use_sim_time（launch 参数）；joint_states remap 到感知层清洗话题。
    move_group_configuration = {
        "publish_robot_description_semantic": True,
        "allow_trajectory_execution": True,
        "capabilities": moveit_config.move_group_capabilities["capabilities"],
        "disable_capabilities": moveit_config.move_group_capabilities["disable_capabilities"],
        # Publish the planning scene of the physical robot so that rviz plugin can know actual robot
        "publish_planning_scene": True,
        "publish_geometry_updates": True,
        "publish_state_updates": True,
        "publish_transforms_updates": True,
        "monitor_dynamics": False,
        "use_sim_time": LaunchConfiguration("use_sim_time"),
    }
    move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        name="move_group",
        output="screen",
        parameters=[moveit_config.to_dict(), move_group_configuration],
        remappings=[("joint_states", "/perception/sensors/joint_states")],
        # Set the display variable, in case OpenGL code is used internally
        additional_env={"DISPLAY": os.environ.get("DISPLAY", "")},
    )

    # moveit_bridge：MoveIt 规划（服务 API）→ 转译层 ArmMove/GripperMove。
    bridge = Node(package="ylr1d_plan_moveit", executable="moveit_bridge",
                  name="moveit_bridge", output="screen",
                  parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time")}])

    # moveit_goal_server（2026-08-20，topic→action 改造）：对外 action
    # /plan/moveit/moveit_move（臂/躯干 + 夹爪组合编排），内部拆成
    # moveit_goal/gripper_goal topic 下发 bridge，订阅 /plan/moveit/result 跟踪。
    goal_server = Node(package="ylr1d_plan_moveit", executable="moveit_goal_server",
                       name="moveit_goal_server", output="screen",
                       parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time")}])

    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument(
            "use_sim_time", default_value="true",
            description="move_group/bridge/rviz 是否用仿真时钟（bringup 有 /clock 时 true；"
                        "无 Gazebo 的 e2e 测试传 false 用墙钟）"),
        move_group,
        bridge,
        goal_server,
        OpaqueFunction(function=_add_rviz),
    ])