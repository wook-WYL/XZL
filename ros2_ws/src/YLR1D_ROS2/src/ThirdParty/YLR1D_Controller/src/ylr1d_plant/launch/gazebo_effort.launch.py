import os
import re
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, RegisterEventHandler, SetEnvironmentVariable, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.event_handlers import OnShutdown
from launch_ros.actions import Node

# 公共 xacro → URDF 导入逻辑（随 ylr1d_description 安装）
sys.path.insert(0, os.path.join(get_package_share_directory("ylr1d_description"), "launch", "python_utils"))
from xacro_utils import process_xacro_to_urdf


def _inject_effort_interfaces(content: str) -> str:
    """Inject <command_interface name='effort'/> after each
    existing position/velocity command interface in the ros2_control block."""
    return re.sub(
        r'(<command_interface name="(?:position|velocity)"/>)',
        lambda m: m.group(1) + '\n      <command_interface name="effort"/>',
        content,
    )


def generate_launch_description():
    package_name = "ylr1d_plant"
    robot_name = "ylr1d"

    env = os.environ.copy()
    env["LIBGL_ALWAYS_SOFTWARE"] = "1"
    env["GAZEBO_MODEL_DATABASE_URI"] = ""
    # A5（P1-1）：显式 env= 字典不继承 SetEnvironmentVariable，直接写入（同 position launch）。
    env["ROS_LOCALHOST_ONLY"] = "1"

    pkg_desc = get_package_share_directory("ylr1d_description")
    model_path = os.path.join(pkg_desc, "meshes")
    # Gazebo rewrites package://ylr1d_description URIs into model://ylr1d_description.
    # For that URI to resolve, GAZEBO_MODEL_PATH must contain a directory whose
    # child is ylr1d_description (here: the share dir holding the package).
    share_path = os.path.dirname(pkg_desc)
    env["GAZEBO_MODEL_PATH"] = (model_path + ":" + share_path + ":"
                                + env.get("GAZEBO_MODEL_PATH", ""))

    lib_paths = [p for p in ["/opt/ros/humble/lib"] if os.path.isdir(p)]
    existing_ld = env.get("LD_LIBRARY_PATH", "")
    if lib_paths:
        env["LD_LIBRARY_PATH"] = ":".join(lib_paths) + ":" + existing_ld if existing_ld else ":".join(lib_paths)

    pkg_share = get_package_share_directory(package_name)
    declare_world = DeclareLaunchArgument(
        "world", default_value="empty.world",
        description="World file name under ylr1d_description/worlds/")
    world_arg = LaunchConfiguration("world")
    world_path = PathJoinSubstitution([pkg_desc, "worlds", world_arg])

    # 参数名 plant_rviz（陷阱 16）：include 共享 launch context，用通用名 rviz 会被父层同名参数覆盖。
    declare_rviz = DeclareLaunchArgument(
        "plant_rviz", default_value="true",
        description="Whether to launch rviz2 (default true; set false to skip 3D view)")
    rviz_arg = LaunchConfiguration("plant_rviz")

    # ── Read original xacro (from ylr1d_description) and inject effort interfaces ──
    robot_desc, urdf_tmp_path = process_xacro_to_urdf(
        os.path.join(pkg_desc, "urdf", "ylr1d.xacro"),
        os.path.join(pkg_desc, "config"),
        os.path.join(pkg_share, "config", "effort_controllers.yaml"),
        transforms=(_inject_effort_interfaces,),
    )

    # ── Nodes ──────────────────────────────────────────────────
    # robot_state_publisher 订阅感知层清洗后的 /perception/sensors/joint_states（棱柱关节
    # NaN → 0.0，避免 TF_NAN 刷屏；清洗在感知层 joint_state_receiver 完成）。
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_desc}],
        remappings=[("joint_states", "/perception/sensors/joint_states")],
        output="screen",
    )

    # P2：启动前预清理残留 gzserver/gzclient。清理**内联进 gazebo 启动命令**：
    # 顶层 ExecuteProcess 是并发的，pkill 与 gzserver 分离存在竞态（pkill 可能
    # 晚于 gzserver 执行而误杀刚启动的进程）；内联到同一 bash 保证清理先于启动。
    # 用 pkill -x（精确匹配 comm）规避自匹配，与 gazebo_position.launch.py 一致。
    start_gazebo = ExecuteProcess(
        cmd=[
            "bash", "-c",
            "pkill -x gzserver || true; pkill -x gzclient || true; pkill -x gazebo || true; "
            "exec gazebo --verbose \"$1\" -s libgazebo_ros_init.so -s libgazebo_ros_factory.so",
            "gazebo_launcher",
            world_path,
        ],
        output="screen",
        env=env,
    )

    # spawn 初始高度 0.3 m：抬高避免载入时与地面穿插。
    # 时序（A 档修复）：/spawn_entity 服务未就绪时单次 spawn 会立即失败退出，
    # 改为 bash 重试循环（等待服务 -timeout 30s，失败 sleep 3 重试，最多 30 轮）。
    spawn_entity = ExecuteProcess(
        cmd=["bash", "-c",
             "for i in $(seq 1 30); do "
             "ros2 run gazebo_ros spawn_entity.py -entity \"$2\" -file \"$1\" "
             "-x 0 -y 0 -z 0.3 -unpause && break; "
             "echo \"[spawn] gazebo not ready, retry $i\"; sleep 3; done",
             "spawn_launcher", urdf_tmp_path, robot_name],
        output="screen",
        env=env,
    )

    # ── Spawn effort controllers (after Gazebo is ready) ──────
    spawn_controllers = TimerAction(
        period=8.0,
        actions=[
            # P1：spawner 默认无限等待 controller manager，加超时上限避免启动失败时永久挂起。
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=["joint_state_broadcaster", "--controller-manager-timeout", "90"],
                output="screen",
            ),
            # === Effort controllers ===
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=["chassis_steering_effort_controller", "--controller-manager-timeout", "90"],
                output="screen",
            ),
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=["chassis_wheels_effort_controller", "--controller-manager-timeout", "90"],
                output="screen",
            ),
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=["torso_effort_controller", "--controller-manager-timeout", "90"],
                output="screen",
            ),
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=["left_arm_effort_controller", "--controller-manager-timeout", "90"],
                output="screen",
            ),
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=["right_arm_effort_controller", "--controller-manager-timeout", "90"],
                output="screen",
            ),
        ],
    )

    # RViz (config from ylr1d_description)。P5：0s 启动（日志优先）+ rviz:=false 可关。
    # 日志不可回放、节点可恢复：/rosout 是瞬时订阅，rviz 越早启动捕获越完整；
    # monitor 面板的节点状态是 2s 动态轮询（get_node_names），物理层未就绪时
    # gazebo_ros2_control / controller_manager 显示 missing 是暂时性的，就绪后
    # 自动恢复——故 rviz 与 gazebo 并发启动，实时展示 Gazebo 加载进度。
    rviz_path = os.path.join(pkg_desc, "rviz", "display.rviz")
    rviz2 = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_path],
        env=env,
        condition=IfCondition(rviz_arg),
    )

    # ── Assemble ──────────────────────────────────────────────
    # A5：ROS_LOCALHOST_ONLY 统一注入。SetEnvironmentVariable 作用于 launch 进程环境，
    # 被本 launch 及 bringup 下所有子进程（感知层/控制层/算法层/HMI）一致继承，
    # 避免"物理层走 loopback、其它层走 multicast"导致的 DDS 发现隔离（CLAUDE.md 陷阱 22）。
    set_loopback = SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "1")

    ld = LaunchDescription()
    ld.add_action(set_loopback)
    ld.add_action(declare_world)
    ld.add_action(declare_rviz)
    ld.add_action(robot_state_publisher)
    ld.add_action(start_gazebo)
    # 延迟 5s spawn 实体：等 gzserver 服务就绪（过早 spawn 会连不上服务）
    ld.add_action(TimerAction(period=5.0, actions=[spawn_entity]))
    ld.add_action(spawn_controllers)
    ld.add_action(rviz2)
    # ── 退出清理（A 档）：launch 收到 Shutdown（Ctrl-C）时杀掉驻留的 gazebo 进程
    # （Gazebo 捕获 SIGINT 后不退出），并删除 xacro 临时 URDF（防 /tmp 泄漏）。 ──
    on_shutdown = RegisterEventHandler(OnShutdown(on_shutdown=[
        ExecuteProcess(cmd=["pkill", "-x", "gzserver"]),
        ExecuteProcess(cmd=["pkill", "-x", "gzclient"]),
        ExecuteProcess(cmd=["pkill", "-x", "gazebo"]),
        ExecuteProcess(cmd=["rm", "-f", urdf_tmp_path]),
    ]))
    ld.add_action(on_shutdown)
    return ld
