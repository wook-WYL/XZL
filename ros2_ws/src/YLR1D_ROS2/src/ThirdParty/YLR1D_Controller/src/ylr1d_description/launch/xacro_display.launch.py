"""xacro 动态生成 URDF 展示（推荐）：加载最新模型参数，起
robot_state_publisher + joint_state_publisher_gui + gzserver/gzclient + RViz，
可在 RViz 拖动滑杆预览关节运动。"""

import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, RegisterEventHandler, TimerAction
from launch_ros.actions import Node
from launch.event_handlers import OnShutdown

# 公共 xacro → URDF 导入逻辑（随 launch 安装，见 launch/python_utils/xacro_utils.py）
sys.path.insert(0, os.path.join(get_package_share_directory("ylr1d_description"), "launch", "python_utils"))
from xacro_utils import process_xacro_to_urdf


def generate_launch_description():
    package_name = "ylr1d_description"

    env = os.environ.copy()
    env["LIBGL_ALWAYS_SOFTWARE"] = "1"
    env["GAZEBO_MODEL_DATABASE_URI"] = ""
    # Gazebo Classic needs /opt/ros/humble/lib in LD_LIBRARY_PATH to find
    # gazebo_ros plugin libraries (libgazebo_ros2_control.so, etc.)
    lib_paths = [p for p in ["/opt/ros/humble/lib"] if os.path.isdir(p)]
    existing_ld = env.get("LD_LIBRARY_PATH", "")
    if lib_paths:
        env["LD_LIBRARY_PATH"] = ":".join(lib_paths) + ":" + existing_ld if existing_ld else ":".join(lib_paths)

    pkg_share = get_package_share_directory(package_name)
    # Gazebo converts package://ylr1d_description/meshes/*.STL into
    # model://ylr1d_description/meshes/*.STL. For that URI to resolve,
    # GAZEBO_MODEL_PATH must contain a directory whose child is
    # ylr1d_description (here: the share dir that holds this package).
    model_path = os.path.join(pkg_share, "meshes")
    share_path = os.path.dirname(pkg_share)
    env["GAZEBO_MODEL_PATH"] = (model_path + ":" + share_path + ":"
                                + env.get("GAZEBO_MODEL_PATH", ""))

    # ── Process xacro (公共逻辑在 launch/python_utils/xacro_utils.py) ──
    config_dir = os.path.join(pkg_share, "config")
    robot_desc, urdf_tmp_path = process_xacro_to_urdf(
        os.path.join(pkg_share, "urdf", "ylr1d.xacro"),
        config_dir,
        os.path.join(config_dir, "controllers.yaml"),
    )

    world_path = os.path.join(pkg_share, "worlds", "empty.world")
    rviz_path = os.path.join(pkg_share, "rviz", "display.rviz")

    # ── Nodes ──────────────────────────────────────────────────
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_desc}],
        output="screen",
    )

    # Interactive joint control: drag sliders to move the model in RViz
    joint_state_publisher_gui = Node(
        package="joint_state_publisher_gui",
        executable="joint_state_publisher_gui",
        output="screen",
    )

    # P2（对齐 ylr1d_plant）：启动前内联清理残留 gzserver/gzclient（防二次启动
    # Entity already exists），再 exec gzserver；用 pkill -x 规避 -f 自匹配。
    start_gazebo = ExecuteProcess(
        cmd=["bash", "-c",
             "pkill -x gzserver || true; pkill -x gzclient || true; "
             "exec gzserver --verbose \"$1\" -s libgazebo_ros_init.so -s libgazebo_ros_factory.so",
             "gzserver_launcher",
             world_path],
        output="screen",
        env=env,
    )

    # GUI client that connects to the headless gzserver above
    start_gzclient = ExecuteProcess(
        cmd=["gzclient", "--verbose"],
        output="screen",
        env=env,
    )
    gzclient_delayed = TimerAction(period=5.0, actions=[start_gzclient])

    spawn_entity = ExecuteProcess(
        cmd=["bash", "-c",
             "for i in $(seq 1 30); do "
             "ros2 run gazebo_ros spawn_entity.py -entity \"$2\" -file \"$1\" && break; "
             "echo \"[spawn] gzserver not ready, retry $i\"; sleep 3; done",
             "spawn_launcher", urdf_tmp_path, "ylr1d"],
        output="screen",
        env=env,
    )
    spawn_delayed = TimerAction(period=5.0, actions=[spawn_entity])

    rviz2 = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_path],
        env=env,
    )

    ld = LaunchDescription()
    ld.add_action(robot_state_publisher)
    ld.add_action(joint_state_publisher_gui)
    ld.add_action(start_gazebo)
    ld.add_action(gzclient_delayed)
    ld.add_action(spawn_delayed)
    ld.add_action(rviz2)
    # ── 退出清理（A 档）：Ctrl-C 后杀驻留 gzserver/gzclient + 删 xacro 临时 URDF ──
    on_shutdown = RegisterEventHandler(OnShutdown(on_shutdown=[
        ExecuteProcess(cmd=["pkill", "-x", "gzserver"]),
        ExecuteProcess(cmd=["pkill", "-x", "gzclient"]),
        ExecuteProcess(cmd=["rm", "-f", urdf_tmp_path]),
    ]))
    ld.add_action(on_shutdown)
    return ld
