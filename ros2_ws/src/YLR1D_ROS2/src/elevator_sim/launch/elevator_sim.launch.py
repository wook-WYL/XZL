"""电梯按钮仿真场景 launch（阶段2）。

复用 ylr1d_plant 的 gazebo_position.launch.py 拉起 Gazebo + 机器人 +
ros2_control（阶段0 修复后闭环），本 launch 只做三件事：
  1. 按 light_intensity 生成 world 临时文件并传给 plant；
  2. 生成按钮纹理到临时模型目录，spawn 电梯面板（panel_x 参数化，
     机器人固定在原点面朝 +x，默认面板正面距机器人约 0.61 m）；
  3. 启动 button_monitor 发布 /elevator/button_<name>/pressed。

用法：
  ros2 launch elevator_sim elevator_sim.launch.py
  ros2 launch elevator_sim elevator_sim.launch.py panel_x:=0.75 \
      light_intensity:=1.5 control_mode:=trajectory plant_rviz:=false
"""

import os
import shutil
import subprocess
import sys
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, OpaqueFunction,
                            TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _prepare_assets(light_intensity: str) -> tuple[str, str]:
    """生成临时 world 与带纹理的面板模型目录，返回 (world_path, model_sdf)。"""
    pkg_share = get_package_share_directory("elevator_sim")
    tmp_root = tempfile.mkdtemp(prefix="elevator_sim_")

    with open(os.path.join(pkg_share, "worlds", "elevator.world")) as f:
        world = f.read().replace("__LIGHT_INTENSITY__", light_intensity)
    world_path = os.path.join(tmp_root, "elevator.world")
    with open(world_path, "w") as f:
        f.write(world)

    model_dir = os.path.join(tmp_root, "models", "elevator_panel")
    shutil.copytree(os.path.join(pkg_share, "models", "elevator_panel"),
                    model_dir)
    scripts_dir = os.path.join(
        get_package_share_directory("elevator_sim"), "..", "..",
        "lib", "elevator_sim")
    gen = os.path.normpath(os.path.join(scripts_dir, "generate_textures.py"))
    if not os.path.exists(gen):  # 源码树直接运行时的回退路径
        gen = os.path.join(pkg_share, "scripts", "generate_textures.py")
    subprocess.run([sys.executable, gen, model_dir], check=True)

    models_root = os.path.join(tmp_root, "models")
    existing = os.environ.get("GAZEBO_MODEL_PATH", "")
    os.environ["GAZEBO_MODEL_PATH"] = (
        models_root + (":" + existing if existing else ""))
    return world_path, os.path.join(model_dir, "model.sdf")


def generate_launch_description():
    declare_panel_x = DeclareLaunchArgument(
        "panel_x", default_value="0.65",
        description="Panel cabinet center x (m). Robot at origin facing +x; "
                    "panel front face is panel_x-0.04, buttons protrude to "
                    "panel_x-0.044. Recommended 0.55-0.79.")
    declare_light = DeclareLaunchArgument(
        "light_intensity", default_value="1.0",
        description="Ceiling point-light intensity (try 0.5 / 1.0 / 1.5).")
    declare_control_mode = DeclareLaunchArgument(
        "control_mode", default_value="trajectory",
        description="Passed to plant: forward or trajectory (MoveIt).")
    declare_rviz = DeclareLaunchArgument(
        "plant_rviz", default_value="true",
        description="Passed to plant launch.")

    panel_x = LaunchConfiguration("panel_x")

    def _setup(context):
        # 生成期读不到 launch 参数值，用 OpaqueFunction 在执行期取。
        world_path, model_sdf = _prepare_assets(
            context.launch_configurations.get("light_intensity", "1.0"))
        plant_share = get_package_share_directory("ylr1d_plant")
        plant = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                plant_share, "launch", "gazebo_position.launch.py")),
            launch_arguments={
                # plant 以 PathJoinSubstitution([desc/worlds, world]) 拼路径，
                # 绝对路径组件会使 os.path.join 直接采用它。
                "world": world_path,
                "control_mode": LaunchConfiguration("control_mode"),
                "plant_rviz": LaunchConfiguration("plant_rviz"),
            }.items(),
        )
        spawn_panel = ExecuteProcess(
            cmd=["bash", "-c",
                 "ok=0; for i in $(seq 1 30); do "
                 "if ros2 run gazebo_ros spawn_entity.py -entity elevator_panel "
                 "-file \"$1\" -x \"$2\" -y 0 -z 0 -timeout 10; then ok=1; break; fi; "
                 "echo \"[elevator] gzserver not ready, retry $i\"; sleep 3; done; "
                 "if [ $ok -ne 1 ]; then echo \"[elevator] panel spawn FAILED\"; "
                 "exit 1; fi",
                 "elevator_spawn_launcher", model_sdf, panel_x],
            output="screen",
        )
        monitor = Node(
            package="elevator_sim",
            executable="button_monitor.py",
            name="elevator_button_monitor",
            output="screen",
        )
        return [plant,
                TimerAction(period=6.0, actions=[spawn_panel, monitor])]

    ld = LaunchDescription()
    ld.add_action(declare_panel_x)
    ld.add_action(declare_light)
    ld.add_action(declare_control_mode)
    ld.add_action(declare_rviz)
    ld.add_action(OpaqueFunction(function=_setup))
    return ld
