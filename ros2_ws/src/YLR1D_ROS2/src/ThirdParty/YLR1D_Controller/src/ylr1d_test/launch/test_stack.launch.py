import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory


def _launch_path(pkg, name):
    return os.path.join(get_package_share_directory(pkg), "launch", name)


def generate_launch_description():
    """全栈测试 launch：plant（无 rviz）+ perception + control + translate。

    用于 translate_test / full_flow / sensor_probe 分层测试。独立于 bringup
    （bringup 一行不改）；world 参数透传（默认 empty.world，sensor_probe 用
    sensors_test.world）。感知层必须并入：控制层反馈源已切感知层
    /perception/joint_state（算法层初始化 feedback = 期望，无真实反馈不闭环）。
    """
    declare_world = DeclareLaunchArgument(
        "world", default_value="empty.world",
        description="World file name under ylr1d_description/worlds/")
    world_arg = LaunchConfiguration("world")

    plant = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(_launch_path("ylr1d_test", "plant_stack.launch.py")),
        launch_arguments={"world": world_arg}.items(),
    )
    # 感知层：控制层反馈源（/perception/joint_state），须与 plant 同 0s 并入
    perception = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(_launch_path("ylr1d_perception", "perception.launch.py")))
    # 控制层 control.launch.py 已内嵌算法层 sim_controller，不再单独 include
    control_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(_launch_path("ylr1d_control", "control.launch.py")))
    # 转译层用独立节点版（translate_separate）：默认 translate.launch.py 已含 control+algorithm
    translate = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(_launch_path("ylr1d_translate", "translate_separate.launch.py")))

    ld = LaunchDescription()
    ld.add_action(declare_world)
    ld.add_action(plant)
    ld.add_action(perception)
    ld.add_action(control_launch)
    ld.add_action(translate)
    return ld
