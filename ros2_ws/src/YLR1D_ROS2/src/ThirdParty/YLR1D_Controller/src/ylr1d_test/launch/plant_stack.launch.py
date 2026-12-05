import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    """测试用 plant 单层栈：复用 ylr1d_plant gazebo_position.launch.py，关 rviz2。

    复用而非复制：gazebo_position.launch.py 是 composition 容器（rsp + plant_sim 共享进程，
    关节状态清洗已由感知层 joint_state_receiver 承担），测试栈需 plant_sim 发布
    *_controller/commands 才能闭环（full_flow E5/E6）；关 rviz2（无头测试避免其崩溃连锁杀掉
    launch 进程组）。
    world 参数透传（默认 empty.world，sensor_probe 用 sensors_test.world）。
    供 plant_test 单独测物理层，以及 test_stack 复用。
    """
    declare_world = DeclareLaunchArgument(
        "world", default_value="empty.world",
        description="World file name under ylr1d_description/worlds/")
    world_arg = LaunchConfiguration("world")

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory("ylr1d_plant"), "launch", "gazebo_position.launch.py")),
        launch_arguments={"world": world_arg, "plant_rviz": "false"}.items(),
    )

    ld = LaunchDescription()
    ld.add_action(declare_world)
    ld.add_action(gazebo)
    return ld
