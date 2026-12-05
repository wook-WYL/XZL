# MoveIt2 move_group 启动（ylr1d_plan_moveit，规划层 P3）。
# 配置（SRDF/kinematics/joint_limits/ompl + 纯 URDF）由 scripts/gen_moveit_config.py
# 从 xacro 生成，随包安装到 config/。这里用 MoveItConfigsBuilder 标准加载。
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_move_group_launch


def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder("ylr1d", package_name="ylr1d_plan_moveit")
        .to_moveit_configs()
    )
    return generate_move_group_launch(moveit_config)