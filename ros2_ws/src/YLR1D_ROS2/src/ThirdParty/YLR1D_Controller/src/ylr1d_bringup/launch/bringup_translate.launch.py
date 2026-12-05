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
    """Include <package>/launch/<launch_file> by share directory.

    launch_arguments must be a list of (name, value) tuples (as required by
    IncludeLaunchDescription) — a dict would be iterated as keys only.
    """
    pkg_share = get_package_share_directory(package_name)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, "launch", launch_file)
        ),
        launch_arguments=list(launch_arguments or []),
    )


def generate_launch_description():
    """转译层完整栈（物理层 + 控制层 + 转译层 + HMI）。

    聚合：
        ylr1d_plant           gazebo_position.launch.py  物理层（Gazebo + ros2_control）
        ylr1d_perception      perception.launch.py       感知层（反馈源：/perception/joint_state）
        ylr1d_translate       translate.launch.py              跨包 composition（控制层 + 算法层 + 转译层）
        ylr1d_hmi             hmi_translate.launch.py    转译层 HMI（发 action goal）
        ylr1d_hmi             hmi_sensor.launch.py       传感器观测面板

    跨包 composition（ylr1d_translate translate.launch.py）include 算法层
    sim_controller.launch.py（算法层 5 节点 + 控制层 2 节点，arm/chassis 容器）并
    捆绑转译层 translate_server 进独立容器，三层节点容器内共享 executor，规避
    WSL Fast DDS 跨进程投递/时序抖动。

    启动时序（固定时延分层，见 bringup README"启动时序"节）：物理层 + 感知层 +
    传感器面板 0s；控制层 + 转译层 30s；转译层 HMI 40s。

    链路：translate HMI → action goal → translate_server → /desired_joint_states
          → control 采样保持 → 算法层仿真控制器（/ctrl/<组>/*）→ control
          → 5 组命令 → plant(Gazebo)
          反馈：plant /joint_states → 感知层 joint_state_receiver（NaN→0）
          → /perception/sensors/joint_states → 感知层 joint_state_estimator
          → /perception/joint_state → control 封装 /ctrl/<组>/feedback → 算法层闭环

    用法:
        ros2 launch ylr1d_bringup bringup_translate.launch.py [world:=<world 文件名>]

    参数:
        world: Gazebo 世界文件名（ylr1d_description/worlds/ 下），透传给
               ylr1d_plant gazebo_position.launch.py。默认 empty.world。

    被包含的 launch 自带环境设置（LIBGL_ALWAYS_SOFTWARE / GAZEBO_MODEL_PATH /
    LD_LIBRARY_PATH）与 gazebo spawner 的 TimerAction 时序，无需在此重复处理。
    """
    # B5：单实例互斥——已有存活 bringup 实例时抛错拒绝启动（generate_launch_description
    # 阶段即失败，早于任何子进程；OnShutdown 自动释放锁，stop_all.sh 兜底删除）。
    acquire_bringup_lock()

    world_arg = LaunchConfiguration("world")
    declare_world = DeclareLaunchArgument(
        "world", default_value="empty.world",
        description="World file name passed to ylr1d_plant gazebo_position.launch.py")

    # 残留 gzserver/gzclient 的启动前预清理已内联进 ylr1d_plant 的 start_gazebo
    # （顺序保证，见 gazebo_position.launch.py P2），此处不再重复——顶层 ExecuteProcess 与
    # include 并发会引入"pkill 误杀刚启动 gzserver"的竞态（B2 收敛到 plant 内联实现）。
    #
    # 启动时序（固定时延分层，见 bringup README"启动时序"节）：
    #   0s   物理层(Gazebo) + 感知层 + 传感器面板——rviz2 已内嵌物理层 0s 启动
    #         优先捕获日志；感知层与物理层同 0s（反馈链路依赖
    #         /perception/sensors/joint_states，receiver/estimator 就绪后等待话题数据）。
    #   30s  跨包 composition（控制层 + 算法层 + 转译层）——物理层快场景（约 22-34s
    #         就绪）已覆盖；慢场景（实测最高 63s）下可能遇 controller_manager 未就绪，
    #         取舍见 bringup README"启动时序"节。转译层随控制层一起 30s 起：感知层输出
    #         /perception/sensors/joint_states 未就绪时 translate 开环执行（STEER_TIMEOUT
    #         仅转向阶段计 10s，且只对"曾收到后断流"判流），物理层就绪后自动恢复。
    #   40s  转译层 HMI——链路就绪，打开即用，无"操作超时"。
    # A5：ROS_LOCALHOST_ONLY 顶层统一注入——作用于本 launch 进程环境，
    # 被全部子进程（物理/感知/控制/算法/HMI）一致继承，避免 DDS 发现隔离
    # （CLAUDE.md 陷阱 22；plant launch 亦各自注入以覆盖独立启动场景）。
    set_loopback = SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "1")
    return LaunchDescription([
        set_loopback,
        make_release_action(),
        declare_world,
        _include("ylr1d_plant", "gazebo_position.launch.py", [("world", world_arg)]),
        _include("ylr1d_perception", "perception.launch.py"),
        _include("ylr1d_hmi", "hmi_sensor.launch.py"),
        TimerAction(period=30.0, actions=[
            _include("ylr1d_translate", "translate.launch.py"),
        ]),
        TimerAction(period=40.0, actions=[
            _include("ylr1d_hmi", "hmi_translate.launch.py"),
        ]),
    ])
