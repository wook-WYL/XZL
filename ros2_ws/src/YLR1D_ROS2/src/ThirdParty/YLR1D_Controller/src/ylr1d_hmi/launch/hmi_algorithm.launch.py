
from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node


def generate_launch_description():
    """算法层 HMI：单窗口 + 5 个标签页，监视算法层 5 个控制器
    （steering/wheels/torso/left_arm/right_arm）的 /ctrl/<组>/{input,feedback,
    output,param,state} 5 接口是否正常并按需展示消息内容。

    需算法层容器（ros2 launch ylr1d_control control.launch.py，含控制层）
    已启动才有话题；感知层（ros2 launch ylr1d_perception perception.launch.py）
    提供 feedback 数据源。独立 launch，不并入 bringup。"""
    set_env = SetEnvironmentVariable("LIBGL_ALWAYS_SOFTWARE", "1")

    
    # ROS_LOCALHOST_ONLY 与 bringup 一致（2026-08-18 实测定论）
    set_loopback = SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "1")
    return LaunchDescription([
        set_env,
        set_loopback,
        Node(
            package="ylr1d_hmi",
            executable="ylr1d_hmi_algorithm",
            name="ylr1d_hmi_algorithm",
            output="screen",
        ),
    ])
