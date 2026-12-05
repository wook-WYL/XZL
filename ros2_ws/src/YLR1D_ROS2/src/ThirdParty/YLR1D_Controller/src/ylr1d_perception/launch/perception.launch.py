"""感知层 launch —— 接收层（6 类接收节点 + health 聚合）+ 关节状态估计（TD）+ 分发层。

节点：
  接收层（批次 3：sensor_proxy 拆成 5 类消息节点，统一框架 SensorReceiverNode，
    接收线程 → 预处理线程，恒等转发到内部 /perception_self/sensors/*）：
    image_receiver：9 路相机 image_raw（3 相机 × rgb/depth/ir）
    camera_info_receiver：9 路相机 camera_info
    point_cloud_receiver：3 路 depth/points
    laser_scan_receiver：5 路（雷达 /radar/scan + 4 超声 /range）
    imu_receiver：1 路 /imu_data
    health_aggregator：订阅各接收节点 /perception_self/health/<节点名>，合并发布
        /perception/health（OK / STALE，对外不变）。
    joint_state_receiver：订阅 /joint_states（ros2_control joint_state_broadcaster
        输出），等长校验 + NaN→0 清洗 + 断流告警，发布全量干净关节状态到
        /perception_self/sensors/joint_states（原物理层 joint_state_filter 改造归位）。
    joint_state_estimator：订阅 /perception_self/sensors/joint_states，torso/left_arm/
        right_arm 用跟踪微分器（TD）估速度/加速度，steering/wheels 透传；发布内部
        /perception_self/joint_state（5 组位置/速度/加速度）。
    wheel_odometry（批次 5 C1）：订阅 /perception_self/sensors/joint_states，取底座
        steering（位置）+ wheels（速度）8 关节，按超定最小二乘解车体 (Vx, Vy, ω)，
        发布 /perception_self/odometry（nav_msgs/Odometry，twist 字段）。
  分发层（批次 4：感知层统一对外出口，接收层/estimator 输出全在内部 /perception_self/，
    下游消费的 /perception/* 由本层发布）：
    control_feedback_guard：订阅内部估计，D3 核查（维度/数值/范围/新鲜度）后发布
        对外 /perception/joint_state（控制层反馈源，话题不变）。
    sensor_dispatch：直通出口——27 路传感器恒等转发对外 /perception/sensors/* +
        关节全量 /perception/sensors/joint_states（原 joint_states_exit）+ 按 5 组分话题
        /perception/hmi/joints/{steering,wheels,torso,left_arm,right_arm}
        （sensor_msgs/JointState，纯原始内容、不含 TD 估计）+ 里程计
        /perception_self/odometry → /perception/odometry（B4，nav_msgs/Odometry 直通）。

用法:
    ros2 launch ylr1d_perception perception.launch.py
"""
from launch import LaunchDescription
from launch_ros.actions import Node

_RECEIVERS = [
    "image_receiver",
    "camera_info_receiver",
    "point_cloud_receiver",
    "laser_scan_receiver",
    "imu_receiver",
]

_DISPATCH = [
    "control_feedback_guard",
    "sensor_dispatch",
]


def generate_launch_description():
    nodes = [
        Node(package="ylr1d_perception", executable=name, name=name, output="screen")
        for name in _RECEIVERS
    ]
    nodes += [
        Node(package="ylr1d_perception", executable="health_aggregator",
             name="health_aggregator", output="screen"),
        Node(package="ylr1d_perception", executable="joint_state_receiver",
             name="joint_state_receiver", output="screen"),
        Node(package="ylr1d_perception", executable="joint_state_estimator",
             name="joint_state_estimator", output="screen"),
        Node(package="ylr1d_perception", executable="wheel_odometry",
             name="wheel_odometry", output="screen"),
    ]
    nodes += [
        Node(package="ylr1d_perception", executable=name, name=name, output="screen")
        for name in _DISPATCH
    ]
    return LaunchDescription(nodes)
