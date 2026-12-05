#!/usr/bin/env python3
"""Tier1 perception 无头冒烟测试（感知层，脱离 Gazebo 假数据喂入）。

数据流（感知层独立 launch，不经 bringup）：
  /joint_states（假，100Hz 5 组位置/速度） → joint_state_receiver（等长校验 + NaN→0 清洗）
      → /perception_self/sensors/joint_states → joint_state_estimator
      → /perception_self/joint_state → control_feedback_guard（范围核查：位置钳物理限位、
        TD 组速度/加速度限幅，NaN→0）→ /perception/joint_state（5 组位置/速度/加速度）
  /radar/scan、/imu_data（假传感器） → 接收层节点（laser_scan_receiver / imu_receiver，
      恒等转发）→ /perception_self/sensors/radar/scan、/perception_self/sensors/imu_data
      → 分发层 sensor_dispatch 恒等转发 → /perception/sensors/radar/scan、/perception/sensors/imu_data
  各接收节点发布健康片段 /perception_self/health/<节点名> → health_aggregator 聚合
      → /perception/health（OK / STALE:<标签>，对外不变）
  分发层（批次 4；2026-08-13 重构为骨架 DispatchNodeBase + 同步器单元 SyncUnit，多线程）：
    - control_feedback_guard → /perception/joint_state（控制反馈源，位置钳物理限位）
    - sensor_dispatch → /perception/sensors/*（恒等转发）+ /perception/hmi/joints/<组>
      （5 组分话题，原始内容，steering 超限 10.0 不钳制，与 guard 输出对照）
      + /perception/sensors/joint_states（全量出口，转译层，等长 + NaN→0 轻量核查）

预期（与感知层实现一致）：
  - 5 组固定顺序 steering/wheels/torso/left_arm/right_arm，joint_names 与算法层一致
  - position：TD 组直接用输入位置；velocity/acceleration 由跟踪微分器估计（有限、随位置
    变化）；steering/wheels 透传 position/velocity，acceleration = 0
  - 传感器转发恒等：/perception/sensors/radar/scan（angle_min/ranges）与
    /perception/sensors/imu_data（linear_acceleration/angular_velocity）与输入一致
  - guard 范围核查：steering 超限 10.0 → 位置钳到物理限位 ±3.14；TD 组速度/加速度限幅；
    数值/维度检查（NaN→0）
  - hmi 关节 5 组分话题 /perception/hmi/joints/<组> 原始内容（steering=10.0 不钳制，
    与 guard 输出对照）
  - joint_states 出口 /perception/sensors/joint_states 30 关节、等长、数值有限
  - /perception/health 由 health_aggregator 聚合各接收节点片段（OK / STALE:...）
  - C1 轮式里程计（批次 5，阶段 2）：切换假数据为 C1 自洽场景，断言
    /perception_self/odometry——纯平移（steer=0, wheel=+12.903）→ Vx=1.0/Vy=0/ω=0；
    纯旋转（ROTATE_STEERING, wheel=-3.437）→ Vx≈0/Vy≈0/ω=-1
"""
import math
import time

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from sensor_msgs.msg import JointState
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from ylr1d_perception.msg import JointGroupEstimate  # noqa: F401（显式依赖 msg 包存在）
from ylr1d_perception.msg import JointStateEstimate

from . import common

PACKAGE = "ylr1d_perception"

# ── 30 个关节（固定顺序，与 description joint_config.hpp kJointGroups 一致） ──
STEERING = ["Joint_Base_to_RFWheelF", "Joint_Base_to_LFWheelF",
            "Joint_Base_to_RBWheelF", "Joint_Base_to_LBWheelF"]
WHEELS = ["Joint_RFWheelF_to_RFWheel", "Joint_LFWheelF_to_LFWheel",
          "Joint_RBWheelF_to_RBWheel", "Joint_LBWheelF_to_LBWheel"]
TORSO = ["Joint_Base_to_Body1", "Joint_Body1_to_Body2",
         "Joint_Body2_to_Body3", "Joint_Body3_to_Body4"]
LEFT = ["Joint_Body2_to_LeftArm1", "Joint_LeftArm1_to_LeftArm2",
        "Joint_LeftArm2_to_LeftArm3", "Joint_LeftArm3_to_LeftArm4",
        "Joint_LeftArm4_to_LeftArm5", "Joint_LeftArm5_to_LeftArm6",
        "Joint_LeftArm6_to_LeftArm7", "Joint_LeftArm7_to_LeftFinger1",
        "Joint_LeftArm7_to_LeftFinger2"]
RIGHT = ["Joint_Body2_to_RightArm1", "Joint_RightArm1_to_RightArm2",
         "Joint_RightArm2_to_RightArm3", "Joint_RightArm3_to_RightArm4",
         "Joint_RightArm4_to_RightArm5", "Joint_RightArm5_to_RightArm6",
         "Joint_RightArm6_to_RightArm7", "Joint_RightArm7_to_RightFinger1",
         "Joint_RightArm7_to_RightFinger2"]
# 期望输出组顺序（固定 5 组）
GROUPS_EXPECTED = ["steering", "wheels", "torso", "left_arm", "right_arm"]
GROUP_JOINTS = {"steering": STEERING, "wheels": WHEELS, "torso": TORSO,
                "left_arm": LEFT, "right_arm": RIGHT}
# 正弦激励（机械臂组）幅度/频率
AMP = 0.3
FREQ = 0.5
# 透传组的固定值。STEER_POS 取超限值 10.0（steering 物理限位 ±3.14）——
# 验证批次 4 分发层分工：control_feedback_guard 对 /perception/joint_state 做范围核查
# 钳制到 ±3.14，sensor_dispatch 的 /perception/hmi/joints/* 保留原始 10.0（纯 raw、不钳制）。
STEER_POS = 10.0
WHEEL_VEL = 2.0

# C1 里程计场景（批次 5）：wheel 角速度 = speed / 轮半径（kChassisTranslateRatio=0.0775）。
# 纯旋转 wheel=-3.437 对应 speed=+1（translate 三模式自洽，感知层设计.md §2.3）。
C1_R = 0.0775
C1_WHEEL = 1.0 / C1_R                      # 12.903：纯平移 speed=+1
C1_ROTATE_STEERING = [-2.2150, -0.9265, 2.2150, 0.9265]
C1_ROTATE_WHEEL = -3.437                   # 纯旋转 speed=+1（模型预测 ω=-1.0）

# sensor_dispatch 关节 5 组分话题（对外，原始内容；control_feedback_guard 输出走 /perception/joint_state）
def hmi_joint_topic(group):
    return f"/perception/hmi/joints/{group}"

# 假传感器话题（与物理层 sensors.yaml / xacro 一致）→ 断言转发。
# 覆盖 LaserScan（laser_scan_receiver）与 Imu（imu_receiver）两类接收节点；
# Image / CameraInfo / PointCloud2 同一模板框架，实跑验收逐路核查（批次 3）。
FORWARD_CASES = [
    ("/radar/scan", "/perception/sensors/radar/scan", LaserScan),
    ("/imu_data", "/perception/sensors/imu_data", Imu),
]


def make_joint_state(t, stamp):
    """构造 100Hz 假 /joint_states：机械臂组正弦位置，steering 定位置，wheels 定速度。"""
    m = JointState()
    m.header.stamp = stamp
    names, pos, vel = [], [], []
    for j in STEERING:
        names.append(j); pos.append(STEER_POS); vel.append(0.0)
    for j in WHEELS:
        names.append(j); pos.append(0.0); vel.append(WHEEL_VEL)
    for j in TORSO + LEFT + RIGHT:
        names.append(j); pos.append(AMP * math.sin(2.0 * math.pi * FREQ * t)); vel.append(0.0)
    m.name = names
    m.position = pos
    m.velocity = vel
    m.effort = [0.0] * len(names)
    return m


def make_c1_state(steer_vals, wheel_vals, stamp):
    """构造 C1 自洽场景 /joint_states：steering 位置 + wheels 速度定值，机械臂组清零。"""
    m = JointState()
    m.header.stamp = stamp
    names, pos, vel = [], [], []
    for j, s in zip(STEERING, steer_vals):
        names.append(j); pos.append(s); vel.append(0.0)
    for j, w in zip(WHEELS, wheel_vals):
        names.append(j); pos.append(0.0); vel.append(w)
    for j in TORSO + LEFT + RIGHT:
        names.append(j); pos.append(0.0); vel.append(0.0)
    m.name = names
    m.position = pos
    m.velocity = vel
    m.effort = [0.0] * len(names)
    return m


def make_laser_scan():
    m = LaserScan()
    m.angle_min = -1.57
    m.angle_max = 1.57
    m.angle_increment = 0.05
    m.range_min = 0.1
    m.range_max = 10.0
    m.ranges = [1.5] * 63
    return m


def make_imu():
    m = Imu()
    m.linear_acceleration.x = 0.1
    m.angular_velocity.z = -0.05
    m.orientation.w = 1.0
    return m


class PerceptionTestNode(Node):
    def __init__(self):
        super().__init__("perception_smoke_test")
        self.joint_frames = []
        self.health_msgs = []
        self.forward_msgs = {fwd: [] for _, fwd, _ in FORWARD_CASES}
        self.joint_hmi = {g: [] for g in GROUPS_EXPECTED}
        self.exit_msgs = []
        self.odom = []
        self.mode = "normal"  # normal / c1_translate / c1_rotate
        self.create_subscription(Odometry, "/perception_self/odometry",
                                 self._cb_odom, 10)
        self.create_subscription(JointStateEstimate, "/perception/joint_state",
                                 self._cb_joint, 10)
        self.create_subscription(String, "/perception/health",
                                 self._cb_health, 10)
        for _, fwd, mtype in FORWARD_CASES:
            self.create_subscription(mtype, fwd, self._mk_forward_cb(fwd), 10)
        # 分发层 sensor_dispatch：关节 5 组分话题（原始内容）+ joint_states 出口
        for g in GROUPS_EXPECTED:
            self.create_subscription(JointState, hmi_joint_topic(g),
                                     self._mk_joint_hmi_cb(g), 10)
        self.create_subscription(JointState, "/perception/sensors/joint_states",
                                 self._cb_exit, 10)
        self.js_pub = self.create_publisher(JointState, "/joint_states", 10)
        self.radar_pub = self.create_publisher(LaserScan, "/radar/scan", 10)
        self.imu_pub = self.create_publisher(Imu, "/imu_data", 10)
        self.publish_timer = self.create_timer(0.01, self._publish)
        self.start = time.time()

    def _cb_joint(self, msg):
        self.joint_frames.append(msg)

    def _cb_health(self, msg):
        self.health_msgs.append(msg.data)

    def _mk_forward_cb(self, fwd):
        def cb(msg):
            self.forward_msgs[fwd].append(msg)
        return cb

    def _mk_joint_hmi_cb(self, g):
        def cb(msg):
            self.joint_hmi[g].append(msg)
        return cb

    def _cb_exit(self, msg):
        self.exit_msgs.append(msg)

    def _cb_odom(self, msg):
        self.odom.append(msg)

    def _publish(self):
        t = time.time() - self.start
        stamp = self.get_clock().now().to_msg()
        if self.mode == "c1_translate":
            self.js_pub.publish(make_c1_state([0.0] * 4, [C1_WHEEL] * 4, stamp))
        elif self.mode == "c1_rotate":
            self.js_pub.publish(make_c1_state(C1_ROTATE_STEERING,
                                              [C1_ROTATE_WHEEL] * 4, stamp))
        else:
            self.js_pub.publish(make_joint_state(t, stamp))
        self.radar_pub.publish(make_laser_scan())  # 持续发布，保持不 stale
        self.imu_pub.publish(make_imu())


def run():
    """执行 perception 冒烟测试，返回 (ok, detail_lines, missing_layer)。"""
    lines = []
    launch = None
    ok = False
    try:
        common.log("启动 perception.launch.py（感知层接收层 6 节点 + health 聚合 + estimator）...")
        launch = common.start_process_group(
            ["ros2", "launch", PACKAGE, "perception.launch.py"])
        time.sleep(6.0)  # 等节点加载 + DDS 发现

        rclpy.init()
        node = PerceptionTestNode()
        spin = rclpy.executors.SingleThreadedExecutor()
        spin.add_node(node)

        # 采样 6s（100Hz 假关节 ≈ 600 帧）
        common.log("发布假数据并采样 /perception/joint_state + 转发 + health (6s)...")
        end = time.time() + 6.0
        while time.time() < end:
            spin.spin_once(timeout_sec=0.05)

        fail = []
        check = lambda cond, desc: (lines.append("%s %s" % ("PASS" if cond else "FAIL", desc)),
                                    fail.append(desc) if not cond else None)

        # 1) 关节状态估计
        frames = node.joint_frames
        check(len(frames) > 50,
              f"/perception/joint_state 收到 {len(frames)} 帧 (期望 >50)")
        if frames:
            last = frames[-1]
            names = [g.group_name for g in last.groups]
            check(names == GROUPS_EXPECTED,
                  f"5 组顺序 {names} (期望 {GROUPS_EXPECTED})")
            # 每帧：组齐全、维度正确、数值有限
            dim_ok = True
            finite_ok = True
            for g in last.groups:
                exp_n = GROUP_JOINTS[g.group_name]
                if list(g.joint_names) != exp_n:
                    dim_ok = False
                for arr in (g.position, g.velocity, g.acceleration):
                    if len(arr) != len(exp_n):
                        dim_ok = False
                    if not all(math.isfinite(v) for v in arr):
                        finite_ok = False
            check(dim_ok, "各组 joint_names 与 position/velocity/acceleration 维度正确")
            check(finite_ok, "各组 position/velocity/acceleration 数值有限")

            # 2) guard 范围核查：steering 超限 10.0 → 位置钳到物理限位 ±3.14
            #    （guard 输出不再透传超限值；原始 10.0 由 hmi 分话题保留，见下方 5b）
            steer_clamp_ok = True
            steer_clamped = None
            for g in last.groups:
                if g.group_name == "steering":
                    steer_clamped = g.position[0]
                    for p in g.position:
                        if abs(p - STEER_POS) < 1e-3 or abs(p) > 3.15:
                            steer_clamp_ok = False
            check(steer_clamp_ok,
                  f"guard 钳制：steering 超限 {STEER_POS} → 物理限位内（末值 {steer_clamped})")

            # 3) TD 组 velocity 随正弦运动变化（非恒零）→ TD 微分估计生效
            td_speed = 0.0
            for g in last.groups:
                if g.group_name in ("torso", "left_arm", "right_arm"):
                    td_speed = max(td_speed, max(abs(v) for v in g.velocity))
            check(td_speed > 0.1,
                  f"TD 组速度估计峰值 {td_speed:.3f} (期望 >0.1，正弦 0.5Hz 幅度 0.3)")

            # 4) steering/wheels 透传
            acc_ok = True
            vel_ok = True
            for g in last.groups:
                if g.group_name == "steering":
                    if any(abs(a) > 1e-9 for a in g.acceleration):
                        acc_ok = False
                if g.group_name == "wheels":
                    if any(abs(v - WHEEL_VEL) > 1e-6 for v in g.velocity):
                        vel_ok = False
                    if any(abs(a) > 1e-9 for a in g.acceleration):
                        acc_ok = False
            check(vel_ok, f"wheels velocity 透传 = {WHEEL_VEL}")
            check(acc_ok, "steering/wheels acceleration = 0（不估，透传组）")

        # 5) 传感器恒等转发（LaserScan / Imu 两类接收节点）
        fwd_ok = True
        for raw, fwd, mtype in FORWARD_CASES:
            samps = node.forward_msgs[fwd]
            if not samps:
                fwd_ok = False
            elif mtype is LaserScan:
                if abs(samps[-1].angle_min + 1.57) > 1e-6 or abs(samps[-1].ranges[0] - 1.5) > 1e-6:
                    fwd_ok = False
            elif mtype is Imu:
                if abs(samps[-1].linear_acceleration.x - 0.1) > 1e-6 \
                        or abs(samps[-1].angular_velocity.z + 0.05) > 1e-6:
                    fwd_ok = False
        names = ", ".join(f"{raw} → {fwd}" for raw, fwd, _ in FORWARD_CASES)
        check(fwd_ok, f"传感器恒等转发 {names}（字段一致）")

        # 5b) 分发层 sensor_dispatch：关节 5 组分话题（原始内容，不钳制，与 guard 输出对照）
        hmi_received = all(node.joint_hmi[g] for g in GROUPS_EXPECTED)
        check(hmi_received, "hmi 5 组分话题均收到（steering/wheels/torso/left_arm/right_arm）")
        hmi_ok = True
        if hmi_received:
            for g in GROUPS_EXPECTED:
                last_h = node.joint_hmi[g][-1]
                exp_n = GROUP_JOINTS[g]
                if list(last_h.name) != exp_n:
                    hmi_ok = False
                if len(last_h.position) != len(exp_n) or len(last_h.velocity) != len(exp_n):
                    hmi_ok = False
            check(hmi_ok, "hmi 各组分话题 joint_names 与 position/velocity 维度正确（raw）")
        # hmi steering 保留原始超限值 10.0（raw、不钳制）——guard /perception/joint_state 已钳制
        hmi_raw_ok = (bool(node.joint_hmi["steering"])
                      and all(abs(p - STEER_POS) <= 1e-6
                             for p in node.joint_hmi["steering"][-1].position))
        check(hmi_raw_ok,
              f"hmi steering position 保留原始 {STEER_POS}（raw、不钳制，与 guard 对照）")

        # 5c) 分发层 sensor_dispatch：关节全量出口 30 关节、等长、数值有限（清理后转发，供转译层）
        n_all = sum(len(GROUP_JOINTS[g]) for g in GROUPS_EXPECTED)
        exit_ok = False
        if node.exit_msgs:
            last_e = node.exit_msgs[-1]
            exit_ok = (len(last_e.name) == n_all
                       and len(last_e.position) == n_all
                       and len(last_e.velocity) == n_all
                       and len(last_e.effort) == n_all
                       and all(math.isfinite(v) for v in last_e.position + last_e.velocity))
        check(exit_ok,
              f"/perception/sensors/joint_states 出口 {n_all} 关节、等长、数值有限")

        # 6) health：收到数据、格式合法、stale 检测生效（未喂流 stale）、已喂流不 stale、
        #    聚合生效（各接收节点片段均已到达）。
        #    各接收节点发布 /perception_self/health/<节点名> 片段，health_aggregator 合并
        #    → /perception/health。测试只喂 radar/imu 两路：image/camera_info/point_cloud
        #    全 stale、4 超声 stale、imu 路 OK → 合并 STALE 列表含未喂流、不含已喂流。
        h = node.health_msgs
        valid = [s for s in h if s == "OK" or s.startswith("STALE:")]
        stale_seen = any(s.startswith("STALE:") for s in h)
        last = h[-1] if h else ""
        fed_fresh = ("IMU" not in last) and ("Radar" not in last)
        # 强断言：聚合真实生效——5 个接收节点片段均已到达，末条不含 unavailable
        # （create_subscription 返回值未持有时聚合恒 unavailable，此断言防回归）。
        agg_ok = ("unavailable" not in last)
        check(len(h) > 0 and len(valid) == len(h),
              f"/perception/health 收到 {len(h)} 条，格式合法 {len(valid)}")
        check(stale_seen, "断流检测生效（未喂的传感器流被标记 STALE，如 Global RGB）")
        check(fed_fresh,
              f"已喂流不 stale：IMU/Radar 不在末条 STALE 列表（末值 {last if stale_seen else '-'}）")
        check(agg_ok,
              f"health 聚合生效：各接收节点片段均已到达（末条无 unavailable，末值 {last}）")

        # 7) C1 轮式里程计（批次 5）：切换假数据为 C1 自洽场景，断言 /perception_self/odometry。
        #    注意：阶段 2 注入在既有断言（guard 钳制 / hmi raw / exit）之后，不影响其采样。
        common.log("C1 里程计：注入纯平移场景（steer=0, wheel=+12.903）...")
        node.odom.clear()
        node.mode = "c1_translate"
        end = time.time() + 1.5
        while time.time() < end:
            spin.spin_once(timeout_sec=0.05)
        if node.odom:
            o = node.odom[-1].twist.twist
            check(abs(o.linear.x - 1.0) < 0.05 and abs(o.linear.y) < 0.05
                  and abs(o.angular.z) < 0.05,
                  f"C1 纯平移 → Vx={o.linear.x:+.3f} Vy={o.linear.y:+.3f} ω={o.angular.z:+.3f} "
                  "(期望 1.0/0/0)")
        else:
            check(False, "C1 纯平移未收到 /perception_self/odometry")

        common.log("C1 里程计：注入纯旋转场景（ROTATE_STEERING, wheel=-3.437）...")
        node.odom.clear()
        node.mode = "c1_rotate"
        end = time.time() + 1.5
        while time.time() < end:
            spin.spin_once(timeout_sec=0.05)
        if node.odom:
            o = node.odom[-1].twist.twist
            check(abs(o.linear.x) < 0.05 and abs(o.linear.y) < 0.05
                  and abs(o.angular.z + 1.0) < 0.05,
                  f"C1 纯旋转 → Vx={o.linear.x:+.3f} Vy={o.linear.y:+.3f} ω={o.angular.z:+.3f} "
                  "(期望 0/0/-1)")
        else:
            check(False, "C1 纯旋转未收到 /perception_self/odometry")
        node.mode = "normal"

        ok = not fail
        lines.append("PASS perception 冒烟测试通过" if ok
                     else "FAIL perception 冒烟测试失败: " + "; ".join(fail))
    finally:
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass
        if launch is not None:
            common.kill_process_group(launch)
        common.cleanup_residual(verbose=False)
    return ok, lines, ("perception" if not ok else None)
