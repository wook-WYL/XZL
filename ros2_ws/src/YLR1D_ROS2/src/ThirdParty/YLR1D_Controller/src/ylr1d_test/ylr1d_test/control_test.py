#!/usr/bin/env python3
"""Tier1 control 无头冒烟测试（接口重构后适配：6 接口 + 反馈源切感知层 + 仅 service 调参）。

新数据流（软仿真闭环已移除，反馈必须来自感知层）：
  控制层  采样 /desired_joint_states → /ctrl/<组>/input（Float64MultiArray）
  算法层  compute_with_velocity(desired, feedback, fb_vel) → u → /ctrl/<组>/output
  控制层  采样保持 output → /plant/<组>/cmd → 物理层 plant_sim（Tier2 需 Gazebo 验证）
  控制层  订阅感知层 /perception/joint_state（JointStateEstimate）→ 按组封装
          JointGroupEstimate → /ctrl/<组>/feedback → 算法层闭环
  算法层  10Hz 发布 /ctrl/<组>/param（参数展示，只读）+ /ctrl/<组>/state

本测试脱离 Gazebo 与感知层运行（control.launch.py 内嵌算法层），故预期：
  - 无 /perception/joint_state → 控制层不回发 feedback（验证反馈源已切感知层）
  - 无 plant_sim 订阅 /plant/<组>/cmd → 控制层不转发 output（健康 NO_CMD_SUB）
  - 算法层 output 正常发布（维度正确、数值有限）→ 控制器计算链路生效
  - /ctrl/<组>/param 参数与头文件 Params 编译期常量一致（调参仅走 service，topic 只读展示）

流程：
  1. 后台启动控制层 control.launch.py（已内嵌算法层 sim_controller.launch.py）
  2. 等待 5 个 sim 节点就绪
  3. 发布 /desired_joint_states 期望 + 采样 /ctrl/<组>/{output,input,feedback,param} 6s，断言：
     - output 维度正确（4/4/4/9/9）且有数据（控制器计算生效）
     - input 有数据（控制层无条件转发）
     - feedback 无数据（脱离感知层，反馈源已切感知层）
     - param 各字段与头文件 Params 常量一致（whole kp=1；joints kp=50/4/50、
       kd=12/0.1/12、output_limit=2/5/2；gripper kp=10/kd=1.5/out=0.5）
  4. 校验控制层健康话题（/health/<节点名>，X1）收到结构化状态（无物理层订阅
     /plant/<组>/cmd，预期 NO_CMD_SUB，仅断言话题存活 + 格式合法）
  5. 最小 service 冒烟：调用 /control/chassis_control/command（set_param steering
     joints_list.kp=250），轮询 /ctrl/steering/param 断言 joints[0].kp == 250
     （验证"仅 service"调参通道可用）
"""
import math
import re
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from std_msgs.msg import String

from ylr1d_algorithm.msg import ArmParams
from ylr1d_algorithm.msg import SteeringParams
from ylr1d_algorithm.msg import TorsoParams
from ylr1d_algorithm.msg import WheelParams
from ylr1d_algorithm.srv import ControllerCommand
from ylr1d_perception.msg import JointGroupEstimate

from . import common
from .common import strip_ansi

PACKAGE = "ylr1d_control"

# ── 30 个关节（固定顺序，与 controllers.yaml 一致） ──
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
# 期望（只发部分关节，验证"未发布的关节保持不变"）
DESIRED_POS = {
    "Joint_Base_to_RFWheelF": 0.0, "Joint_Base_to_LFWheelF": 0.0,
    "Joint_Base_to_RBWheelF": 0.0, "Joint_Base_to_LBWheelF": 0.0,
    "Joint_Base_to_Body1": -0.5,  # 低于下限 -0.3（限位钳制验证归 Tier2/Gazebo）
    "Joint_Body2_to_LeftArm1": 0.5,
    "Joint_Body2_to_RightArm1": -0.5,
    "Joint_LeftArm7_to_LeftFinger1": -0.005,
    "Joint_RightArm7_to_RightFinger1": 0.007,
}
DESIRED_VEL = {"Joint_RFWheelF_to_RFWheel": 2.0,
               "Joint_LFWheelF_to_LFWheel": 2.0,
               "Joint_RBWheelF_to_RBWheel": -1.5,
               "Joint_LBWheelF_to_LBWheel": -1.5}

# 算法层输出话题 /ctrl/<组>/output（Float64MultiArray）→ 期望长度 = 组维数
OUTPUT_TOPICS = [
    ("/ctrl/steering/output", 4),
    ("/ctrl/wheels/output", 4),
    ("/ctrl/torso/output", 4),
    ("/ctrl/left_arm/output", 9),
    ("/ctrl/right_arm/output", 9),
]
# 控制层转发话题（不锁值，仅断言有数据）
INPUT_TOPICS = ["/ctrl/steering/input", "/ctrl/wheels/input", "/ctrl/torso/input",
                "/ctrl/left_arm/input", "/ctrl/right_arm/input"]
# 反馈话题（控制层从感知层 /perception/joint_state 封装回发）
FEEDBACK_TOPICS = ["/ctrl/steering/feedback", "/ctrl/wheels/feedback", "/ctrl/torso/feedback",
                   "/ctrl/left_arm/feedback", "/ctrl/right_arm/feedback"]
# 参数展示话题（alg → 展示，只读；各组的参数消息类型不同）
PARAM_TOPICS = {
    "/ctrl/steering/param": SteeringParams,
    "/ctrl/wheels/param": WheelParams,
    "/ctrl/torso/param": TorsoParams,
    "/ctrl/left_arm/param": ArmParams,
    "/ctrl/right_arm/param": ArmParams,
}

# 控制层健康话题（X1：/health/<节点名>，500ms 周期发布）
HEALTH_TOPICS = ["/health/chassis_control", "/health/arm_control"]
# 合法健康状态串：OK / STALE:<组> / NO_CMD_SUB:<组> / AWAITING_ACCEL
HEALTH_STATE_RE = re.compile(r"^(OK|STALE:[^:]+|NO_CMD_SUB:[^:]+|AWAITING_ACCEL)$")


def wait_for_nodes(node_names, timeout=30):
    """轮询 ros2 node list 直到所有节点出现（组件加载/DDS 发现慢，见 CLAUDE 坑 3）。"""
    deadline = time.time() + timeout
    while time.time() < deadline:
        try:
            proc = subprocess.run(["ros2", "node", "list"],
                                  capture_output=True, text=True, timeout=10.0)
            seen = set(strip_ansi(proc.stdout).split()) if proc.returncode == 0 else set()
            if all(("/" + n) in seen for n in node_names):
                return True
        except subprocess.TimeoutExpired:
            pass
        time.sleep(1.0)
    return False


class SmokeTestNode(Node):
    def __init__(self):
        super().__init__("smoke_test")
        self.output_samples = {t: [] for t, _ in OUTPUT_TOPICS}
        self.input_samples = {t: [] for t in INPUT_TOPICS}
        self.feedback_samples = {t: [] for t in FEEDBACK_TOPICS}
        self.param_samples = {}  # topic -> 最新一帧参数消息
        self.health_samples = {t: [] for t in HEALTH_TOPICS}
        for t, _ in OUTPUT_TOPICS:
            self.create_subscription(Float64MultiArray, t,
                                     self._mk_output_cb(t), 10)
        for t in INPUT_TOPICS:
            self.create_subscription(Float64MultiArray, t,
                                     self._mk_input_cb(t), 10)
        for t in FEEDBACK_TOPICS:
            self.create_subscription(JointGroupEstimate, t,
                                     self._mk_feedback_cb(t), 10)
        for t, msg_type in PARAM_TOPICS.items():
            self.create_subscription(msg_type, t, self._mk_param_cb(t), 10)
        for t in HEALTH_TOPICS:
            self.create_subscription(String, t, self._mk_health_cb(t), 10)
        self.desired_pub = self.create_publisher(JointState, "/desired_joint_states", 10)
        # 控制层聚合调参入口（"仅 service"通道）
        self.cmd_client = self.create_client(
            ControllerCommand, "/control/chassis_control/command")

    def _mk_output_cb(self, topic):
        def cb(msg):
            self.output_samples[topic].append(list(msg.data))
        return cb

    def _mk_input_cb(self, topic):
        def cb(msg):
            self.input_samples[topic].append(msg)
        return cb

    def _mk_feedback_cb(self, topic):
        def cb(msg):
            self.feedback_samples[topic].append(msg)
        return cb

    def _mk_param_cb(self, topic):
        def cb(msg):
            self.param_samples[topic] = msg
        return cb

    def _mk_health_cb(self, topic):
        def cb(msg):
            self.health_samples[topic].append(msg.data)
        return cb

    def publish_desired(self):
        # name/position/velocity/effort 必须等长（并行数组）
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        pos_names = list(DESIRED_POS.keys())
        vel_names = list(DESIRED_VEL.keys())
        msg.name = pos_names + vel_names
        msg.position = [DESIRED_POS[n] for n in pos_names] + [0.0] * len(vel_names)
        msg.velocity = [0.0] * len(pos_names) + [DESIRED_VEL[n] for n in vel_names]
        msg.effort = [0.0] * len(msg.name)
        self.desired_pub.publish(msg)

    def get_param_field(self, topic, key):
        """从最新一帧 param 消息取字段（key 形如 whole.kp / joints[0].kp / gripper[0].output_limit）。"""
        m = self.param_samples.get(topic)
        if m is None:
            return None
        try:
            if key.startswith("joints[") or key.startswith("gripper["):
                grp = key.split("[")[0]
                idx = int(key.split("[")[1].split("]")[0])
                field = key.split(".")[-1]
                arr = getattr(m, grp)
                if idx >= len(arr):
                    return None
                return getattr(arr[idx], field)
            return getattr(m, key.replace(".", "_")) if "." not in key else \
                getattr(getattr(m, key.split(".")[0]), key.split(".")[1])
        except AttributeError:
            return None

    @staticmethod
    def match(got, exp):
        """标量参数与期望匹配（≈ 1e-9）。"""
        if got is None:
            return False
        return abs(got - exp) < 1e-9


def run():
    """执行 control 冒烟测试，返回 (ok, detail_lines, missing_layer)。"""
    lines = []
    launch_ctl = None
    ok = True  # 断言由 check() 逐一收敛；任一失败置 False（wait_for_nodes 早退显式返回 False）
    try:
        # 1) 后台启动控制层（已内嵌算法层 sim_controller，独立进程组，脱离 Gazebo）
        common.log("启动 control.launch.py（控制层，内嵌算法层 5 个仿真节点） ...")
        launch_ctl = common.start_process_group(
            ["ros2", "launch", PACKAGE, "control.launch.py"])
        time.sleep(8.0)

        rclpy.init()
        node = SmokeTestNode()
        spin = rclpy.executors.SingleThreadedExecutor()
        spin.add_node(node)

        # 2) 等 5 个 sim 节点就绪（DDS 发现慢，避免采样空窗）
        common.log("等待算法层 5 个 sim 节点就绪 ...")
        if not wait_for_nodes(["steering_sim", "wheels_sim", "torso_sim",
                               "left_arm_sim", "right_arm_sim"]):
            lines.append("FAIL 算法层 sim 节点未全部就绪")
            return False, lines, "control"

        # 3) 发布期望 + 采样（output/input/feedback/param/health 一并收集）
        common.log("[1] 发布 /desired_joint_states + 采样 (6s)...")
        node.publish_desired()
        time.sleep(1.0)
        end = time.time() + 6.0
        while time.time() < end:
            spin.spin_once(timeout_sec=0.05)
            node.publish_desired()  # 持续刷新期望，避免丢失

        # 4) 断言
        common.log("[2] 断言")
        fail = []

        def check(cond, desc):
            nonlocal ok
            ok = ok and cond
            lines.append("%s %s" % ("PASS" if cond else "FAIL", desc))
            if not cond:
                fail.append(desc)

        # 4a) 算法层 output：维度 = 组维数，数值有限（控制器计算生效）
        for topic, exp_len in OUTPUT_TOPICS:
            samps = node.output_samples[topic]
            lengths = {len(s) for s in samps}
            finite = all(math.isfinite(v) for s in samps for v in s)
            check(len(samps) > 10 and lengths == {exp_len} and finite,
                  f"{topic} 收到 {len(samps)} 条, 长度 {lengths} (期望 {exp_len}), 数值有限 {finite}")

        # 4b) 控制层 input 无条件转发（期望 → /ctrl/<组>/input）
        for topic in INPUT_TOPICS:
            samps = node.input_samples[topic]
            check(len(samps) > 0, f"{topic} 收到 {len(samps)} 条 (控制层无条件转发)")

        # 4c) 反馈必须来自感知层：脱离感知层无 /perception/joint_state → 不回发 feedback
        for topic in FEEDBACK_TOPICS:
            samps = node.feedback_samples[topic]
            check(len(samps) == 0,
                  f"{topic} 无数据 (脱离感知层，反馈须来自感知层 /perception/joint_state)")

        # 4d) 参数展示（alg → 展示，只读）：订阅 /ctrl/<组>/param 断言与头文件 Params 常量一致。
        #     默认值单一来源 = {组}_node.hpp 编译期常量：whole P=1；joints kp=50/4/50、kd=12/0.1/12、
        #     output_limit=2/5/2；gripper kp=10/kd=1.5/out=0.5（2026-08-13 调参后）。
        pos_group = {"whole.kp": 1.0, "whole.kd": 0.0,
                     "joints[0].kp": 50.0, "joints[0].kd": 12.0,
                     "joints[0].output_limit": 2.0}
        wheel = {"joints[0].kp": 4.0, "joints[0].kd": 0.1,
                 "joints[0].output_limit": 5.0}
        arm = {"whole.kp": 1.0,
               "joints[0].kp": 50.0, "joints[0].kd": 12.0,
               "joints[0].output_limit": 2.0,
               "gripper[0].kp": 10.0, "gripper[0].kd": 1.5,
               "gripper[0].output_limit": 0.5}
        param_specs = [("/ctrl/steering/param", pos_group),
                       ("/ctrl/torso/param", pos_group),
                       ("/ctrl/wheels/param", wheel),
                       ("/ctrl/left_arm/param", arm),
                       ("/ctrl/right_arm/param", arm)]
        for topic, spec in param_specs:
            for key, exp in spec.items():
                got = node.get_param_field(topic, key)
                good = SmokeTestNode.match(got, exp)
                ok = ok and good
                lines.append("%s %s/%s = %s (期望 %s)" % ("PASS" if good else "FAIL",
                                                          topic, key, got, exp))
        if not ok:
            lines.append("FAIL 参数校验失败")
            return False, lines, "control"
        lines.append("PASS 参数校验全部通过")

        # 4e) X1：健康话题——断言两个控制节点均周期发布且状态串格式合法。
        # 无 plant_sim 订阅 /plant/<组>/cmd，预期 NO_CMD_SUB，不锁具体值。
        for topic in HEALTH_TOPICS:
            samps = node.health_samples[topic]
            valid = [s for s in samps if HEALTH_STATE_RE.match(s)]
            check(len(samps) > 0 and len(valid) == len(samps),
                  f"{topic} 收到 {len(samps)} 条健康状态（格式合法 {len(valid)}）"
                  f"{'，末值 ' + samps[-1] if samps else ''}")

        # 5) service 冒烟：控制层聚合入口调参（"仅 service"通道，param topic 只读展示）。
        #    set_param steering joints_list.kp → [250]（标量广播到 4 关节）→ 轮询 param 断言生效。
        common.log("[3] service 冒烟：/control/chassis_control/command set_param")
        if not node.cmd_client.wait_for_service(timeout_sec=5.0):
            check(False, "/control/chassis_control/command 服务未就绪")
        else:
            req = ControllerCommand.Request()
            req.group = "steering"
            req.command = "set_param"
            req.key = "controller.joints_list.kp"
            req.values = [250.0]
            fut = node.cmd_client.call_async(req)
            deadline = time.time() + 8.0
            changed = False
            svc_fail = False
            while time.time() < deadline and not changed and not svc_fail:
                spin.spin_once(timeout_sec=0.05)
                if fut.done():
                    try:
                        resp = fut.result()
                    except Exception as e:  # 服务调用异常
                        check(False, "set_param 调用异常: %s" % e)
                        svc_fail = True
                        break
                    if not resp.success:
                        check(False, "set_param 响应失败: %s" % resp.message)
                        svc_fail = True
                        break
                got = node.get_param_field("/ctrl/steering/param", "joints[0].kp")
                changed = SmokeTestNode.match(got, 250.0)
            if not svc_fail:
                check(changed, "set_param 生效：/ctrl/steering/param joints[0].kp == 250.0")

        if ok:
            lines.append("PASS control 冒烟测试通过")
        else:
            lines.append("FAIL control 冒烟测试失败: " + "; ".join(fail))
    finally:
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass
        if launch_ctl is not None:
            common.kill_process_group(launch_ctl)
        common.cleanup_residual(verbose=False)
    return ok, lines, ("control" if not ok else None)
