#!/usr/bin/env python3
"""Tier1 fault 故障注入测试（B1 档，2026-08-14，脱离 Gazebo 假数据喂入）。

目标：把已落地的鲁棒性机制从"代码里有"变成"故障注入有证"——
每个用例**主动制造故障**（kill 真实节点进程 / 停发上游话题），断言机制在
预期时间窗内反应。测试进程组 env 统一 ROS_LOCALHOST_ONLY=1（与节点同 DDS 组，
见 CLAUDE.md 陷阱 22）。

用例（核心 5 个，显式 --tests fault 才跑）：
  1. C1/C2 断流停止转发：起独立算法层（sim_controller_separate）+ 独立控制层
     （control_separate），喂假 desired + 感知测量使链路稳定 → kill steering_sim
     节点进程 → 断言 ≤3s 内 /health/chassis_control 变 STALE:steering 且
     /plant/steering/cmd 停发（C1 新鲜度门限 + C2 断流停止转发）。
  2. 模型冻结（R5 措辞实证）：控制层 + 假 output（冒充算法层）+ 假感知测量 →
     /ctrl/<组>/feedback 随模型积分变化 → 停发两者 → 断言 feedback 冻结
     （值恒定不变：模型既不积分也不校正，照常发布但内容是冻结的模型状态）。
  3. E_STOP 三态：独立 plant_sim 组件（plant_sim_standalone.launch.py，脱离
     Gazebo）+ 假 30 关节 joint_states 初始化 + 发 /plant/<组>/cmd →
     健康 AWAITING_ACCEL（未收 cmd）→ OK（收到）→ E_STOP:<组>（停发），且
     wheels 命令归零 / 位置组命令保持（B2-R4 三态 + 急停行为）。
  4. 健康话题死亡（P09 事实基础）：控制层健康话题有帧 → kill chassis_control
     进程 → 断言 /health/chassis_control 停发（arm 健康话题作对照仍在发）。
  5. B3 respawn：起 composition 版 sim_controller.launch.py（容器带 respawn）
     → 等节点就绪 → SIGKILL arm 容器进程 → 断言 ≤30s 内 arm_control 等节点
     重新出现（launch respawn 看门狗生效）。

失败定位：返回 missing_layer=None（不触发分层补跑——本测试直接验证机制）。
"""
import math
import os
import signal
import subprocess
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from std_msgs.msg import String

from ylr1d_perception.msg import JointGroupEstimate
from ylr1d_perception.msg import JointStateEstimate

from . import common
from .common import strip_ansi

os.environ.setdefault("ROS_LOCALHOST_ONLY", "1")  # 测试进程与节点同 DDS 组

PACKAGE_CONTROL = "ylr1d_control"
PACKAGE_ALGORITHM = "ylr1d_algorithm"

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
GROUP_JOINTS = {"steering": STEERING, "wheels": WHEELS, "torso": TORSO,
                "left_arm": LEFT, "right_arm": RIGHT}
ALL_JOINTS = STEERING + WHEELS + TORSO + LEFT + RIGHT

AMP = 0.3
FREQ = 0.5


def wait_for_nodes(node_names, timeout=40):
    """轮询 ros2 node list 直到所有节点出现（组件加载/DDS 发现慢）。"""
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


def pgrep_pids(pattern):
    """按完整命令行模式拿 PID（字符类防自匹配，CLAUDE 坑 11）。"""
    try:
        proc = subprocess.run(["pgrep", "-f", pattern],
                              capture_output=True, text=True, timeout=10.0)
    except subprocess.TimeoutExpired:
        return []
    if proc.returncode != 0:
        return []
    out = []
    for ln in proc.stdout.split():
        try:
            out.append(int(ln))
        except ValueError:
            pass
    return out


def kill_pids(pids):
    """SIGKILL 一组 PID（进程可能已死，忽略）。"""
    for pid in pids:
        try:
            os.kill(pid, signal.SIGKILL)
        except (ProcessLookupError, PermissionError):
            pass


def make_joint_states(t):
    """30 关节假 /perception/sensors/joint_states（plant_sim 初始化源）：机械臂正弦。"""
    m = JointState()
    names, pos, vel = [], [], []
    for j in STEERING:
        names.append(j); pos.append(0.0); vel.append(0.0)
    for j in WHEELS:
        names.append(j); pos.append(0.0); vel.append(0.5)
    for j in TORSO + LEFT + RIGHT:
        names.append(j); pos.append(AMP * math.sin(2.0 * math.pi * FREQ * t)); vel.append(0.0)
    m.name = names
    m.position = pos
    m.velocity = vel
    m.effort = [0.0] * len(names)
    return m


def make_estimate(t):
    """5 组感知测量（/perception/joint_state，控制层模型校正源）。"""
    m = JointStateEstimate()
    for gname, joints in GROUP_JOINTS.items():
        g = JointGroupEstimate()
        g.group_name = gname
        g.joint_names = list(joints)
        if gname in ("torso", "left_arm", "right_arm"):
            g.position = [AMP * math.sin(2.0 * math.pi * FREQ * t)] * len(joints)
            g.velocity = [2.0 * math.pi * FREQ * AMP * math.cos(2.0 * math.pi * FREQ * t)] * len(joints)
        else:
            g.position = [0.0] * len(joints)
            g.velocity = [0.5 if gname == "wheels" else 0.0] * len(joints)
        g.acceleration = [0.0] * len(joints)
        m.groups.append(g)
    return m


def make_cmd(size, value=1.0):
    m = Float64MultiArray()
    m.data = [value] * size
    return m


# ── 用例 1+2 共用节点：控制层（health + cmd + feedback 采样）──
class CtrlStackNode(Node):
    def __init__(self):
        super().__init__("fault_ctrl_stack")
        self.cmd_samples = {}
        self.feedback_samples = {}
        self.health_samples = {"chassis": [], "arm": []}
        self.desired_pub = self.create_publisher(JointState, "/desired_joint_states", 10)
        self.est_pub = self.create_publisher(JointStateEstimate, "/perception/joint_state", 10)
        # C3：订阅 /plant/<组>/cmd 使控制层转发（不订阅则 NO_CMD_SUB 不转发）
        for g in ("steering", "wheels", "torso", "left_arm", "right_arm"):
            self.create_subscription(Float64MultiArray, "/plant/%s/cmd" % g,
                                     self._mk_cmd_cb(g), 10)
            self.create_subscription(JointGroupEstimate, "/ctrl/%s/feedback" % g,
                                     self._mk_fb_cb(g), 10)
        self.create_subscription(String, "/health/chassis_control",
                                 lambda m: self.health_samples["chassis"].append(m.data), 10)
        self.create_subscription(String, "/health/arm_control",
                                 lambda m: self.health_samples["arm"].append(m.data), 10)
        self.publish = True
        self.publish_est = True
        self.t0 = time.time()
        self.timer = self.create_timer(0.02, self._tick)

    def _mk_cmd_cb(self, g):
        def cb(m):
            self.cmd_samples.setdefault(g, []).append(m.data)
        return cb

    def _mk_fb_cb(self, g):
        def cb(m):
            self.feedback_samples.setdefault(g, []).append(m)
        return cb

    def _tick(self):
        if not self.publish:
            return
        t = time.time() - self.t0
        # desired：30 关节——机械臂组正弦期望（让算法层有输出），其余 0。
        d = JointState()
        names, pos = [], []
        for gname, joints in GROUP_JOINTS.items():
            for j in joints:
                names.append(j)
                if gname in ("torso", "left_arm", "right_arm"):
                    pos.append(AMP * math.sin(2.0 * math.pi * FREQ * t))
                else:
                    pos.append(0.0)
        d.name = names
        d.position = pos
        d.velocity = [0.0] * len(names)
        d.effort = [0.0] * len(names)
        self.desired_pub.publish(d)
        if self.publish_est:
            self.est_pub.publish(make_estimate(t))


# ── 用例 3 节点：plant_sim 三态 ──
class PlantSimNode(Node):
    def __init__(self):
        super().__init__("fault_plant_sim")
        self.health = []
        self.cmd_phys = {}   # 物理命令话题（plant_sim 转发）
        self.js_pub = self.create_publisher(JointState, "/perception/sensors/joint_states", 10)
        self.cmd_pubs = {}
        for g in ("steering", "wheels", "torso", "left_arm", "right_arm"):
            self.cmd_pubs[g] = self.create_publisher(Float64MultiArray, "/plant/%s/cmd" % g, 10)
        self.create_subscription(String, "/health/plant_sim",
                                 lambda m: self.health.append(m.data), 10)
        phys = {"steering": "/chassis_steering_controller/commands",
                "wheels": "/chassis_wheels_controller/commands",
                "torso": "/torso_controller/commands",
                "left_arm": "/left_arm_controller/commands",
                "right_arm": "/right_arm_controller/commands"}
        for g, t in phys.items():
            self.create_subscription(Float64MultiArray, t, self._mk_phys_cb(g), 10)
        self.publish_cmd = False
        self.cmd_val = 1.0
        self.t0 = time.time()
        self.timer = self.create_timer(0.02, self._tick)

    def _mk_phys_cb(self, g):
        def cb(m):
            self.cmd_phys.setdefault(g, []).append(m.data)
        return cb

    def _tick(self):
        self.js_pub.publish(make_joint_states(time.time() - self.t0))
        if self.publish_cmd:
            # 全部 5 组都发 cmd（否则其余组保持 AWAITING_ACCEL，健康不会到 OK）
            for g in GROUP_JOINTS:
                self.cmd_pubs[g].publish(make_cmd(len(GROUP_JOINTS[g]), self.cmd_val))


# ── 用例 5 节点：B3 respawn 探测 ──
def _test_c1c2(lines, check):
    """用例 1：C1/C2 断流停止转发。"""
    ctl = alg = None
    try:
        common.log("[fault-1] 启动控制层独立版 + 算法层独立版 ...")
        ctl = common.start_process_group(
            ["ros2", "launch", PACKAGE_CONTROL, "control_separate.launch.py"])
        alg = common.start_process_group(
            ["ros2", "launch", PACKAGE_ALGORITHM, "sim_controller_separate.launch.py"])
        if not wait_for_nodes(["chassis_control", "arm_control",
                               "steering_sim", "wheels_sim", "torso_sim",
                               "left_arm_sim", "right_arm_sim"]):
            check(False, "fault-1 控制/算法层节点未就绪")
            return
        time.sleep(2.0)  # 等 DDS 稳定 + 首帧
        rclpy.init()
        node = CtrlStackNode()
        spin = rclpy.executors.SingleThreadedExecutor()
        spin.add_node(node)
        # 稳定期：喂 desired + 感知测量 3s，确认链路 OK
        common.log("[fault-1] 稳定期 3s（期望 + 感知测量）...")
        end = time.time() + 3.0
        while time.time() < end:
            spin.spin_once(timeout_sec=0.05)
        stable_cmd = len(node.cmd_samples.get("steering", []))
        check(stable_cmd > 20,
              "fault-1 稳定期 /plant/steering/cmd 有 %d 帧（>20，链路通）" % stable_cmd)
        ok_before = any(h == "OK" for h in node.health_samples["chassis"])
        check(ok_before, "fault-1 kill 前 /health/chassis_control 出现过 OK")
        # 注入：kill steering_sim 节点进程
        pids = pgrep_pids("[s]teering_sim_node")
        common.log("fault-1 kill steering_sim 进程 %s" % pids)
        kill_pids(pids)
        # 先等 1.5s 让断流判定生效（C2 的 500ms 门限 + 健康 500ms 周期 + WSL 抖动），
        # 期间 cmd 会继续转发最后值（断流判定前不停止，见 C2 语义）。
        end = time.time() + 1.5
        while time.time() < end:
            spin.spin_once(timeout_sec=0.05)
        # 稳定后观察 2s：健康 STALE + cmd 停发
        node.cmd_samples.clear()
        node.health_samples["chassis"].clear()
        end = time.time() + 2.0
        while time.time() < end:
            spin.spin_once(timeout_sec=0.05)
        h = node.health_samples["chassis"]
        stale_seen = any(s.startswith("STALE:steering") for s in h)
        check(stale_seen, "fault-1 kill 后健康变 STALE:steering（%s）"
              % (h[-1] if h else "-"))
        cmd_after = len(node.cmd_samples.get("steering", []))
        check(cmd_after == 0,
              "fault-1 kill 后 /plant/steering/cmd 停发（%d 帧，期望 0）" % cmd_after)
        rclpy.shutdown()
    finally:
        for p in (ctl, alg):
            if p is not None:
                common.kill_process_group(p)
        common.cleanup_residual(verbose=False)


def _test_model_freeze(lines, check):
    """用例 2：模型冻结（R5 实证）——停发 output + 感知测量 → feedback 值恒定。"""
    ctl = None
    try:
        common.log("[fault-2] 启动控制层独立版（模型冻结）...")
        ctl = common.start_process_group(
            ["ros2", "launch", PACKAGE_CONTROL, "control_separate.launch.py"])
        if not wait_for_nodes(["chassis_control", "arm_control"]):
            check(False, "fault-2 控制层节点未就绪")
            return
        time.sleep(2.0)
        rclpy.init()
        node = CtrlStackNode()
        spin = rclpy.executors.SingleThreadedExecutor()
        spin.add_node(node)
        # 假算法层 output 发布器（模拟 /ctrl/<组>/output）
        out_pubs = {}
        for g in ("steering", "wheels", "torso", "left_arm", "right_arm"):
            out_pubs[g] = node.create_publisher(
                Float64MultiArray, "/ctrl/%s/output" % g, 10)
        out_pub_flag = {"on": True}
        def _pump():
            if not out_pub_flag["on"]:
                return
            for g in ("steering", "wheels", "torso", "left_arm", "right_arm"):
                out_pubs[g].publish(make_cmd(len(GROUP_JOINTS[g]), 0.5))
        pump_timer = node.create_timer(0.01, _pump)
        # 变化期 2s：模型积分推进，feedback 变化
        common.log("[fault-2] 变化期 2s（output + 感知测量）...")
        end = time.time() + 2.0
        while time.time() < end:
            spin.spin_once(timeout_sec=0.05)
        fb = node.feedback_samples.get("torso", [])
        if len(fb) >= 2:
            vals = [f.position[0] for f in fb]
            check(max(vals) - min(vals) > 1e-3,
                  "fault-2 变化期 feedback 变化（Δ=%.4f）" % (max(vals) - min(vals)))
        else:
            check(False, "fault-2 变化期未收到 torso feedback")
        # 冻结注入：停 output + 停感知测量。
        # 先等 1.5s 让断流判定生效（output 仍"新鲜"期间模型照常积分 500ms）+ 排空队列，
        # 再测冻结。
        out_pub_flag["on"] = False
        node.publish_est = False
        end = time.time() + 1.5
        while time.time() < end:
            spin.spin_once(timeout_sec=0.05)
        node.feedback_samples["torso"].clear()
        end = time.time() + 2.0
        while time.time() < end:
            spin.spin_once(timeout_sec=0.05)
        fb2 = node.feedback_samples.get("torso", [])
        if len(fb2) >= 3:
            vals2 = [f.position[0] for f in fb2]
            frozen = max(vals2) - min(vals2) < 1e-9
            check(frozen, "fault-2 停发后 feedback 冻结（Δ=%.2e，期望 0）"
                  % (max(vals2) - min(vals2)))
        else:
            check(False, "fault-2 冻结期未收到 torso feedback（%d 帧）" % len(fb2))
        rclpy.shutdown()
    finally:
        if ctl is not None:
            common.kill_process_group(ctl)
        common.cleanup_residual(verbose=False)


def _test_estop(lines, check):
    """用例 3：E_STOP 三态 + 急停行为。"""
    launch = None
    try:
        common.log("[fault-3] 启动 plant_sim 独立组件（plant_sim_standalone.launch.py）...")
        launch = common.start_process_group(
            ["ros2", "launch", "ylr1d_test", "plant_sim_standalone.launch.py"])
        if not wait_for_nodes(["plant_sim"]):
            check(False, "fault-3 plant_sim 组件未就绪")
            return
        time.sleep(2.0)
        rclpy.init()
        node = PlantSimNode()
        spin = rclpy.executors.SingleThreadedExecutor()
        spin.add_node(node)
        # AWAITING_ACCEL：已初始化（假 joint_states 在发）但未收 cmd
        common.log("[fault-3] 阶段 A：只发 joint_states（无 cmd）...")
        end = time.time() + 2.0
        while time.time() < end:
            spin.spin_once(timeout_sec=0.05)
        h = node.health
        awaiting = any(s.startswith("AWAITING_ACCEL") for s in h)
        check(awaiting, "fault-3 未收 cmd → 健康 AWAITING_ACCEL（%s）"
              % (h[-1] if h else "-"))
        # OK：发 cmd
        common.log("[fault-3] 阶段 B：发 /plant/<组>/cmd ...")
        node.publish_cmd = True
        node.cmd_val = 1.0
        end = time.time() + 2.0
        while time.time() < end:
            spin.spin_once(timeout_sec=0.05)
        h = node.health
        ok_seen = any(s == "OK" for s in h)
        check(ok_seen, "fault-3 收到 cmd → 健康 OK（%s）" % (h[-1] if h else "-"))
        # E_STOP：停发 cmd
        common.log("[fault-3] 阶段 C：停发 cmd → 期望 E_STOP ...")
        node.publish_cmd = False
        node.health.clear()
        node.cmd_phys.clear()
        end = time.time() + 3.0
        while time.time() < end:
            spin.spin_once(timeout_sec=0.05)
        h = node.health
        estop = any(s.startswith("E_STOP:") and "steering" in s and "wheels" in s for s in h)
        check(estop, "fault-3 停发 cmd → 健康 E_STOP:steering,wheels（%s）"
              % (h[-1] if h else "-"))
        # 急停行为：wheels 物理命令归零、位置组命令**冻结**（断流后不再变化）。
        # 注：停发 cmd 后 plant_sim 仍会积分至 kStaleTimeout(500ms) 才冻结，故不比对
        # "断流前值"，而比对冻结后末两帧相等（值不再变化 = 保持）。
        w = node.cmd_phys.get("wheels", [])
        s = node.cmd_phys.get("steering", [])
        if w and s and len(s) >= 3:
            w_last = w[-1]
            s_last, s_prev = s[-1], s[-2]
            wheels_zero = all(abs(x) < 1e-9 for x in w_last)
            hold = len(s_last) == len(s_prev) and all(
                abs(s_last[i] - s_prev[i]) < 1e-9 for i in range(len(s_last)))
            check(wheels_zero, "fault-3 wheels 物理命令归零（%s）" % (w_last,))
            check(hold, "fault-3 steering 物理命令冻结（末两帧 %s → %s）" % (s_prev, s_last))
        else:
            check(False, "fault-3 未收到物理命令话题（wheels=%d steering=%d）"
                  % (len(w), len(s)))
        rclpy.shutdown()
    finally:
        if launch is not None:
            common.kill_process_group(launch)
        common.cleanup_residual(verbose=False)


def _test_health_death(lines, check):
    """用例 4：健康话题死亡（kill 节点 → 话题停发）。"""
    ctl = None
    try:
        common.log("[fault-4] 启动控制层独立版（健康死亡）...")
        ctl = common.start_process_group(
            ["ros2", "launch", PACKAGE_CONTROL, "control_separate.launch.py"])
        if not wait_for_nodes(["chassis_control", "arm_control"]):
            check(False, "fault-4 控制层节点未就绪")
            return
        time.sleep(2.0)
        rclpy.init()
        node = CtrlStackNode()
        spin = rclpy.executors.SingleThreadedExecutor()
        spin.add_node(node)
        node.publish = False  # 不发假数据，只看健康话题
        # 采样确认两健康话题都在发
        end = time.time() + 1.5
        while time.time() < end:
            spin.spin_once(timeout_sec=0.05)
        n_before = len(node.health_samples["chassis"])
        check(n_before > 2, "fault-4 kill 前 /health/chassis_control 有 %d 条（>2）" % n_before)
        # kill chassis_control
        pids = pgrep_pids("[c]hassis_control")
        common.log("fault-4 kill chassis_control 进程 %s" % pids)
        kill_pids(pids)
        # 先等 0.8s（进程死亡 + DDS 队列中最后一帧排空），再测停发
        end = time.time() + 0.8
        while time.time() < end:
            spin.spin_once(timeout_sec=0.05)
        node.health_samples["chassis"].clear()
        node.health_samples["arm"].clear()
        end = time.time() + 3.0
        while time.time() < end:
            spin.spin_once(timeout_sec=0.05)
        n_chassis = len(node.health_samples["chassis"])
        n_arm = len(node.health_samples["arm"])
        check(n_chassis == 0,
              "fault-4 kill 后 /health/chassis_control 停发（%d 条，期望 0）" % n_chassis)
        check(n_arm > 2,
              "fault-4 对照：/health/arm_control 仍在发（%d 条）" % n_arm)
        rclpy.shutdown()
    finally:
        if ctl is not None:
            common.kill_process_group(ctl)
        common.cleanup_residual(verbose=False)


def _test_respawn(lines, check):
    """用例 5：B3 respawn——kill arm 容器进程 → 节点自动恢复。"""
    launch = None
    try:
        common.log("[fault-5] 启动 composition 版 sim_controller.launch.py（容器带 respawn）...")
        launch = common.start_process_group(
            ["ros2", "launch", PACKAGE_ALGORITHM, "sim_controller.launch.py"])
        if not wait_for_nodes(["arm_control", "torso_sim", "chassis_control", "steering_sim"]):
            check(False, "fault-5 容器节点未就绪")
            return
        # kill arm 容器进程（arm_sim_container 节点名出现在命令行）
        pids = pgrep_pids("[a]rm_sim_container")
        common.log("fault-5 SIGKILL arm 容器进程 %s" % pids)
        kill_pids(pids)
        # 等 ≤30s 容器 respawn + 组件重载 + 节点恢复
        recovered = wait_for_nodes(["arm_control", "torso_sim"], timeout=30)
        check(recovered, "fault-5 SIGKILL 容器后 ≤30s arm_control/torso_sim 重新出现（respawn 生效）")
    finally:
        if launch is not None:
            common.kill_process_group(launch)
        common.cleanup_residual(verbose=False)


def run():
    """执行 B1 故障注入测试，返回 (ok, detail_lines, missing_layer)。"""
    lines = []
    fail = []
    ok = True

    def check(cond, desc):
        nonlocal ok
        ok = ok and cond
        lines.append("%s %s" % ("PASS" if cond else "FAIL", desc))
        if not cond:
            fail.append(desc)

    try:
        _test_c1c2(lines, check)
        _test_model_freeze(lines, check)
        _test_estop(lines, check)
        _test_health_death(lines, check)
        _test_respawn(lines, check)
        lines.append("PASS fault 故障注入测试通过（5 用例）" if ok
                     else "FAIL fault 故障注入测试失败: " + "; ".join(fail))
    finally:
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass
        common.cleanup_residual(verbose=False)
    return ok, lines, None