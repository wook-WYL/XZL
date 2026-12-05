#!/usr/bin/env python3
"""Tier2 决策层全流程测试（真实 Gazebo，2026-08-21）。

起 bringup_decision（物理 + 感知 + 定位 + 转译 + nav2 + moveit + 决策层 composition），
探针经 /decision/mission 下发两个演示任务，验证端到端：
  1. 底座相对移动：base_move [0.3,0,0] -> nav2 导航 -> outcome=0；
  2. 机械臂末端相对移动：arm_move [1,0.05,0,0.1,0,0,0] -> moveit 规划执行 -> outcome=0；
  3. 躯干瞄准：torso_aim [1.0,0.0,0.6]（map 系瞄准点）-> part=0 解算执行 -> outcome=0。
就绪检查：decision 容器 / plant 已初始化（非 AWAITING_FEEDBACK）/ move_group（/compute_ik）/
TF map->Link_Base（amcl/EKF 定位）。

WSL 注意事项（CLAUDE 28.x 同类）：
  - 残留 FastRTPS SHM 锁端口（fastrtps_port*.lock）-> spawner 连不上 controller_manager，
    运行前须 rm -f /dev/shm/fastrtps*（run_tests.sh 前由 stop_all.sh 或本测试清理）。
  - 重负载下分段导航慢：plan_client/BT 叶子导航超时已放宽 300s，目标距离取小。
  - 本测试 ~8-12 分钟，默认跳过（--tests decision 或 --all 显式运行）。
"""
import math
import os
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from action_msgs.msg import GoalStatus
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from ylr1d_decision.action import Mission
import moveit_msgs.srv

from . import common

PASS = 0
FAIL = 0


def check(name, cond, detail=""):
    global PASS, FAIL
    if cond:
        PASS += 1
        common.log("  [PASS] %s" % name)
    else:
        FAIL += 1
        common.log("  [FAIL] %s  %s" % (name, detail))


def run():
    """执行决策层真实全流程测试，返回 (ok, detail_lines, missing_layer)。"""
    lines = []
    launch = None
    exec_ = None
    global PASS, FAIL
    PASS = 0
    FAIL = 0
    try:
        # 残留 FastRTPS SHM 清理（spawner 连不上 controller_manager 的根因）
        try:
            for f in os.listdir("/dev/shm"):
                if f.startswith("fastrtps"):
                    os.remove(os.path.join("/dev/shm", f))
        except OSError:
            pass

        common.log("启动 bringup_decision（world:=nav_test.world, rviz:=false）...")
        launch = common.start_process_group(
            ["ros2", "launch", "ylr1d_bringup", "bringup_decision.launch.py",
             "world:=nav_test.world", "rviz:=false", "hmi:=false"])

        # 0) 等 decision_container 进程
        common.log("[0] 等待 decision_container ...")
        ready = False
        end = time.time() + 180
        while time.time() < end:
            rc, _, _ = common.run_cmd(["pgrep", "-f", "decision_container"], timeout=15)
            if rc == 0:
                ready = True
                break
            time.sleep(5)
        lines.append("%s decision_container 进程就绪" % ("PASS" if ready else "FAIL"))
        if not ready:
            return False, lines, "decision"

        # 1) rclpy 探针
        rclpy.init()
        exec_ = MultiThreadedExecutor(num_threads=8)
        node = Node("decision_t2_probe")
        exec_.add_node(node)
        client = ActionClient(node, Mission, "/decision/mission")

        def spin_until(fut, timeout):
            return exec_.spin_until_future_complete(fut, timeout)

        # 2) 等 mission 服务
        srv_ok = client.wait_for_server(timeout_sec=180)
        lines.append("%s /decision/mission 可用" % ("PASS" if srv_ok else "FAIL"))
        if not srv_ok:
            rclpy.shutdown()
            return False, lines, "decision"

        # 3) 等 plant 已初始化（非 AWAITING_FEEDBACK）
        common.log("[2] 等 plant_sim 已初始化 ...")
        plant_ok = False
        plant_state = {"data": "?"}
        node.create_subscription(String, "/health/plant_sim",
                                 lambda m: plant_state.__setitem__("data", m.data), 10)
        end = time.monotonic() + 180
        while time.monotonic() < end:
            exec_.spin_once(timeout_sec=0.5)
            d = plant_state["data"]
            if d.startswith("OK") or d.startswith("AWAITING_ACCEL"):
                plant_ok = True
                break
        lines.append("%s plant 已初始化" % ("PASS" if plant_ok else "FAIL"))

        # 4) 等 move_group（/compute_ik）
        common.log("[3] 等 move_group ...")
        ik = node.create_client(moveit_msgs.srv.GetPositionIK, "compute_ik")
        ik_ok = False
        end = time.monotonic() + 240
        while time.monotonic() < end:
            if ik.wait_for_service(0.5):
                ik_ok = True
                break
            exec_.spin_once(timeout_sec=0.2)
        lines.append("%s move_group 就绪" % ("PASS" if ik_ok else "FAIL"))

        # 5) 等 TF map->Link_Base（amcl/EKF 定位）
        common.log("[3.5] 等 TF map->Link_Base ...")
        tf_buffer = Buffer()
        TransformListener(tf_buffer, node)
        tf_ok = False
        end = time.monotonic() + 120
        while time.monotonic() < end:
            exec_.spin_once(timeout_sec=0.2)
            try:
                tf_buffer.lookup_transform("map", "Link_Base", rclpy.time.Time())
                tf_ok = True
                break
            except Exception:
                pass
        lines.append("%s TF map->Link_Base 可用（定位就绪）" % ("PASS" if tf_ok else "FAIL"))

        if not (ready and srv_ok and plant_ok and ik_ok and tf_ok):
            lines.append("FAIL 前置未就绪（decision=%s plant=%s move_group=%s tf=%s）" %
                         (ready, plant_ok, ik_ok, tf_ok))
            rclpy.shutdown()
            return False, lines, "decision"

        def send(task, args, timeout=360):
            g = Mission.Goal()
            g.task = task
            g.args = args
            fut = client.send_goal_async(g)
            spin_until(fut, timeout)
            gh = fut.result()
            if gh is None or not gh.accepted:
                return None, None, "rejected"
            rf = gh.get_result_async()
            spin_until(rf, timeout)
            res = rf.result()
            msg = res.result.message if res and res.result else ""
            return (res.status if res else None), \
                (res.result.outcome if res and res.result else None), msg

        # 6) 底座相对移动
        common.log("[4] 底座相对移动 base_move [0.3,0,0] ...")
        st, oc, msg = send("base_move", [0.3, 0.0, 0.0])
        base_ok = st == GoalStatus.STATUS_SUCCEEDED and oc == 0
        lines.append("%s 底座相对移动 -> nav2 导航 outcome=0: status=%s outcome=%s msg='%s'" %
                     ("PASS" if base_ok else "FAIL", st, oc, msg))

        # 7) 机械臂末端相对移动
        common.log("[5] 机械臂末端相对移动 arm_move [1,0.05,0,0.1,0,0,0] ...")
        st2, oc2, msg2 = send("arm_move", [1.0, 0.05, 0.0, 0.1, 0.0, 0.0, 0.0])
        arm_ok = st2 == GoalStatus.STATUS_SUCCEEDED and oc2 == 0
        lines.append("%s 机械臂末端相对移动 -> moveit 执行 outcome=0: status=%s outcome=%s msg='%s'" %
                     ("PASS" if arm_ok else "FAIL", st2, oc2, msg2))

        # 8) 躯干瞄准（map 系瞄准点 -> part=0 解算执行）
        common.log("[6] 躯干瞄准 torso_aim [1.0,0.0,0.6] ...")
        st3, oc3, msg3 = send("torso_aim", [1.0, 0.0, 0.6])
        torso_ok = st3 == GoalStatus.STATUS_SUCCEEDED and oc3 == 0
        lines.append("%s 躯干瞄准 -> moveit part=0 解算执行 outcome=0: status=%s outcome=%s msg='%s'" %
                     ("PASS" if torso_ok else "FAIL", st3, oc3, msg3))

        try:
            rclpy.shutdown()
        except Exception:
            pass

        ok = base_ok and arm_ok and torso_ok
        lines.append("%s 决策层真实全流程：底座 + 机械臂 + 躯干瞄准 端到端全通" %
                     ("PASS" if ok else "FAIL"))
        return ok, lines, None if ok else "decision"
    finally:
        if exec_ is not None:
            try:
                exec_.shutdown()
            except Exception:
                pass
        if launch is not None:
            common.log("终止 bringup_decision ...")
            common.kill_process_group(launch)