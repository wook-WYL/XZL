#!/usr/bin/env python3
"""Tier1 决策层端到端测试（无 Gazebo，mock 规划层，2026-08-21）。

起 decision.launch.py（composition 一容器：mission_server + decision + plan_client），
mock 规划层（/navigate_to_pose + /plan/moveit/moveit_move action server + 静态 TF），
探针经 /decision/mission 下发两个演示任务，验证中层"融合信息（TF 当前位姿 + 增量 -> 绝对目标）"：
  1. 底座相对移动：TF cur=(1.0,0.5,0) + [0.5,0,0.3] -> /navigate_to_pose 收到 (1.5,0.5,yaw=0.3)；
  2. 机械臂末端相对移动：TF ee=(0.3,0.2,0.9) + [1,0.1,0,0.1,0,0,0.5]
     -> /plan/moveit/moveit_move 收到 (0.4,0.2,1.0) 姿态 yaw=0.5（Δrpy 四元数合成）；
  3. 躯干瞄准：aim (2.0,1.5,0.8)（map 系）经 TF map->Link_Base=(1.0,0.5,0)
     -> /plan/moveit/moveit_move 收到 part=0 + (1.0,1.0,0.8)（Link_Base 系）；
  4. Mission 取消传播：在途取消 -> outcome=2，plan 层收到取消请求。
与 moveit_e2e 同模式（mock 下层，规避 WSL 高负载）；不依赖 Gazebo/物理。
"""
import math
import time

import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster

from nav2_msgs.action import NavigateToPose
from ylr1d_plan_moveit.action import MoveItMove
from ylr1d_decision.action import Mission

from . import common


class MockPlanLayer(Node):
    """mock 规划层：两个 action server + 静态 TF（决策层"融合信息"的数据源）。"""

    def __init__(self):
        super().__init__("decision_e2e_mock")
        self.nav_goals = []
        self.moveit_goals = []
        self.nav_cancel_req = 0
        self._nav = ActionServer(self, NavigateToPose, "/navigate_to_pose",
                                 execute_callback=self._nav_execute,
                                 goal_callback=self._nav_goal,
                                 cancel_callback=self._nav_cancel)
        self._mit = ActionServer(self, MoveItMove, "/plan/moveit/moveit_move",
                                 execute_callback=self._mit_execute,
                                 goal_callback=self._mit_goal,
                                 cancel_callback=self._mit_cancel)
        # 静态 TF：map->Link_Base=(1.0,0.5,0)；Link_Base->Link_LeftArm7=(0.3,0.2,0.9)
        self.tfb = StaticTransformBroadcaster(self)
        t1 = TransformStamped()
        t1.header.stamp = self.get_clock().now().to_msg()
        t1.header.frame_id = "map"
        t1.child_frame_id = "Link_Base"
        t1.transform.translation.x = 1.0
        t1.transform.translation.y = 0.5
        t1.transform.rotation.w = 1.0
        t2 = TransformStamped()
        t2.header.stamp = self.get_clock().now().to_msg()
        t2.header.frame_id = "Link_Base"
        t2.child_frame_id = "Link_LeftArm7"
        t2.transform.translation.x = 0.3
        t2.transform.translation.y = 0.2
        t2.transform.translation.z = 0.9
        t2.transform.rotation.w = 1.0
        self.tfb.sendTransform([t1, t2])

    def _nav_goal(self, _):
        return GoalResponse.ACCEPT

    def _nav_cancel(self, _):
        self.nav_cancel_req += 1
        return CancelResponse.ACCEPT

    def _nav_execute(self, gh):
        g = gh.request
        self.nav_goals.append((g.pose.header.frame_id, g.pose.pose.position.x,
                               g.pose.pose.position.y, g.pose.pose.orientation.z,
                               g.pose.pose.orientation.w))
        if g.pose.pose.position.x > 9.0:
            time.sleep(4.0)  # 供取消用例
        if gh.is_cancel_requested:
            gh.canceled()
            return NavigateToPose.Result()
        gh.succeed()
        return NavigateToPose.Result()

    def _mit_goal(self, _):
        return GoalResponse.ACCEPT

    def _mit_cancel(self, _):
        return CancelResponse.ACCEPT

    def _mit_execute(self, gh):
        g = gh.request
        self.moveit_goals.append((g.part, g.pose.header.frame_id,
                                  g.pose.pose.position.x, g.pose.pose.position.y,
                                  g.pose.pose.position.z, g.pose.pose.orientation.z,
                                  g.pose.pose.orientation.w, g.gripper_mode))
        time.sleep(0.3)
        if gh.is_cancel_requested:
            gh.canceled()
            return MoveItMove.Result()
        gh.succeed()
        return MoveItMove.Result()


def run():
    """执行决策层 mock 端到端测试，返回 (ok, detail_lines, missing_layer)。"""
    lines = []
    launch = None
    exec_ = None
    try:
        common.log("启动 decision.launch.py（composition 一容器 3 节点）...")
        launch = common.start_process_group(
            ["ros2", "launch", "ylr1d_decision", "decision.launch.py"])

        # 0) 等容器进程
        common.log("[0] 等待 decision_container ...")
        ready = False
        end = time.time() + 120
        while time.time() < end:
            rc, _, _ = common.run_cmd(["pgrep", "-f", "decision_container"], timeout=15)
            if rc == 0:
                ready = True
                break
            time.sleep(5)
        lines.append("%s decision_container 进程就绪" % ("PASS" if ready else "FAIL"))
        if not ready:
            return False, lines, "decision"

        # 1) rclpy：mock 规划层 + 探针
        rclpy.init()
        mock = MockPlanLayer()
        exec_ = MultiThreadedExecutor(num_threads=8)
        exec_.add_node(mock)
        probe = Node("decision_e2e_probe")
        exec_.add_node(probe)
        client = ActionClient(probe, Mission, "/decision/mission")

        # 2) 等 mission 服务 + TF 传播
        srv_ok = client.wait_for_server(timeout_sec=30)
        lines.append("%s /decision/mission 可用（3 节点已装载）" % ("PASS" if srv_ok else "FAIL"))
        if not srv_ok:
            rclpy.shutdown()
            return False, lines, "decision"
        time.sleep(2.0)  # 静态 TF 传播

        def send_mission(task, args, timeout=30):
            g = Mission.Goal()
            g.task = task
            g.args = args
            fut = client.send_goal_async(g)
            exec_.spin_until_future_complete(fut, timeout)
            gh = fut.result()
            if gh is None or not gh.accepted:
                return False, None, ""
            rf = gh.get_result_async()
            exec_.spin_until_future_complete(rf, timeout)
            res = rf.result()
            msg = res.result.message if res and res.result else ""
            return True, (res.status if res else None), msg

        # 3) 底座相对移动
        common.log("[3] 底座相对移动 ...")
        acc, status, msg = send_mission("base_move", [0.5, 0.0, 0.3])
        nav_ok = acc and status == GoalStatus.STATUS_SUCCEEDED and len(mock.nav_goals) == 1
        detail = "accepted=%s status=%s msg='%s'" % (acc, status, msg)
        if mock.nav_goals:
            frame, x, y, qz, qw = mock.nav_goals[-1]
            yaw = 2.0 * math.atan2(qz, qw)
            nav_ok = nav_ok and frame == "map" and abs(x - 1.5) < 1e-3 and \
                abs(y - 0.5) < 1e-3 and abs(yaw - 0.3) < 1e-3
            detail += " | mock 收到 (%s, %.3f, %.3f, yaw=%.3f)" % (frame, x, y, yaw)
        lines.append("%s 底座相对移动 -> /navigate_to_pose 绝对 (1.5,0.5,yaw=0.3): %s" %
                     ("PASS" if nav_ok else "FAIL", detail))

        # 4) 机械臂末端相对移动
        common.log("[4] 机械臂末端相对移动 ...")
        acc2, status2, msg2 = send_mission("arm_move", [1.0, 0.1, 0.0, 0.1, 0.0, 0.0, 0.5])
        mit_ok = acc2 and status2 == GoalStatus.STATUS_SUCCEEDED and \
            len(mock.moveit_goals) == 1
        detail2 = "accepted=%s status=%s msg='%s'" % (acc2, status2, msg2)
        if mock.moveit_goals:
            part, frame, x, y, z, qz, qw, gm = mock.moveit_goals[-1]
            yaw = 2.0 * math.atan2(qz, qw)
            mit_ok = mit_ok and part == 1 and frame == "Link_Base" and \
                abs(x - 0.4) < 1e-3 and abs(y - 0.2) < 1e-3 and abs(z - 1.0) < 1e-3 and \
                abs(yaw - 0.5) < 1e-3 and gm == -1
            detail2 += " | mock 收到 (part=%d, %.3f,%.3f,%.3f, yaw=%.3f, gm=%d)" % \
                (part, x, y, z, yaw, gm)
        lines.append("%s 机械臂末端相对移动 -> moveit_move 绝对 (0.4,0.2,1.0) yaw=0.5: %s" %
                     ("PASS" if mit_ok else "FAIL", detail2))

        # 4.5) 躯干瞄准（map 系瞄准点 -> TF 转 Link_Base -> part=0 目标）
        common.log("[4.5] 躯干瞄准 ...")
        acc_t, status_t, msg_t = send_mission("torso_aim", [2.0, 1.5, 0.8])
        torso_ok = acc_t and status_t == GoalStatus.STATUS_SUCCEEDED and \
            len(mock.moveit_goals) == 2
        detail_t = "accepted=%s status=%s msg='%s'" % (acc_t, status_t, msg_t)
        if len(mock.moveit_goals) == 2:
            part, frame, x, y, z, qz, qw, gm = mock.moveit_goals[-1]
            # TF map->Link_Base=(1.0,0.5,0)（无旋转）：aim(2.0,1.5,0.8) -> base(1.0,1.0,0.8)
            torso_ok = torso_ok and part == 0 and frame == "Link_Base" and \
                abs(x - 1.0) < 1e-3 and abs(y - 1.0) < 1e-3 and abs(z - 0.8) < 1e-3 and \
                abs(qz) < 1e-3 and abs(qw - 1.0) < 1e-3 and gm == -1
            detail_t += " | mock 收到 (part=%d, %.3f,%.3f,%.3f, gm=%d)" % (part, x, y, z, gm)
        lines.append("%s 躯干瞄准 -> moveit_move part=0 (1.0,1.0,0.8): %s" %
                     ("PASS" if torso_ok else "FAIL", detail_t))

        # 5) Mission 取消传播
        common.log("[5] Mission 取消传播 ...")
        g3 = Mission.Goal()
        g3.task = "base_move"
        g3.args = [9.0, 0.0, 0.0]  # mock 长执行（x>9）
        fut3 = client.send_goal_async(g3)
        exec_.spin_until_future_complete(fut3, 15)
        gh3 = fut3.result()
        time.sleep(1.0)
        cf = gh3.cancel_goal_async()
        exec_.spin_until_future_complete(cf, 10)
        cancel_acc = cf.done() and len(cf.result().goals_canceling) > 0
        rf3 = gh3.get_result_async()
        exec_.spin_until_future_complete(rf3, 15)
        res3 = rf3.result()
        cancel_ok = cancel_acc and res3 is not None and \
            res3.status == GoalStatus.STATUS_CANCELED and res3.result.outcome == 2 and \
            mock.nav_cancel_req >= 1
        lines.append("%s Mission 取消传播（outcome=2 + plan 层收到取消）: cancel=%s status=%s "
                     "outcome=%s nav_cancel_req=%d" %
                     ("PASS" if cancel_ok else "FAIL", cancel_acc,
                      res3.status if res3 else None,
                      res3.result.outcome if res3 and res3.result else None,
                      mock.nav_cancel_req))

        try:
            rclpy.shutdown()
        except Exception:
            pass

        ok = nav_ok and mit_ok and torso_ok and cancel_ok
        lines.append("%s 决策层链路：底座/机械臂相对移动 + 躯干瞄准 + 取消传播 全通" %
                     ("PASS" if ok else "FAIL"))
        return ok, lines, None if ok else "decision"
    finally:
        if exec_ is not None:
            try:
                exec_.shutdown()
            except Exception:
                pass
        if launch is not None:
            common.log("终止 decision.launch.py ...")
            common.kill_process_group(launch)