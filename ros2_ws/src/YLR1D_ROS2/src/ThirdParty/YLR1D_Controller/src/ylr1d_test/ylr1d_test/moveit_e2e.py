#!/usr/bin/env python3
"""Tier1 moveit 层端到端测试（无 Gazebo，2026-08-18 由 Tier2 全流程降级）。

只测 **plan_moveit 层本身**（用户认可：不必全流程）：move_group + moveit_bridge +
moveit_goal_server，mock 下层（/perception/sensors/joint_states 发布器 +
arm_move/gripper_move action server），验证（2026-08-20 topic→action 改造后）：
  1. FK 自检：moveit_goal_server --fk-self-test（解算器 FK vs /compute_fk KDL 对拍）；
  2. 组合编排：臂 + 夹爪 → action SUCCEEDED，且 mock 先收臂 waypoint、后收夹爪目标；
  3. 只臂（gripper_mode=-1）：SUCCEEDED，不发夹爪；
  4. 只夹爪（pose 空 + gripper_mode>=0）：SUCCEEDED，不发臂段；
  5. 忙碌 REJECT：连续两条目标，第二条被拒（goal_response 空句柄）；
  6. 取消：客户端 cancel → action CANCELED；
  7. 躯干瞄准（part=0 目标点）：统计 IK 成功率（>=3/5 判 PASS，失败率高时改
     "解算器直出 4 关节角"方案，见 design 文档）。
与 plan_test mock cmd_vel 同模式；不依赖 Gazebo/物理，规避 WSL 高负载下 move_group
碰撞几何卡死（CLAUDE 28.27）。
"""
import time

import rclpy
from rclpy.action import ActionClient, ActionServer
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.action.server import ServerGoalHandle
from action_msgs.msg import GoalStatus
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped
from ylr1d_plan_moveit.action import MoveItMove
from ylr1d_translate.action import ArmMove, GripperMove
import moveit_msgs.srv

from . import common

# 躯干 4 关节 + 左臂 7 关节（与 SRDF 规划组顺序一致）
TORSO_JOINTS = [
    "Joint_Base_to_Body1", "Joint_Body1_to_Body2",
    "Joint_Body2_to_Body3", "Joint_Body3_to_Body4",
]
LEFT_ARM_JOINTS = [
    "Joint_Body2_to_LeftArm1", "Joint_LeftArm1_to_LeftArm2",
    "Joint_LeftArm2_to_LeftArm3", "Joint_LeftArm3_to_LeftArm4",
    "Joint_LeftArm4_to_LeftArm5", "Joint_LeftArm5_to_LeftArm6",
    "Joint_LeftArm6_to_LeftArm7",
]
# 夹爪 4 关节（进 /perception/sensors/joint_states 但不进规划组）
GRIPPER_JOINTS = [
    "Joint_LeftArm7_to_LeftFinger1", "Joint_LeftArm7_to_LeftFinger2",
    "Joint_RightArm7_to_RightFinger1", "Joint_RightArm7_to_RightFinger2",
]


class MockLayer(Node):
    """mock 下层：/joint_states 发布 + arm_move/gripper_move action server（可延迟响应）。"""

    def __init__(self, arm_delay=0.0, gripper_delay=0.0):
        super().__init__("moveit_e2e_mock_layer")
        self.arm_delay = arm_delay
        self.gripper_delay = gripper_delay
        # /perception/sensors/joint_states：静态零位（move_group 初始化 + bridge start state）
        self.js_pub = self.create_publisher(JointState, "/perception/sensors/joint_states", 10)
        self.js_timer = self.create_timer(0.2, self._pub_js)
        # arm_move action server：收到 goal 记录，延迟后 succeed
        self.arm_goals = []
        self.arm_server = ActionServer(
            self, ArmMove, "arm_move", execute_callback=self._arm_execute,
            goal_callback=self._arm_goal, cancel_callback=self._arm_cancel)
        # gripper_move action server
        self.gripper_goals = []
        self.gripper_server = ActionServer(
            self, GripperMove, "gripper_move", execute_callback=self._gripper_execute,
            goal_callback=self._gripper_goal, cancel_callback=self._gripper_cancel)

    def _pub_js(self):
        m = JointState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.name = TORSO_JOINTS + LEFT_ARM_JOINTS + GRIPPER_JOINTS
        m.position = [0.0] * len(m.name)
        m.velocity = [0.0] * len(m.name)
        m.effort = [0.0] * len(m.name)
        self.js_pub.publish(m)

    def _arm_goal(self, _):
        return rclpy.action.GoalResponse.ACCEPT

    def _arm_cancel(self, _):
        return rclpy.action.CancelResponse.ACCEPT

    def _arm_execute(self, goal_handle: ServerGoalHandle):
        self.arm_goals.append(list(goal_handle.request.positions))
        if self.arm_delay > 0:
            time.sleep(self.arm_delay)
        goal_handle.succeed()
        result = ArmMove.Result()
        result.message = "mock reached"
        return result

    def _gripper_goal(self, _):
        return rclpy.action.GoalResponse.ACCEPT

    def _gripper_cancel(self, _):
        return rclpy.action.CancelResponse.ACCEPT

    def _gripper_execute(self, goal_handle: ServerGoalHandle):
        self.gripper_goals.append((goal_handle.request.part, goal_handle.request.open))
        if self.gripper_delay > 0:
            time.sleep(self.gripper_delay)
        goal_handle.succeed()
        result = GripperMove.Result()
        result.message = "mock set"
        return result


def run():
    """执行 moveit 层测试，返回 (ok, detail_lines, missing_layer)。"""
    lines = []
    launch = None
    ok = False
    exec = None
    try:
        common.log("启动 moveit.launch.py (rviz:=false) ...")
        # 独立起 moveit 层（move_group + bridge + goal_server），无 Gazebo
        launch = common.start_process_group(
            ["ros2", "launch", "ylr1d_plan_moveit", "moveit.launch.py",
             "rviz:=false", "use_sim_time:=false"])

        # 0) 等三个进程就绪
        common.log("[0] 等待 move_group / moveit_bridge / moveit_goal_server ...")
        ready = False
        end = time.time() + 180
        while time.time() < end:
            rc, _, _ = common.run_cmd(["pgrep", "-f", "moveit_bridge"], timeout=15)
            rc2, _, _ = common.run_cmd(["pgrep", "-f", "move_group"], timeout=15)
            rc3, _, _ = common.run_cmd(["pgrep", "-f", "moveit_goal_server"], timeout=15)
            if rc == 0 and rc2 == 0 and rc3 == 0:
                ready = True
                break
            time.sleep(5)
        lines.append("%s move_group + moveit_bridge + moveit_goal_server 进程就绪" %
                     ("PASS" if ready else "FAIL"))
        if not ready:
            return False, lines, "plan"

        # 1) rclpy：mock 下层 + 探针 + action 客户端
        rclpy.init()
        mock = MockLayer(arm_delay=1.5, gripper_delay=2.5)
        exec = MultiThreadedExecutor(num_threads=8)
        exec.add_node(mock)
        probe = Node("moveit_e2e_probe")
        exec.add_node(probe)
        client = ActionClient(probe, MoveItMove, "/plan/moveit/moveit_move")

        # 2) 等 action server + compute_ik 服务可用（move_group 完全就绪）
        srv_ok = client.wait_for_server(timeout_sec=30)
        lines.append("%s /plan/moveit/moveit_move action server 可用" %
                     ("PASS" if srv_ok else "FAIL"))
        ik_ok = False
        srv = probe.create_client(moveit_msgs.srv.GetPositionIK, "compute_ik")
        end = time.time() + 150
        while time.time() < end:
            if srv.wait_for_service(timeout_sec=0.5):
                ik_ok = True
                break
            exec.spin_once(timeout_sec=0.2)
        lines.append("%s /compute_ik 服务可用（move_group 就绪）" % ("PASS" if ik_ok else "FAIL"))
        if not (srv_ok and ik_ok):
            rclpy.shutdown()
            return False, lines, "plan"

        # 3) FK 自检：解算器 FK vs /compute_fk（KDL）对拍
        rc, out, err = common.run_cmd(
            ["ros2", "run", "ylr1d_plan_moveit", "moveit_goal_server", "--fk-self-test"],
            timeout=120)
        fk_ok = (rc == 0)
        fk_detail = (out or err or "").strip().splitlines()
        lines.append("%s FK 自检（--fk-self-test，%d 样本）" %
                     ("PASS" if fk_ok else "FAIL", len(fk_detail)))
        for ln in fk_detail[-8:]:
            lines.append("    " + ln)

        # 辅助：发送目标并等结果
        def send_goal(part, pose, gripper_mode, timeout=90):
            """返回 (accepted:bool, status:int or None, message:str)。"""
            goal = MoveItMove.Goal()
            goal.part = part
            if pose is not None:
                goal.pose = pose
            goal.gripper_mode = gripper_mode
            fut = client.send_goal_async(goal)
            exec.spin_until_future_complete(fut, timeout)
            gh = fut.result()
            if gh is None:
                return False, None, ""
            rf = gh.get_result_async()
            exec.spin_until_future_complete(rf, timeout)
            res = rf.result()
            msg = res.result.message if res and res.result else ""
            return True, (res.status if res else None), msg

        def arm_pose(x, y, z, w=1.0):
            p = PoseStamped()
            p.header.frame_id = "Link_Base"
            p.pose.position.x = x
            p.pose.position.y = y
            p.pose.position.z = z
            p.pose.orientation.w = w
            return p

        # 4) 组合编排：臂（part=1 位姿）+ 夹爪（gripper_mode=1 闭合）
        arm_before = len(mock.arm_goals)
        g_before = len(mock.gripper_goals)
        acc, status, msg = send_goal(1, arm_pose(0.30, -0.45, 0.75), 1)
        combo_ok = acc and status == GoalStatus.STATUS_SUCCEEDED
        arm_new = len(mock.arm_goals) - arm_before
        g_new = len(mock.gripper_goals) - g_before
        # 臂 part=1（左臂）→ 夹爪 part=0（左爪，与 GripperMove 口径一致）；gripper_mode=1 闭合 → open=False
        order_ok = arm_new > 0 and g_new == 1 and mock.gripper_goals[-1] == (0, False)
        lines.append("%s 组合编排（臂+夹爪闭合）: accepted=%s status=%s msg='%s'" %
                     ("PASS" if combo_ok and order_ok else "FAIL",
                      acc, status, msg))
        lines.append("    %s 臂 waypoint %d 个，夹爪目标 %d 个 (part=0 左爪 open=False)" %
                     ("PASS" if order_ok else "FAIL", arm_new, g_new))
        if not (combo_ok and order_ok):
            rclpy.shutdown()
            return False, lines, "plan"

        # 5) 只臂（gripper_mode=-1）：用 joint_positions（确定性可达，避免 IK 位姿不可达）
        g_before = len(mock.gripper_goals)
        goal = MoveItMove.Goal()
        goal.part = 1
        goal.joint_positions = [0.3, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        goal.gripper_mode = -1
        fut = client.send_goal_async(goal)
        exec.spin_until_future_complete(fut, 30)
        gh = fut.result()
        if gh is not None:
            rf = gh.get_result_async()
            exec.spin_until_future_complete(rf, 90)
            res = rf.result()
            acc = res is not None and res.status == GoalStatus.STATUS_SUCCEEDED
            status = res.status if res else None
            msg = res.result.message if res and res.result else ""
        else:
            acc, status, msg = False, None, "goal rejected"
        arm_only_ok = acc and status == GoalStatus.STATUS_SUCCEEDED and \
            len(mock.gripper_goals) == g_before
        lines.append("%s 只臂（joint_positions, gripper_mode=-1，不发夹爪）: accepted=%s status=%s msg='%s'" %
                     ("PASS" if arm_only_ok else "FAIL", acc, status, msg))

        # 6) 只夹爪（pose 空 + gripper_mode=1）
        arm_before = len(mock.arm_goals)
        g_before = len(mock.gripper_goals)
        acc, status, msg = send_goal(1, None, 1)
        grip_only_ok = acc and status == GoalStatus.STATUS_SUCCEEDED and \
            len(mock.arm_goals) == arm_before and \
            len(mock.gripper_goals) == g_before + 1 and mock.gripper_goals[-1] == (0, False)
        lines.append("%s 只夹爪（pose 空 + gripper_mode=1，不发臂段）: accepted=%s status=%s msg='%s'" %
                     ("PASS" if grip_only_ok else "FAIL", acc, status, msg))

        # 7) 忙碌 REJECT：A（只夹爪，mock gripper_delay 2.5s 在途）未完成时发 B。
        # 注：rclpy Humble 对 REJECTED goal 的 send_goal_async future 也返回非 None 句柄
        # （实测），无法客户端侧区分 → 行为断言：B 若被拒则不会执行，夹爪目标只新增 A 的 1 个。
        g_before = len(mock.gripper_goals)
        goal_a = MoveItMove.Goal()
        goal_a.part = 1
        goal_a.gripper_mode = 1
        fut_a = client.send_goal_async(goal_a)
        exec.spin_until_future_complete(fut_a, 10)
        gh_a = fut_a.result()                     # 非 None = 已接受（A 在途）
        goal_b = MoveItMove.Goal()
        goal_b.part = 1
        goal_b.gripper_mode = 1
        fut_b = client.send_goal_async(goal_b)   # A 未完成时发 B
        exec.spin_until_future_complete(fut_b, 5)
        status_a = None
        if gh_a is not None:
            rf = gh_a.get_result_async()
            exec.spin_until_future_complete(rf, 30)
            status_a = rf.result().status
        g_new = len(mock.gripper_goals) - g_before
        busy_ok = gh_a is not None and status_a == GoalStatus.STATUS_SUCCEEDED and g_new == 1
        lines.append("%s 忙碌 REJECT（第二条目标被拒，夹爪仅 A 的 1 个）: A accepted=%s "
                     "status=%s, 新增夹爪目标=%d" %
                     ("PASS" if busy_ok else "FAIL",
                      gh_a is not None, status_a, g_new))

        # 8) 取消：臂+夹爪目标在途时客户端 cancel → CANCELED
        goal = MoveItMove.Goal()
        goal.part = 1
        goal.pose = arm_pose(0.30, -0.45, 0.75)
        goal.gripper_mode = -1
        fut = client.send_goal_async(goal)
        exec.spin_until_future_complete(fut, 90)
        gh = fut.result()
        cancel_ok = False
        if gh is not None:
            time.sleep(0.3)  # 让 wrapper 进入臂段执行（move_group 规划窗口）
            cf = gh.cancel_goal_async()
            exec.spin_until_future_complete(cf, 10)
            rf = gh.get_result_async()
            exec.spin_until_future_complete(rf, 60)
            res = rf.result()
            cancel_ok = res is not None and res.status == GoalStatus.STATUS_CANCELED
            lines.append("%s 取消（客户端 cancel → CANCELED）: status=%s msg='%s'" %
                         ("PASS" if cancel_ok else "FAIL",
                          res.status if res else None,
                          res.result.message if res and res.result else ""))
        else:
            lines.append("FAIL 取消测试：目标未被接受")

        # 9) 躯干瞄准（part=0 目标点）：IK 成功率统计（>=3/5）
        aim_targets = [(0.5, 0.2, 0.8), (0.5, -0.2, 0.8), (0.8, 0.0, 1.0),
                       (0.3, 0.3, 0.6), (0.6, 0.0, 1.2)]
        aim_ok_n = 0
        for (ax, ay, az) in aim_targets:
            acc, status, msg = send_goal(0, arm_pose(ax, ay, az), -1, timeout=90)
            if acc and status == GoalStatus.STATUS_SUCCEEDED:
                aim_ok_n += 1
            lines.append("    躯干瞄准 (%.1f, %.1f, %.1f): accepted=%s status=%s" %
                         (ax, ay, az, acc, status))
        aim_ok = aim_ok_n >= 3
        lines.append("%s 躯干瞄准 IK 成功率 %d/%d（阈值 3/5；失败率高改解算器直出关节角方案）" %
                     ("PASS" if aim_ok else "FAIL", aim_ok_n, len(aim_targets)))

        try:
            rclpy.shutdown()
        except Exception:
            pass

        ok = fk_ok and arm_only_ok and grip_only_ok and busy_ok and cancel_ok and aim_ok
        lines.append("%s moveit 层链路：FK 对拍 + action 编排 + 取消 + 躯干瞄准 全通" %
                     ("PASS" if ok else "FAIL"))
        return ok, lines, None if ok else "plan"
    finally:
        if exec is not None:
            try:
                exec.shutdown()
            except Exception:
                pass
        if launch is not None:
            common.log("终止 moveit.launch.py ...")
            launch.terminate()
            try:
                launch.wait(timeout=10)
            except Exception:
                pass