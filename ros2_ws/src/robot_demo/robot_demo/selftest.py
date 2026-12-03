"""在线自检节点：无人值守验证 ROS 2 通信链路。

为什么需要它：
    树莓派部署端没有桌面环境，也不能依赖 RViz2 肉眼看话题；
    每次部署后需要一个"能用退出码判定"的验收动作，供 deploy.sh / smoke-test.sh 调用。

检查项：
    1. /robot/status 能收到至少 N 条消息（默认 3 条）；
    2. 字段取值合法（模式合法、电量 0~100、电压在 13S 锂电范围内）；
    3. 实际频率与发布节点声明频率偏差在允许范围内（默认 ±50%）；
    4. /robot/set_mode 服务可调用，且切换为 PATROL 后状态消息确实反映新模式；
    5. 自检结束后把模式恢复为 IDLE，避免影响现场状态。

退出码：0 = 全部通过；1 = 任一检查失败。
"""

import sys
import time

import rclpy
from rclpy.node import Node

from robot_interfaces.msg import RobotStatus
from robot_interfaces.srv import SetWorkMode

EXIT_OK = 0
EXIT_FAIL = 1

VALID_MODES = (
    RobotStatus.MODE_IDLE,
    RobotStatus.MODE_PATROL,
    RobotStatus.MODE_CHARGING,
    RobotStatus.MODE_ESTOP,
    RobotStatus.MODE_MANUAL,
)

MODE_NAMES = {
    RobotStatus.MODE_IDLE: "IDLE",
    RobotStatus.MODE_PATROL: "PATROL",
    RobotStatus.MODE_CHARGING: "CHARGING",
    RobotStatus.MODE_ESTOP: "ESTOP",
    RobotStatus.MODE_MANUAL: "MANUAL",
}

# 13S 锂电的物理范围，用于判定字段是否明显异常
MIN_VOLTAGE = 39.0
MAX_VOLTAGE = 54.6


class SelfTest(Node):
    """自检节点：同步流程，便于用退出码判定。"""

    def __init__(self):
        super().__init__("robot_selftest")

        self.declare_parameter("timeout", 20.0)
        self.declare_parameter("min_messages", 3)
        self.declare_parameter("expected_hz", 2.0)
        self.declare_parameter("hz_tolerance", 0.5)
        self.declare_parameter("mode_switch_check", True)

        self._timeout = float(self.get_parameter("timeout").value)
        self._min_messages = int(self.get_parameter("min_messages").value)
        self._expected_hz = float(self.get_parameter("expected_hz").value)
        self._hz_tolerance = float(self.get_parameter("hz_tolerance").value)
        self._mode_switch_check = bool(self.get_parameter("mode_switch_check").value)

        self._messages = []
        self._subscription = self.create_subscription(
            RobotStatus, "/robot/status", self._on_status, 50
        )
        self._client = self.create_client(SetWorkMode, "/robot/set_mode")

    # ------------------------------------------------------------------ 工具函数
    def _on_status(self, msg: RobotStatus):
        self._messages.append(msg)

    def _spin_until(self, predicate, timeout):
        """在超时前不断自旋，直到 predicate() 为真。"""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if predicate():
                return True
        return False

    def _call_set_mode(self, mode, reason):
        """同步调用 set_mode 服务，返回响应对象或 None。"""
        if not self._client.wait_for_service(timeout_sec=5.0):
            return None
        request = SetWorkMode.Request()
        request.mode = mode
        request.reason = reason
        future = self._client.call_async(request)
        deadline = time.monotonic() + 5.0
        while not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        return future.result() if future.done() else None

    # ------------------------------------------------------------------ 检查项
    def check_messages(self):
        """检查 1+2：消息数量与字段合法性。"""
        got = self._spin_until(lambda: len(self._messages) >= self._min_messages, self._timeout)
        if not got:
            print(
                f"[失败] {self._timeout:.0f}s 内仅收到 {len(self._messages)} 条状态消息，"
                f"少于要求的 {self._min_messages} 条（/robot/status 发布节点未运行？）"
            )
            return False

        print(f"[通过] 收到 {len(self._messages)} 条状态消息")
        sample = self._messages[-1]
        problems = []
        if sample.mode not in VALID_MODES:
            problems.append(f"模式取值非法：{sample.mode}")
        if not 0.0 <= sample.battery_percent <= 100.0:
            problems.append(f"电量越界：{sample.battery_percent}")
        if not MIN_VOLTAGE <= sample.battery_voltage <= MAX_VOLTAGE:
            problems.append(f"电压越界：{sample.battery_voltage}")
        if sample.header.stamp.sec == 0 and sample.header.stamp.nanosec == 0:
            problems.append("header.stamp 未填充")

        if problems:
            print("[失败] 状态字段异常：" + "；".join(problems))
            return False

        print(
            "[通过] 状态字段合法："
            f"模式={MODE_NAMES.get(sample.mode)} "
            f"电量={sample.battery_percent:.1f}% "
            f"电压={sample.battery_voltage:.2f}V "
            f"温度={sample.cpu_temperature:.1f}℃"
        )
        return True

    def check_rate(self):
        """检查 3：消息频率是否与声明一致。"""
        if len(self._messages) < 2:
            print("[失败] 消息不足 2 条，无法评估频率")
            return False
        stamps = [m.header.stamp for m in self._messages]
        span_ns = (stamps[-1].sec - stamps[0].sec) * 1_000_000_000 + (
            stamps[-1].nanosec - stamps[0].nanosec
        )
        if span_ns <= 0:
            print("[失败] 消息时间戳未递增，时钟或发布逻辑异常")
            return False
        hz = (len(self._messages) - 1) / (span_ns / 1e9)
        low = self._expected_hz * (1.0 - self._hz_tolerance)
        high = self._expected_hz * (1.0 + self._hz_tolerance)
        if not low <= hz <= high:
            print(f"[失败] 实测频率 {hz:.2f}Hz 超出允许区间 [{low:.2f}, {high:.2f}]Hz")
            return False
        print(f"[通过] 实测频率 {hz:.2f}Hz（期望 {self._expected_hz:.2f}Hz）")
        return True

    def check_service(self):
        """检查 4：服务可调用且状态消息跟随变化。"""
        if not self._mode_switch_check:
            print("[跳过] 已禁用模式切换检查")
            return True

        response = self._call_set_mode(RobotStatus.MODE_PATROL, "selftest 自检")
        if response is None:
            print("[失败] /robot/set_mode 服务不可用（服务端未启动或 DDS 发现失败）")
            return False
        if not response.success:
            print(f"[失败] 切换 PATROL 被拒绝：{response.message}")
            return False
        print(f"[通过] 服务调用成功：{response.message}")

        # 等待后续状态消息反映新模式
        baseline = len(self._messages)

        def mode_seen():
            return any(m.mode == RobotStatus.MODE_PATROL for m in self._messages[baseline:])

        if not self._spin_until(mode_seen, 5.0):
            print("[失败] 切换后 5s 内未收到 PATROL 状态消息（状态节点未跟随服务变化）")
            return False
        print("[通过] 状态消息已跟随服务切换为 PATROL")

        # 恢复现场状态
        restore = self._call_set_mode(RobotStatus.MODE_IDLE, "selftest 结束恢复")
        if restore is None or not restore.success:
            print("[警告] 恢复 IDLE 失败，请人工确认机器人当前模式")
        else:
            print(f"[通过] 已恢复现场状态：{restore.message}")
        return True

    def run(self):
        print("=" * 62)
        print("ROS 2 链路自检开始（话题 /robot/status + 服务 /robot/set_mode）")
        print(f"节点名={self.get_name()} 域ID={self._get_domain_id()} 超时={self._timeout:.0f}s")
        print("=" * 62)

        results = [self.check_messages(), self.check_rate(), self.check_service()]
        passed = all(results)

        print("=" * 62)
        if passed:
            print("自检结果：全部通过 ✅")
        else:
            print("自检结果：存在失败项 ❌")
        print("=" * 62)
        return EXIT_OK if passed else EXIT_FAIL

    def _get_domain_id(self):
        try:
            from rclpy.utilities import get_rmw_implementation_identifier  # noqa: F401

            import os

            return os.environ.get("ROS_DOMAIN_ID", "0")
        except Exception:  # pragma: no cover - 仅用于打印
            return "unknown"


def main(args=None):
    rclpy.init(args=args)
    node = SelfTest()
    exit_code = EXIT_FAIL
    try:
        exit_code = node.run()
    except Exception as exc:  # noqa: BLE001 - 自检必须给出确定的退出码
        print(f"[失败] 自检过程异常：{exc}")
        exit_code = EXIT_FAIL
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(exit_code)
