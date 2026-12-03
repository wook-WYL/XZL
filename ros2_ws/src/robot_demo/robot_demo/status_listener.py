"""状态监听节点：订阅 /robot/status，周期性打印摘要。

用途：
    * 开发阶段确认话题链路是否打通；
    * 树莓派无桌面环境下，用 `docker compose logs -f runtime` 直接观察系统状态；
    * 消息中断时给出告警（便于发现节点崩溃）。

注意：本节点只读，不下发任何控制指令，可安全常驻。
"""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from robot_interfaces.msg import RobotStatus

MODE_NAMES = {
    RobotStatus.MODE_IDLE: "IDLE",
    RobotStatus.MODE_PATROL: "PATROL",
    RobotStatus.MODE_CHARGING: "CHARGING",
    RobotStatus.MODE_ESTOP: "ESTOP",
    RobotStatus.MODE_MANUAL: "MANUAL",
}


class StatusListener(Node):
    """订阅状态话题并定时汇总输出。"""

    def __init__(self):
        super().__init__("status_listener")

        self.declare_parameter("topic", "/robot/status")
        self.declare_parameter("report_period", 5.0)
        self.declare_parameter("stale_timeout", 15.0)

        topic = str(self.get_parameter("topic").value)
        self._report_period = float(self.get_parameter("report_period").value)
        self._stale_timeout = float(self.get_parameter("stale_timeout").value)

        self._count = 0
        self._last_msg = None
        self._last_rx_ns = None
        self._first_rx_ns = None
        self._warned_stale = False

        self._subscription = self.create_subscription(
            RobotStatus, topic, self._on_status, 10
        )
        self._timer = self.create_timer(self._report_period, self._report)
        self.get_logger().info(
            f"status_listener 已启动：订阅 {topic}，每 {self._report_period:.1f}s 汇总一次"
        )

    def _on_status(self, msg: RobotStatus):
        now_ns = self.get_clock().now().nanoseconds
        if self._first_rx_ns is None:
            self._first_rx_ns = now_ns
        self._count += 1
        self._last_msg = msg
        self._last_rx_ns = now_ns
        self._warned_stale = False

    def _report(self):
        if self._last_msg is None:
            self.get_logger().warn("尚未收到任何状态消息（检查发布节点是否在工作）")
            return

        now_ns = self.get_clock().now().nanoseconds
        age = (now_ns - self._last_rx_ns) / 1e9
        if age > self._stale_timeout:
            if not self._warned_stale:
                self.get_logger().error(
                    f"状态消息已中断 {age:.1f}s（超过阈值 {self._stale_timeout:.1f}s）"
                )
                self._warned_stale = True
            return

        duration = max((now_ns - self._first_rx_ns) / 1e9, 1e-6)
        hz = self._count / duration
        msg = self._last_msg
        mode = MODE_NAMES.get(msg.mode, f"UNKNOWN({msg.mode})")
        self.get_logger().info(
            f"[状态] 模式={mode} 电量={msg.battery_percent:.1f}% "
            f"电压={msg.battery_voltage:.2f}V 温度={msg.cpu_temperature:.1f}℃ "
            f"急停={msg.emergency_stop} 累计={self._count} 平均={hz:.2f}Hz"
        )


def main(args=None):
    rclpy.init(args=args)
    node = StatusListener()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
