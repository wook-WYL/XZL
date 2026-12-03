"""机器人状态节点：发布 /robot/status，并提供 /robot/set_mode 服务。

职责（第一阶段刻意保持最小）：
    1. 周期性发布整机状态；
    2. 接受工作模式切换请求，并立即反映到后续状态消息中；
    3. 所有关键动作打日志，便于无桌面环境下用 `docker compose logs` 排查。

后续扩展方向（不在第一阶段实现）：
    * 从 /sys/class/thermal 读取真实 CPU 温度；
    * 从 BMS/底盘 SDK 读取真实电压与电流；
    * 急停状态与硬件急停回路联动。
"""

import random

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Header

from robot_interfaces.msg import RobotStatus
from robot_interfaces.srv import SetWorkMode

from .battery_model import percent_to_voltage, step_percent

# 模式常量与接口定义保持一致
MODE_IDLE = RobotStatus.MODE_IDLE
MODE_PATROL = RobotStatus.MODE_PATROL
MODE_CHARGING = RobotStatus.MODE_CHARGING
MODE_ESTOP = RobotStatus.MODE_ESTOP
MODE_MANUAL = RobotStatus.MODE_MANUAL

MODE_NAMES = {
    MODE_IDLE: "IDLE",
    MODE_PATROL: "PATROL",
    MODE_CHARGING: "CHARGING",
    MODE_ESTOP: "ESTOP",
    MODE_MANUAL: "MANUAL",
}

VALID_MODES = tuple(MODE_NAMES.keys())


class RobotStatusNode(Node):
    """状态发布 + 模式服务节点。"""

    def __init__(self):
        super().__init__("robot_status")

        # ---- 参数（可在 config/robot.yaml 中覆盖，也可命令行 -p 覆盖）----
        self.declare_parameter("publish_rate", 2.0)
        self.declare_parameter("initial_battery_percent", 87.0)
        self.declare_parameter("initial_mode", int(MODE_IDLE))
        self.declare_parameter("initial_temperature", 41.5)
        self.declare_parameter("drain_percent_per_hour", 1.5)
        self.declare_parameter("charge_percent_per_hour", 12.0)
        self.declare_parameter("battery_sag", 0.8)

        rate = float(self.get_parameter("publish_rate").value)
        if rate <= 0.0:
            self.get_logger().warn(f"publish_rate={rate} 非法，回退为 2.0 Hz")
            rate = 2.0

        self._drain_rate = float(self.get_parameter("drain_percent_per_hour").value)
        self._charge_rate = float(self.get_parameter("charge_percent_per_hour").value)
        self._sag = float(self.get_parameter("battery_sag").value)
        self._percent = float(self.get_parameter("initial_battery_percent").value)
        self._temperature = float(self.get_parameter("initial_temperature").value)
        self._mode = int(self.get_parameter("initial_mode").value)
        self._estop = False

        if self._mode not in VALID_MODES:
            self.get_logger().warn(f"initial_mode={self._mode} 非法，回退为 IDLE")
            self._mode = MODE_IDLE

        self._last_tick_ns = self.get_clock().now().nanoseconds

        # ---- 通信接口 ----
        self._publisher = self.create_publisher(RobotStatus, "/robot/status", 10)
        self._service = self.create_service(
            SetWorkMode, "/robot/set_mode", self._handle_set_mode
        )
        self._timer = self.create_timer(1.0 / rate, self._tick)

        self.get_logger().info(
            f"robot_status 已启动：频率 {rate:.1f}Hz，初始模式 {MODE_NAMES[self._mode]}，"
            f"电量 {self._percent:.1f}%"
        )

    # ------------------------------------------------------------------ 定时发布
    def _tick(self):
        now_ns = self.get_clock().now().nanoseconds
        dt = (now_ns - self._last_tick_ns) / 1e9
        self._last_tick_ns = now_ns
        if dt <= 0.0:
            dt = 0.0

        # 电量推进：充电回涨、急停/空闲按小电流消耗
        if self._mode == MODE_CHARGING:
            self._percent = step_percent(self._percent, dt, -self._charge_rate)
        elif self._mode == MODE_ESTOP:
            self._percent = step_percent(self._percent, dt, 0.2)
        else:
            self._percent = step_percent(self._percent, dt, self._drain_rate)

        # 温度：围绕基准随机小步游走，模拟真实板卡波动（±0.05℃/tick）
        self._temperature += random.uniform(-0.05, 0.05)
        self._temperature = max(30.0, min(75.0, self._temperature))

        msg = RobotStatus()
        msg.header = Header()
        msg.header.stamp = self.get_clock().now().to_msg()
        # frame_id 用于标识状态所属坐标系；状态类消息没有物理坐标系，留空即可
        msg.header.frame_id = ""
        msg.mode = self._mode
        msg.battery_voltage = float(percent_to_voltage(self._percent, self._sag))
        msg.battery_percent = float(self._percent)
        msg.cpu_temperature = float(self._temperature)
        msg.emergency_stop = self._estop
        msg.detail = "" if self._mode != MODE_ESTOP else "软件急停标志置位（非硬件回路）"
        self._publisher.publish(msg)

    # ------------------------------------------------------------------ 服务处理
    def _handle_set_mode(self, request, response):
        target = int(request.mode)
        reason = request.reason or "(未提供原因)"

        if target not in VALID_MODES:
            response.success = False
            response.message = f"非法模式 {target}，合法取值 {VALID_MODES}"
            response.current_mode = self._mode
            self.get_logger().warn(response.message)
            return response

        # 急停状态下只允许保持/解除急停，防止误操作驱动底盘
        if self._estop and target != MODE_ESTOP:
            response.success = False
            response.message = "急停未解除，拒绝切换到其它模式"
            response.current_mode = self._mode
            self.get_logger().warn(response.message)
            return response

        previous = self._mode
        self._mode = target
        self._estop = target == MODE_ESTOP
        response.success = True
        response.message = f"{MODE_NAMES[previous]} -> {MODE_NAMES[target]}（原因：{reason}）"
        response.current_mode = self._mode
        self.get_logger().info(f"工作模式切换：{response.message}")
        return response


def main(args=None):
    rclpy.init(args=args)
    node = RobotStatusNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        # 容器 stop / Ctrl-C 的正常退出路径，不要打印异常堆栈
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
