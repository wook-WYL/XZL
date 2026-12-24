#!/usr/bin/env python3
"""按钮 pressed 判定节点（阶段2）。

订阅 /elevator/joint_states（面板模型 joint_state_publisher 插件发布），
对每个按钮关节位移做阈值+持续判定，发布
/elevator/button_<name>/pressed（std_msgs/Bool，状态变化与 2Hz 心跳）。
真机侧以视觉指示灯确认替换本节点，话题接口保持不变。
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from panel_layout import BUTTON_NAMES  # noqa: E402
from pressed_logic import PressedDetector  # noqa: E402

import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from std_msgs.msg import Bool  # noqa: E402


class ButtonMonitor(Node):
    def __init__(self):
        super().__init__("elevator_button_monitor")
        self.detectors = {n: PressedDetector() for n in BUTTON_NAMES}
        self.pubs = {
            n: self.create_publisher(Bool, f"/elevator/button_{n}/pressed", 10)
            for n in BUTTON_NAMES
        }
        self.last = {n: False for n in BUTTON_NAMES}
        self.create_subscription(
            JointState, "/elevator/joint_states", self.on_joint_states, 10)
        self.create_timer(0.5, self.heartbeat)

    def on_joint_states(self, msg: JointState):
        now = self.get_clock().now().nanoseconds / 1e9
        pos = dict(zip(msg.name, msg.position))
        for name in BUTTON_NAMES:
            disp = pos.get(f"joint_button_{name}")
            if disp is None:
                continue
            state = self.detectors[name].update(disp, now)
            if state != self.last[name]:
                self.last[name] = state
                self.pubs[name].publish(Bool(data=state))
                self.get_logger().info(f"button_{name} pressed={state}")

    def heartbeat(self):
        for name in BUTTON_NAMES:
            self.pubs[name].publish(Bool(data=self.last[name]))


def main():
    rclpy.init()
    node = ButtonMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
