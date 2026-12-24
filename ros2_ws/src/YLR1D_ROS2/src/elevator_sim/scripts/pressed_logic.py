"""按钮 pressed 判定纯逻辑（无 ROS 依赖，可单元测试）。

规则：位移 > PRESS_THRESHOLD 持续 PRESS_HOLD_SEC 秒 -> pressed=True；
位移 < RELEASE_THRESHOLD -> pressed=False（迟滞防抖）。
"""

from panel_layout import PRESS_HOLD_SEC, PRESS_THRESHOLD, RELEASE_THRESHOLD


class PressedDetector:
    def __init__(self, threshold=PRESS_THRESHOLD, hold_sec=PRESS_HOLD_SEC,
                 release=RELEASE_THRESHOLD):
        self.threshold = threshold
        self.hold_sec = hold_sec
        self.release = release
        self.pressed = False
        self._above_since = None

    def update(self, displacement: float, now_sec: float) -> bool:
        """喂入一次位移采样，返回当前 pressed 状态。"""
        if displacement > self.threshold:
            if self._above_since is None:
                self._above_since = now_sec
            if now_sec - self._above_since >= self.hold_sec:
                self.pressed = True
        elif displacement < self.release:
            self._above_since = None
            self.pressed = False
        else:
            # 迟滞区：保持状态，但持续计时清零（未连续超阈）
            self._above_since = None
        return self.pressed
