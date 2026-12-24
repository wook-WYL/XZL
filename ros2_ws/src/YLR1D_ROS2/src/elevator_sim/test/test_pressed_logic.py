"""pressed 判定单元测试：python3 test/test_pressed_logic.py"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "scripts"))
from pressed_logic import PressedDetector  # noqa: E402


def test_press_and_release():
    d = PressedDetector()
    assert d.update(0.0, 0.0) is False
    assert d.update(0.0025, 0.0) is False       # 刚超阈，未持续
    assert d.update(0.0025, 0.2) is False
    assert d.update(0.0025, 0.3) is True        # 持续 0.3s 触发
    assert d.update(0.0015, 0.4) is True        # 迟滞区保持
    assert d.update(0.0005, 0.5) is False       # 释放


def test_short_tap_no_trigger():
    d = PressedDetector()
    assert d.update(0.003, 0.0) is False
    assert d.update(0.0, 0.1) is False          # 短碰不触发
    assert d.update(0.003, 0.2) is False
    assert d.update(0.003, 0.49) is False
    assert d.update(0.003, 0.5) is True


if __name__ == "__main__":
    test_press_and_release()
    test_short_tap_no_trigger()
    print("test_pressed_logic: PASS")
