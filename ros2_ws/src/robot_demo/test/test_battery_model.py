"""电池模型单元测试（pytest）。

运行方式（容器内）：
    cd /workspace/ros2_ws
    colcon test --packages-select robot_demo
    colcon test-result --verbose
"""

import math

import pytest

from robot_demo.battery_model import (
    MAX_VOLTAGE,
    MIN_VOLTAGE,
    clamp,
    percent_to_voltage,
    step_percent,
)


class TestClamp:
    def test_范围内保持不变(self):
        assert clamp(50, 0, 100) == 50

    def test_低于下限(self):
        assert clamp(-3, 0, 100) == 0

    def test_高于上限(self):
        assert clamp(130, 0, 100) == 100

    def test_区间非法时抛异常(self):
        with pytest.raises(ValueError):
            clamp(1, 10, 0)


class TestPercentToVoltage:
    def test_空电量等于最低电压(self):
        # sag=0 时，0% 应正好等于开路最低电压
        assert percent_to_voltage(0.0, sag=0.0) == pytest.approx(MIN_VOLTAGE, abs=0.01)

    def test_满电量等于最高电压(self):
        assert percent_to_voltage(100.0, sag=0.0) == pytest.approx(MAX_VOLTAGE, abs=0.01)

    def test_随电量单调递增(self):
        voltages = [percent_to_voltage(p, sag=0.0) for p in range(0, 101, 10)]
        assert all(b >= a for a, b in zip(voltages, voltages[1:]))

    def test_负载压降不越界(self):
        # 0% 且要求压降时，电压不得低于物理下限
        assert percent_to_voltage(0.0, sag=5.0) >= MIN_VOLTAGE
        assert not math.isnan(percent_to_voltage(0.0, sag=5.0))

    def test_超出范围的百分比被截断(self):
        assert percent_to_voltage(200.0, sag=0.0) == percent_to_voltage(100.0, sag=0.0)
        assert percent_to_voltage(-50.0, sag=0.0) == percent_to_voltage(0.0, sag=0.0)


class TestStepPercent:
    def test_放电一小时(self):
        assert step_percent(80.0, 3600.0, 10.0) == pytest.approx(70.0)

    def test_充电为负消耗(self):
        assert step_percent(50.0, 3600.0, -10.0) == pytest.approx(60.0)

    def test_不会低于零(self):
        assert step_percent(1.0, 3600.0, 100.0) == 0.0

    def test_不会高于一百(self):
        assert step_percent(99.0, 3600.0, -100.0) == 100.0

    def test_零时长不变化(self):
        assert step_percent(42.0, 0.0, 10.0) == pytest.approx(42.0)

    def test_负时长抛异常(self):
        with pytest.raises(ValueError):
            step_percent(42.0, -1.0, 10.0)
