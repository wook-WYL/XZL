"""电池模型：纯函数实现，不依赖 ROS，便于单元测试与跨平台复用。

电池参数按本机 48V 25Ah 电池组（13 串锂电）取近似值：
    * 单体 3.00V（空）~ 4.20V（满）
    * 整组 39.0V ~ 54.6V
第一阶段不接真实 BMS，用线性模型 + 负载压降近似，仅用于链路验证；
接入真实硬件后由硬件层提供实测值，本模型退化为仿真/兜底数据源。
"""

# 13 串锂电：3.0V/cell ~ 4.2V/cell
MIN_VOLTAGE = 39.0
MAX_VOLTAGE = 54.6

# 典型负载压降（V）：电机启动/加速时端电压会短时下沉
DEFAULT_SAG = 0.8


def clamp(value, low, high):
    """把 value 限制在 [low, high] 区间内。"""
    if low > high:
        raise ValueError(f"区间非法：low={low} > high={high}")
    return max(low, min(high, value))


def percent_to_voltage(percent, sag=DEFAULT_SAG):
    """把剩余电量百分比换算为电池端电压（V）。

    :param percent: 剩余电量 0~100（超出范围会被截断）
    :param sag: 负载压降，单位为 V；传 0 表示开路电压
    :return: 端电压，单位 V
    """
    percent = clamp(float(percent), 0.0, 100.0)
    open_circuit = MIN_VOLTAGE + (MAX_VOLTAGE - MIN_VOLTAGE) * percent / 100.0
    return round(clamp(open_circuit - float(sag), MIN_VOLTAGE, MAX_VOLTAGE), 2)


def step_percent(percent, dt_seconds, drain_percent_per_hour):
    """按时间推进剩余电量。

    :param percent: 当前电量百分比
    :param dt_seconds: 经过的秒数
    :param drain_percent_per_hour: 每小时消耗的百分比（可为负，表示充电）
    :return: 推进后的电量百分比（已截断到 0~100）
    """
    if dt_seconds < 0:
        raise ValueError("dt_seconds 不能为负数")
    delta = float(drain_percent_per_hour) * (float(dt_seconds) / 3600.0)
    return clamp(float(percent) - delta, 0.0, 100.0)
