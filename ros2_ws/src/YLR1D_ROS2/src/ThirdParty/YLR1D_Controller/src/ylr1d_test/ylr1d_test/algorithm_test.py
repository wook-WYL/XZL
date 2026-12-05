#!/usr/bin/env python3
"""Tier1 算法层纯单元测试（零 ROS，秒级）。

运行算法层自带的 `algorithm_unit_test` 可执行（脱离 ROS2 直接可跑），
校验 5 组纯控制器节点核心行为：compute 行为 / 参数路由（controller.* 命名）/
异常（未知 key、维度错拒绝、空反馈合法）。
可执行构建于 ylr1d_algorithm（src/ylr1d_algorithm/test/algorithm_unit_test.cpp，
迁移自 tmp/verify_left_arm.cpp 并通用化），失败返回码非 0。
"""
import subprocess

from . import common


def run():
    """执行算法层单元测试，返回 (ok, detail_lines, None)。"""
    lines = []
    common.log("运行 algorithm_unit_test（算法层纯单元测试，零 ROS）...")
    try:
        rc, out, err = common.run_cmd(
            ["ros2", "run", "ylr1d_algorithm", "algorithm_unit_test"],
            timeout=60)
    except subprocess.TimeoutExpired:
        lines.append("FAIL algorithm_unit_test 超时（60s）")
        return False, lines, None
    text = (out or "") + (err or "")
    for ln in text.splitlines():
        lines.append("  " + ln)
    ok = rc == 0 and "ALL OK" in text
    if ok:
        lines.append("PASS algorithm 单元测试通过（5 组全过）")
    else:
        lines.append("FAIL algorithm 单元测试失败（退出码 %d）" % rc)
    return ok, lines, None
