#!/usr/bin/env bash
# =============================================================================
# 容器健康检查
# 判定标准（满足即健康）：
#   1. ROS 2 CLI 可执行（ROS 环境完好）；
#   2. 若工作空间已编译，则其 overlay 可被加载；
#   3. 若期望有节点在跑（ROBOT_EXPECT_NODES>0），则节点数达到期望值。
#
# 注意：这里刻意 **不使用 `set -u`**。
#       ROS 2 的 setup.bash 内部会引用未定义的变量（如 AMENT_CURRENT_PREFIX 的
#       历史变量），在 `set -u` 下 source 会直接退出，导致健康检查永远失败。
#       该问题已实测复现，属于典型陷阱。
# =============================================================================
set -o pipefail

ROS_DISTRO="${ROS_DISTRO:-humble}"
ROS2_WS="${ROS2_WS:-/workspace/ros2_ws}"
EXPECTED="${ROBOT_EXPECT_NODES:-0}"

# shellcheck disable=SC1090
source "/opt/ros/${ROS_DISTRO}/setup.bash" 2>/dev/null || { echo "UNHEALTHY: 无法加载 ROS 环境"; exit 1; }

if [ -f "${ROS2_WS}/install/setup.bash" ]; then
    # shellcheck disable=SC1090
    source "${ROS2_WS}/install/setup.bash" 2>/dev/null || { echo "UNHEALTHY: 无法加载工作空间 overlay"; exit 1; }
fi

# 1. ROS 2 CLI 可用性
if ! timeout 10 ros2 pkg list >/dev/null 2>&1; then
    echo "UNHEALTHY: ros2 CLI 无响应"
    exit 1
fi

# 2. 期望节点数（0 表示不检查；运行模式由 compose 传 2）
case "${EXPECTED}" in
    ''|*[!0-9]*) EXPECTED=0 ;;
esac
if [ "${EXPECTED}" -gt 0 ]; then
    # DDS 分组：launch 里的节点可能注入 ROS_LOCALHOST_ONLY=1（框架约定），
    # 而健康检查进程若没该变量就会"看不见"这些节点（实测 0 节点误判）。
    # 这里两种模式各数一次，取较大值，避免依赖具体栈的配置。
    count_plain="$(timeout 10 ros2 node list 2>/dev/null | grep -c . || true)"
    count_loop="$(ROS_LOCALHOST_ONLY=1 timeout 10 ros2 node list 2>/dev/null | grep -c . || true)"
    count_plain="${count_plain:-0}"
    count_loop="${count_loop:-0}"
    count="${count_plain}"
    [ "${count_loop}" -gt "${count}" ] && count="${count_loop}"
    if [ "${count}" -lt "${EXPECTED}" ]; then
        echo "UNHEALTHY: 节点数 ${count} < 期望 ${EXPECTED}（plain=${count_plain}, loopback=${count_loop}）"
        exit 1
    fi
fi

echo "HEALTHY: ros2 可用，节点数检查通过（期望 ${EXPECTED}）"
exit 0
