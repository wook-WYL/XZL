#!/usr/bin/env bash
# =============================================================================
# 容器统一入口
# 职责：
#   1. 加载 ROS 2 基础环境；
#   2. 若工作空间已编译（存在 install/setup.bash），自动加载 overlay；
#   3. 平滑切换为用户传入的命令（exec，保证信号能传递到 PID 1，容器可被优雅停止）。
# 说明：不做任何业务判断，保持"薄入口"，避免入口脚本成为第二个配置中心。
# =============================================================================
set -e

ROS_DISTRO="${ROS_DISTRO:-humble}"
ROS2_WS="${ROS2_WS:-/workspace/ros2_ws}"

# shellcheck disable=SC1090
source "/opt/ros/${ROS_DISTRO}/setup.bash"

if [ -f "${ROS2_WS}/install/setup.bash" ]; then
    # shellcheck disable=SC1090
    source "${ROS2_WS}/install/setup.bash"
fi

# 允许在容器内直接执行 `colcon build` 等命令时也带上环境
if [ "$#" -eq 0 ]; then
    set -- bash
fi

exec "$@"
