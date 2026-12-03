#!/usr/bin/env bash
# =============================================================================
# Dev Containers 首次/每次进入容器时的环境准备（幂等）
# -----------------------------------------------------------------------------
# 由 .devcontainer/devcontainer.json 的 postCreateCommand / postStartCommand 调用。
# 职责：
#   1. 确保 ~/.bashrc 自动加载 ROS 与工作空间 overlay（重复执行不会重复追加）；
#   2. 打印工具链版本，便于确认环境是否符合预期；
#   3. --quiet 模式只输出一行摘要（postStartCommand 使用，避免每次启动刷屏）。
# =============================================================================
set -euo pipefail

QUIET=0
[ "${1:-}" = "--quiet" ] && QUIET=1

WORKSPACE="${ROS2_WS:-/workspace/ros2_ws}"
BASHRC="${HOME}/.bashrc"

# 确保 overlay 自动加载（幂等）
if [ -f "${BASHRC}" ] && ! grep -q "ROS2_WS:-/workspace/ros2_ws" "${BASHRC}" 2>/dev/null; then
    cat >> "${BASHRC}" <<'EOF'

# ---- ROS 2 工作空间 overlay 自动加载（由 scripts/dev-container-setup.sh 写入）----
if [ -f "${ROS2_WS:-/workspace/ros2_ws}/install/setup.bash" ]; then
  source "${ROS2_WS:-/workspace/ros2_ws}/install/setup.bash"
fi
EOF
fi

ros_ver="$(ros2 --version 2>/dev/null | head -1 || echo '不可用')"
colcon_ver="$(colcon version-check 2>/dev/null | head -1 || true)"
cmake_ver="$(cmake --version 2>/dev/null | head -1 || echo '不可用')"
py_ver="$(python3 --version 2>/dev/null || echo '不可用')"
pkg_count=0
if [ -d "${WORKSPACE}/install" ]; then
    pkg_count="$(find "${WORKSPACE}/install" -maxdepth 1 -mindepth 1 -type d 2>/dev/null | wc -l | tr -d ' ')"
fi

if [ "${QUIET}" -eq 1 ]; then
    echo "[开发环境] ROS=${ros_ver} 工作空间包=${pkg_count} 用户=$(whoami)"
    exit 0
fi

cat <<EOF

======================================================================
 ROS 2 开发环境就绪
----------------------------------------------------------------------
 用户        : $(whoami)（uid=$(id -u)）
 工作目录    : /workspace
 工作空间    : ${WORKSPACE}
 ROS         : ${ros_ver}
 CMake       : ${cmake_ver}
 Python      : ${py_ver}
 已编译包数  : ${pkg_count}
 域 ID       : ${ROS_DOMAIN_ID:-未设置}
----------------------------------------------------------------------
 常用命令：
   scripts/build.sh                 # 编译工作空间
   scripts/build.sh --clean         # 清理后重编
   scripts/smoke-test.sh --start    # 启动并自检
   ros2 topic list / ros2 node list
======================================================================

EOF
