#!/usr/bin/env bash
# =============================================================================
# YLR1D_ROS2 便捷构建脚本（原版硬编码 /home/zsj/... 与 linux_x64，跨机不可用）
# -----------------------------------------------------------------------------
# 用法：在 YLR1D_ROS2 目录下执行
#   ./colcon_build.sh                 # 构建 SDK 相关包（robot_package + example）
#   ./colcon_build.sh --all           # 构建整个工作空间（ros2_ws/src）
#
# 说明：
#   * 路径全部由脚本自身位置推导，不再依赖 /home/zsj/WorkSpace；
#   * TARGET_PLATFORM 按当前 CPU 架构自动选择（x86_64→linux_x64，aarch64→linux_aarch64）；
#   * SDK 的架构子目录选择由各包 CMakeLists 负责（见 robot_package/robot_driver）。
# =============================================================================
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cd "${SCRIPT_DIR}"

# 工作空间根：本脚本位于 <ws>/src/YLR1D_ROS2/，向上两级即 <ws>
WS_ROOT="$(cd -- "${SCRIPT_DIR}/../.." && pwd)"

case "$(uname -m)" in
    x86_64|amd64)  TARGET_PLATFORM="linux_x64" ;;
    aarch64|arm64) TARGET_PLATFORM="linux_aarch64" ;;
    *)             TARGET_PLATFORM="linux_$(uname -m)" ;;
esac

SDK_LIB="${SCRIPT_DIR}/External_lib/RobotConSys_SDK/lib/${TARGET_PLATFORM}"
if [ -d "${SDK_LIB}" ]; then
    export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:-}:${SDK_LIB}"
fi

echo "[colcon_build] 工作空间: ${WS_ROOT}"
echo "[colcon_build] 架构: $(uname -m) -> TARGET_PLATFORM=${TARGET_PLATFORM}"

if [ "${1:-}" = "--all" ]; then
    cd "${WS_ROOT}"
    colcon build --cmake-args -DTARGET_PLATFORM="${TARGET_PLATFORM}"
else
    cd "${WS_ROOT}"
    colcon build --cmake-args -DTARGET_PLATFORM="${TARGET_PLATFORM}" \
        --packages-select robot_package example 2>/dev/null \
        || colcon build --cmake-args -DTARGET_PLATFORM="${TARGET_PLATFORM}"
fi
