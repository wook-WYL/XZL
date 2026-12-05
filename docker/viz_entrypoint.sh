#!/usr/bin/env bash
# =============================================================================
# 可视化容器入口：虚拟显示 + VNC + noVNC，然后执行传入命令（通常是 rviz2 / ros2 launch）
# -----------------------------------------------------------------------------
# 为什么需要它：
#   RViz2 与 Qt5 HMI 都是图形程序。树莓派端无桌面（按设计要求不装 GUI），
#   Windows 上容器又拿不到 WSLg 的 X socket，因此在容器内起 Xvfb 虚拟屏，
#   再用 x11vnc + noVNC 把画面转成网页，Windows 浏览器直接看：
#       http://localhost:6080/vnc.html?autoconnect=1&resize=scale
#
# 环境变量：
#   VNC_RESOLUTION  虚拟屏分辨率，默认 1600x900x24
#   ROS2_WS         工作空间路径（用于 source overlay）
# =============================================================================
set -e

RESOLUTION="${VNC_RESOLUTION:-1600x900x24}"
DISPLAY_NUM="${DISPLAY:-:1}"
export DISPLAY="${DISPLAY_NUM}"

# 加载 ROS 2 环境（与 ros_entrypoint.sh 保持一致）
# shellcheck disable=SC1090
source "/opt/ros/${ROS_DISTRO:-humble}/setup.bash"
if [ -f "${ROS2_WS:-/workspace/ros2_ws}/install/setup.bash" ]; then
    # shellcheck disable=SC1090
    source "${ROS2_WS:-/workspace/ros2_ws}/install/setup.bash"
fi

# 1) 虚拟显示
Xvfb "${DISPLAY_NUM}" -screen 0 "${RESOLUTION}" -ac +extension GLX +render -noreset \
    >/tmp/xvfb.log 2>&1 &
sleep 1

# 2) 轻量窗口管理器（让 RViz 窗口正常布局，无窗口管理器时窗口可能不显示）
fluxbox >/tmp/fluxbox.log 2>&1 &

# 3) VNC 服务（5900）
x11vnc -display "${DISPLAY_NUM}" -nopw -listen 0.0.0.0 -forever -shared -rfbport 5900 \
    >/tmp/x11vnc.log 2>&1 &
sleep 1

# 4) noVNC 网页（6080）
websockify --web=/usr/share/novnc 6080 localhost:5900 >/tmp/novnc.log 2>&1 &

echo "=============================================================="
echo " 可视化桌面已就绪（虚拟显示 ${DISPLAY_NUM}，${RESOLUTION}）"
echo " Windows 浏览器打开："
echo "   http://localhost:6080/vnc.html?autoconnect=1&resize=scale"
echo " 容器内可用 xwd/import 截图，便于无界面环境下验证渲染结果"
echo "=============================================================="

if [ "$#" -eq 0 ]; then
    set -- bash
fi
exec "$@"
