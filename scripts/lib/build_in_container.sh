#!/usr/bin/env bash
# =============================================================================
# 容器内构建脚本（由 scripts/build.sh 通过 dev 镜像调用）
#   docker compose run --rm --no-deps builder bash /workspace/scripts/lib/build_in_container.sh [colcon 参数...]
#
# 职责：
#   1. 架构校验（双保险：宿主脚本已校验，这里再校验一次容器视角的 uname -m）；
#   2. 执行 colcon build；
#   3. 成功后写入架构标记与构建元数据，供宿主脚本判断"产物属于哪个平台"。
#
# 说明：本脚本只能运行在容器内（依赖 /workspace 与 ROS 2 环境）。
# =============================================================================
set -euo pipefail

WORKSPACE="${ROS2_WS:-/workspace/ros2_ws}"
ARCH_RAW="$(uname -m)"
case "${ARCH_RAW}" in
    x86_64|amd64)  ARCH="amd64" ;;
    aarch64|arm64) ARCH="arm64" ;;
    *)             ARCH="${ARCH_RAW}" ;;
esac

log() { printf '[构建] %s\n' "$*"; }

[ -d "${WORKSPACE}" ] || { printf '[构建][错误] 工作空间不存在：%s\n' "${WORKSPACE}" >&2; exit 1; }
cd "${WORKSPACE}"

log "工作空间：${WORKSPACE}"
log "容器架构：${ARCH_RAW}（归一化：${ARCH}）"
log "ROS 发行版：${ROS_DISTRO:-unknown}"

# 架构双保险：产物若由另一架构编译，必须由调用方先清理
if [ -f .build-arch ]; then
    EXISTING="$(tr -d '[:space:]' < .build-arch)"
    if [ "${EXISTING}" != "${ARCH}" ]; then
        printf '[构建][错误] 检测到 %s 架构的旧产物，当前为 %s。\n' "${EXISTING}" "${ARCH}" >&2
        printf '           请先执行 scripts/build.sh --clean 清理后重建。\n' >&2
        exit 3
    fi
fi

START_TS="$(date +%s)"
log "开始 colcon build ..."

# 构建参数可以由调用方追加（例如 --packages-select、--install-base）
colcon build \
    --symlink-install \
    --event-handlers console_cohesion+ \
    --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo \
    "$@"

END_TS="$(date +%s)"
DURATION=$((END_TS - START_TS))

# 写入构建元数据：架构 + 时间 + 提交 + 发行版，便于 status.sh 与排障时追溯
printf '%s\n' "${ARCH}" > .build-arch
GIT_COMMIT="$(git -C /workspace rev-parse --short HEAD 2>/dev/null || echo unknown)"
GIT_BRANCH="$(git -C /workspace rev-parse --abbrev-ref HEAD 2>/dev/null || echo unknown)"
GIT_DIRTY="false"
if [ -n "$(git -C /workspace status --porcelain 2>/dev/null || true)" ]; then
    GIT_DIRTY="true"
fi
PKG_COUNT="$(find install -maxdepth 1 -mindepth 1 -type d 2>/dev/null | wc -l | tr -d ' ')"
cat > .build-meta.json <<EOF
{
  "arch": "${ARCH}",
  "uname": "${ARCH_RAW}",
  "ros_distro": "${ROS_DISTRO:-unknown}",
  "built_at": "$(date -Iseconds)",
  "duration_seconds": ${DURATION},
  "git_branch": "${GIT_BRANCH}",
  "git_commit": "${GIT_COMMIT}",
  "git_dirty": ${GIT_DIRTY},
  "package_count": ${PKG_COUNT}
}
EOF

log "构建完成，耗时 ${DURATION}s，安装包数 ${PKG_COUNT}"
log "架构标记已写入：${WORKSPACE}/.build-arch（${ARCH}）"
