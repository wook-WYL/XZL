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

# 解析本项目自有的开关（不透传给 colcon）
#   --copy-install：不使用 symlink-install，把 Python/配置以真实文件安装到 install/
#   用途：部署（deploy.sh）必须用复制式安装，否则 install/ 里的 .py 与 yaml 仍是
#         指向源码的符号链接，"回滚安装目录"并不能回滚代码与配置（已实测暴露）。
SYMLINK_INSTALL=1
COLCON_ARGS=()
for arg in "$@"; do
    case "${arg}" in
        --copy-install) SYMLINK_INSTALL=0 ;;
        *)              COLCON_ARGS+=("${arg}") ;;
    esac
done

# 平台参数：SDK 示例包（External_lib/RobotConSys_SDK/example）的 platform.cmake
# 要求显式传入 TARGET_PLATFORM，否则报 "error: unknown target platform!" 并中断构建。
# 这里按容器架构自动推导，其它包收到该变量也无副作用。
case "${ARCH_RAW}" in
    x86_64|amd64)  TARGET_PLATFORM="linux_x64" ;;
    aarch64|arm64) TARGET_PLATFORM="linux_aarch64" ;;
    *)             TARGET_PLATFORM="linux_${ARCH_RAW}" ;;
esac
log "TARGET_PLATFORM=${TARGET_PLATFORM}"

# 并发限制（2026-12-05 实测：Docker Desktop 给到 32 CPU 但内存仅 8GB，
# colcon 默认按 CPU 数并发，编译 MoveIt/Nav2 头文件时会 OOM，导致 Docker 引擎
# 直接返回 500 / 假死）。因此默认限制包级并发与单包编译并发，可用环境变量覆盖。
PARALLEL_WORKERS="${COLCON_PARALLEL_WORKERS:-3}"
MAKE_JOBS="${COLCON_MAKE_JOBS:-2}"
export MAKEFLAGS="-j${MAKE_JOBS}"
log "并发限制：colcon --parallel-workers ${PARALLEL_WORKERS}，MAKEFLAGS=-j${MAKE_JOBS}"

# 注意：-D 开头的 CMake 变量必须紧跟 --cmake-args（colcon 用 argparse 收集），
# 放到 --cmake-args 之后会被当成 colcon 自己的参数而报 unrecognized arguments。
COLCON_FLAGS=(
    --parallel-workers "${PARALLEL_WORKERS}"
    --event-handlers console_cohesion+
    --cmake-args
    -DCMAKE_BUILD_TYPE=RelWithDebInfo
    "-DTARGET_PLATFORM=${TARGET_PLATFORM}"
)

# 可选：按需排除包（真机栈默认排除 Gazebo 三包；仿真构建传空）
if [ -n "${COLCON_SKIP:-}" ]; then
    # shellcheck disable=SC2206  # 需要按空格拆成多个包名
    COLCON_FLAGS+=(--packages-skip ${COLCON_SKIP})
    log "跳过包：${COLCON_SKIP}"
fi

if [ "${SYMLINK_INSTALL}" -eq 1 ]; then
    COLCON_FLAGS+=(--symlink-install)
    log "安装方式：symlink-install（开发用，源码改动立即生效）"
else
    # 部署必须保证产物是"不可变快照"：Python 代码、yaml 配置都要真实复制进 install/，
    # 否则回滚只回滚链接，代码仍是源码目录里的新版内容。
    # 这里再隔离 COLCON_HOME，避免宿主/镜像里的 colcon defaults 把 symlink-install 打开。
    COLCON_HOME_ISOLATED="$(mktemp -d)"
    export COLCON_HOME="${COLCON_HOME_ISOLATED}"
    log "安装方式：复制式 install（部署用，产物为不可变快照）"
    log "已隔离 COLCON_HOME=${COLCON_HOME}，确保不受外部 colcon 默认配置影响"
    # 2026-12-05 实测：仅不加 --symlink-install 不够——CMakeCache 里的
    # AMENT_CMAKE_SYMLINK_INSTALL 仍为 ON，install 依旧生成符号链接。
    # 必须显式关闭；若 build/ 是用 symlink 模式配置的，最好配合 --clean 或删除对应 build 目录。
    COLCON_FLAGS+=(-DAMENT_CMAKE_SYMLINK_INSTALL=OFF)
fi

colcon build "${COLCON_FLAGS[@]}" "${COLCON_ARGS[@]}"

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
