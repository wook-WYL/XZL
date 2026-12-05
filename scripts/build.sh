#!/usr/bin/env bash
# =============================================================================
# 编译 ROS 2 工作空间（在容器内执行，产物写回宿主挂载目录）
# -----------------------------------------------------------------------------
# 用法：
#   scripts/build.sh                        # 全量编译（增量）
#   scripts/build.sh --clean                # 先清理 build/install/log 再编译
#   scripts/build.sh --packages-select robot_demo   # 只编译指定包
#   scripts/build.sh --rebuild-image        # 先重建 dev 镜像再编译
#   scripts/build.sh --rosdep               # 编译前执行 rosdep 安装依赖（需联网）
#   scripts/build.sh --copy-install         # 复制式安装（真机栈 C++ 节点必需：SDK 靠可执行文件位置找库）
#   scripts/build.sh -- --cmake-args -DXXX=ON       # "--" 之后的参数透传给 colcon
#
# 关键约束：
#   * 禁止跨架构复用产物：若 ros2_ws/.build-arch 与当前架构不一致，直接报错退出；
#   * 编译在 dev 镜像的临时容器中进行，不依赖常驻开发容器是否已启动；
#   * 编译失败不会留下"架构标记"，避免把失败产物误当成可用产物。
# =============================================================================
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=lib/common.sh
source "${SCRIPT_DIR}/lib/common.sh"

usage() {
    sed -n '2,24p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
}

CLEAN=0
REBUILD_IMAGE=0
ROSDEP=0
COPY_INSTALL=0
WITH_GAZEBO=0
PASSTHROUGH=()
COLCON_EXTRA=()
BUILD_IMAGE=""

while [ $# -gt 0 ]; do
    case "$1" in
        --clean)          CLEAN=1; shift ;;
        --rebuild-image)  REBUILD_IMAGE=1; shift ;;
        --rosdep)         ROSDEP=1; shift ;;
        --copy-install)   COPY_INSTALL=1; shift ;;
        --with-gazebo)    WITH_GAZEBO=1; shift ;;
        --yes|-y)         ASSUME_YES=1; shift ;;
        --image)          BUILD_IMAGE="${2:?--image 需要镜像名}"; shift 2 ;;
        --packages-select)
            # 支持一次选多个包：--packages-select a b c（直到遇到下一个 - 开头的参数）
            shift
            [ $# -ge 1 ] || die "--packages-select 需要包名"
            while [ $# -gt 0 ] && [ "${1#-}" = "$1" ]; do
                COLCON_EXTRA+=(--packages-select "$1")
                shift
            done ;;
        --)               shift; PASSTHROUGH=("$@"); break ;;
        -h|--help)        usage; exit 0 ;;
        *)                die "未知参数：$1（使用 --help 查看用法）" ;;
    esac
done
export ASSUME_YES

ensure_docker
load_env
acquire_lock "build"

# 仿真镜像（*-sim）默认构建 Gazebo 三包；普通镜像默认跳过
# （真机栈镜像里没有 Gazebo 依赖，构建 plant/bringup/test 会失败）
if [ -n "${BUILD_IMAGE}" ] && printf '%s' "${BUILD_IMAGE}" | grep -q 'sim'; then
    WITH_GAZEBO=1
fi
SKIP_PKGS=""
if [ "${WITH_GAZEBO}" -eq 0 ]; then
    SKIP_PKGS="ylr1d_plant ylr1d_bringup ylr1d_test"
fi

log_step "ROS 2 工作空间编译"
log_info "仓库：${REPO_ROOT}"
log_info "宿主机架构：$(host_arch_raw)（归一化 $(host_arch)）"
log_info "ROS 域 ID：${ROS_DOMAIN_ID}（编译阶段不影响通信，仅保持一致）"
if [ -n "${SKIP_PKGS}" ]; then
    log_info "跳过 Gazebo 仿真包：${SKIP_PKGS}（需要时加 --with-gazebo，或使用 sim 镜像）"
fi

# 1) 镜像就绪
if [ -n "${BUILD_IMAGE}" ]; then
    image_exists "${BUILD_IMAGE}" \
        || die "指定的构建镜像不存在：${BUILD_IMAGE}（先用 docker build 构建对应阶段）"
    log_info "使用指定构建镜像：${BUILD_IMAGE}（架构 $(image_arch "${BUILD_IMAGE}")）"
elif [ "${REBUILD_IMAGE}" -eq 1 ] || ! image_exists "${DEV_IMAGE}"; then
    log_info "开发镜像不存在或要求重建，先构建镜像 ..."
    "${SCRIPT_DIR}/build-image.sh" --dev
else
    log_info "使用已有开发镜像：${DEV_IMAGE}（架构 $(image_arch "${DEV_IMAGE}")）"
fi

# 2) 清理
if [ "${CLEAN}" -eq 1 ]; then
    if container_running "${RUNTIME_CONTAINER}"; then
        confirm "机器人运行容器正在运行，清理构建产物可能影响其后续重启。确认继续？" \
            || die "已取消（可先执行 scripts/stop.sh 停止机器人）"
    fi
    log_warn "清理 build/ install/ log/ 目录（不可恢复，但可由源码重新生成）"
    rm -rf "${ROS2_WS}/build" "${ROS2_WS}/install" "${ROS2_WS}/log" \
           "${ROS2_WS}/build.staging" "${ROS2_WS}/install.staging" \
           "${ROS2_WS}/.build-arch" "${ROS2_WS}/.build-meta.json"
fi

# 3) 架构校验（清理后为空，直接通过）
assert_arch_consistent

# 4) 可选：rosdep
if [ "${ROSDEP}" -eq 1 ]; then
    log_step "执行 rosdep 安装依赖（需要网络）"
    compose_runtime run --rm --no-deps builder bash -lc '
        set -e
        if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
            sudo rosdep init || true
        fi
        rosdep update
        cd /workspace/ros2_ws
        rosdep install --from-paths src --ignore-src --rosdistro "${ROS_DISTRO}" -y
    '
    log_ok "rosdep 依赖安装完成"
fi

# 5) 编译
log_step "在容器内执行 colcon build"
START_TS="$(date +%s)"

BUILD_CMD=(bash /workspace/scripts/lib/build_in_container.sh)
if [ "${COPY_INSTALL}" -eq 1 ]; then
    BUILD_CMD+=(--copy-install)
fi
BUILD_CMD+=("${COLCON_EXTRA[@]}")
if [ "${#PASSTHROUGH[@]}" -gt 0 ]; then
    BUILD_CMD+=("${PASSTHROUGH[@]}")
fi

# Windows 的 9p 挂载不允许普通用户 chmod，CMake configure_file 会失败，
# 故在 Windows 侧以 root 执行构建；Linux 宿主保持普通用户。
mapfile -t BUILD_USER_ARGS < <(build_user_args)
if [ "${#BUILD_USER_ARGS[@]}" -gt 0 ]; then
    log_warn "检测到 Windows 挂载（9p）：构建容器以 root 运行（原因见 docs/03_跨平台构建指南.md）"
fi

if [ -n "${BUILD_IMAGE}" ]; then
    # 自定义镜像（如真机栈 robot 镜像）：直接 docker run，走镜像自带 ENTRYPOINT（自动 source ROS）
    set +e
    docker run --rm -v "${REPO_ROOT}:/workspace" -w /workspace \
        -e "COLCON_SKIP=${SKIP_PKGS}" \
        "${BUILD_USER_ARGS[@]}" "${BUILD_IMAGE}" "${BUILD_CMD[@]}"
    rc=$?
    set -e
else
    set +e
    compose_runtime run --rm --no-deps -T -e "COLCON_SKIP=${SKIP_PKGS}" \
        "${BUILD_USER_ARGS[@]}" builder "${BUILD_CMD[@]}"
    rc=$?
    set -e
fi

END_TS="$(date +%s)"
if [ "${rc}" -ne 0 ]; then
    log_error "编译失败（退出码 ${rc}，耗时 $((END_TS - START_TS))s）"
    log_error "常见原因：①源码语法/依赖错误；②跨架构产物未清理；③镜像内缺少依赖包"
    log_error "排查建议：scripts/build.sh --clean 重试；仍失败则检查上方 colcon 输出的具体报错"
    exit "${rc}"
fi

# 6) 结果汇总
log_step "编译完成"
log_info "耗时：$((END_TS - START_TS))s"
log_info "架构标记：$(built_arch)（文件 ${ARCH_MARKER}）"
if [ -f "${META_FILE}" ]; then
    log_info "构建元数据："
    sed 's/^/    /' "${META_FILE}"
fi
if [ -d "${ROS2_WS}/install" ]; then
    pkg_count="$(find "${ROS2_WS}/install" -maxdepth 1 -mindepth 1 -type d 2>/dev/null | wc -l | tr -d ' ')"
    log_ok "安装目录就绪：${ROS2_WS}/install（${pkg_count} 个包）"
fi
log_ok "下一步：scripts/start.sh 启动系统，或 scripts/smoke-test.sh 做链路自检。"
