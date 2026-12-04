#!/usr/bin/env bash
# =============================================================================
# 启动机器人系统（运行模式容器）
# -----------------------------------------------------------------------------
# 用法：
#   scripts/start.sh                 # 启动（若已在运行则报错，不会覆盖现有进程）
#   scripts/start.sh --force         # 已在运行则先优雅停止再启动
#   scripts/start.sh --smoke         # 启动后立即执行链路自检
#   scripts/start.sh --build         # 启动前先编译工作空间
#   scripts/start.sh --rebuild-image # 启动前先重建运行镜像
#   scripts/start.sh --yes           # 非交互环境下的确认开关
#
# 安全约束：
#   * 已在运行时默认拒绝启动，避免"悄悄替换正在运行的机器人程序"；
#   * 未编译（缺 install）或产物架构不匹配时拒绝启动；
#   * 启动后等待健康检查，不健康则打印最近日志并返回非 0。
# =============================================================================
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=lib/common.sh
source "${SCRIPT_DIR}/lib/common.sh"

usage() {
    sed -n '2,20p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
}

FORCE=0
SMOKE=0
DO_BUILD=0
REBUILD_IMAGE=0
HEALTH_TIMEOUT=90

while [ $# -gt 0 ]; do
    case "$1" in
        --force)          FORCE=1; shift ;;
        --smoke)          SMOKE=1; shift ;;
        --build)          DO_BUILD=1; shift ;;
        --rebuild-image)  REBUILD_IMAGE=1; shift ;;
        --timeout)        HEALTH_TIMEOUT="${2:?--timeout 需要秒数}"; shift 2 ;;
        --yes|-y)         ASSUME_YES=1; shift ;;
        -h|--help)        usage; exit 0 ;;
        *)                die "未知参数：$1（使用 --help 查看用法）" ;;
    esac
done
export ASSUME_YES

ensure_docker
load_env
# 先由当前用户创建日志目录，避免 Docker 以 root 属主自动创建后无法写入
ensure_log_dir
acquire_lock "start"

log_step "启动机器人系统"
log_info "域 ID：${ROS_DOMAIN_ID}，RMW：${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}，架构：$(host_arch)"

# 1) 镜像
if [ "${REBUILD_IMAGE}" -eq 1 ]; then
    log_info "按要求重建运行镜像 ..."
    "${SCRIPT_DIR}/build-image.sh" --runtime
elif ! image_exists "${RUNTIME_IMAGE}"; then
    log_info "运行镜像不存在，先构建 ..."
    "${SCRIPT_DIR}/build-image.sh" --runtime
fi
log_info "运行镜像：${RUNTIME_IMAGE}（架构 $(image_arch "${RUNTIME_IMAGE}")）"

# 2) 可选编译
if [ "${DO_BUILD}" -eq 1 ]; then
    "${SCRIPT_DIR}/build.sh"
fi

# 3) 产物校验
if [ ! -f "${ROS2_WS}/install/setup.bash" ]; then
    die "未找到编译产物 ${ROS2_WS}/install/setup.bash。请先执行 scripts/build.sh。"
fi
assert_arch_consistent

# 4) 运行状态保护
if container_running "${RUNTIME_CONTAINER}"; then
    if [ "${FORCE}" -ne 1 ]; then
        die "机器人系统已在运行（容器 ${RUNTIME_CONTAINER}）。若确认要重启，请使用 --force；
      若只想查看状态，请使用 scripts/status.sh；查看日志用 scripts/logs.sh。"
    fi
    confirm "将重启正在运行的机器人容器，可能中断当前任务。确认继续？" \
        || die "已取消启动"
    log_info "优雅停止现有容器 ..."
    compose_runtime stop -t 30 runtime
fi

# 5) 启动
log_step "docker compose up -d runtime"
compose_runtime up -d --no-build runtime

# 6) 健康检查
log_info "等待健康检查（最长 ${HEALTH_TIMEOUT}s）..."
if ! wait_for_health "${RUNTIME_CONTAINER}" "${HEALTH_TIMEOUT}"; then
    log_error "健康检查未通过，最近 40 行日志："
    compose_runtime logs --tail 40 runtime || true
    log_error "排查建议：scripts/logs.sh --tail 200；确认 ros2 launch 是否成功加载 install/setup.bash"
    exit 1
fi

log_ok "机器人系统已启动并通过健康检查"
compose_runtime ps runtime || true
log_info "节点列表："
runtime_exec_ros ros2 node list 2>/dev/null || log_warn "节点列表获取失败（可稍后重试）"

# 7) 可选自检
if [ "${SMOKE}" -eq 1 ]; then
    "${SCRIPT_DIR}/smoke-test.sh"
fi

log_ok "完成。常用命令：scripts/status.sh / scripts/logs.sh / scripts/stop.sh"
