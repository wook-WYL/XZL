#!/usr/bin/env bash
# =============================================================================
# 停止机器人系统
# -----------------------------------------------------------------------------
# 用法：
#   scripts/stop.sh            # 优雅停止（SIGTERM，等待 30s 让节点自行退出）
#   scripts/stop.sh --force    # 强制终止（节点无响应时使用，可能丢失数据）
#   scripts/stop.sh --yes      # 非交互环境确认开关
#
# 说明：
#   * 默认使用 docker compose stop，信号会传递到 ros2 launch，触发节点正常析构；
#   * --force 使用 docker kill，仅在节点卡死时使用；
#   * 脚本不会删除容器与镜像，避免误删现场数据；需要清理请用 docker compose down。
# =============================================================================
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=lib/common.sh
source "${SCRIPT_DIR}/lib/common.sh"

usage() {
    sed -n '2,16p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
}

FORCE=0
STOP_TIMEOUT=30

while [ $# -gt 0 ]; do
    case "$1" in
        --force)   FORCE=1; shift ;;
        --timeout) STOP_TIMEOUT="${2:?--timeout 需要秒数}"; shift 2 ;;
        --yes|-y)  ASSUME_YES=1; shift ;;
        -h|--help) usage; exit 0 ;;
        *)         die "未知参数：$1（使用 --help 查看用法）" ;;
    esac
done
export ASSUME_YES

ensure_docker
load_env

if ! container_exists "${RUNTIME_CONTAINER}"; then
    log_info "容器 ${RUNTIME_CONTAINER} 不存在，无需停止。"
    exit 0
fi

state="$(container_state "${RUNTIME_CONTAINER}")"
if [ "${state}" != "running" ]; then
    log_info "容器当前状态为 ${state}，无需停止。"
    exit 0
fi

if [ "${FORCE}" -eq 1 ]; then
    log_warn "强制终止机器人容器（不等待节点自行退出）"
    docker kill "${RUNTIME_CONTAINER}" >/dev/null
else
    log_info "优雅停止机器人容器（最长等待 ${STOP_TIMEOUT}s）..."
    compose_runtime stop -t "${STOP_TIMEOUT}" runtime
fi

# 校验退出状态
sleep 1
state="$(container_state "${RUNTIME_CONTAINER}")"
if [ "${state}" = "running" ]; then
    log_error "容器仍在运行（状态 ${state}），可能是节点阻塞了退出。"
    log_error "可尝试：scripts/stop.sh --force"
    exit 1
fi

log_ok "机器人系统已停止（最终状态：${state}）"
log_info "提示：容器与镜像保留，可用 scripts/start.sh 再次启动；查看历史日志用 scripts/logs.sh。"
