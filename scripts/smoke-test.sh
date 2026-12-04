#!/usr/bin/env bash
# shellcheck disable=SC2034  # ASSUME_YES 由 common.sh 的 confirm() 读取
# =============================================================================
# 链路自检（无人值守，返回退出码）
# -----------------------------------------------------------------------------
# 用法：
#   scripts/smoke-test.sh          # 对正在运行的机器人执行自检
#   scripts/smoke-test.sh --start  # 若未运行则先启动，再自检
#
# 检查内容（由 robot_demo/selftest 节点执行）：
#   1. /robot/status 能收到足够数量的消息；
#   2. 字段取值合法；
#   3. 实际频率符合预期；
#   4. /robot/set_mode 服务可调用，且状态消息跟随变化；
#   5. 自检后恢复 IDLE 状态。
#
# 退出码：0 = 通过；1 = 失败。可直接用于部署流水线与现场验收。
# =============================================================================
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=lib/common.sh
source "${SCRIPT_DIR}/lib/common.sh"

AUTO_START=0
while [ $# -gt 0 ]; do
    case "$1" in
        --start)   AUTO_START=1; shift ;;
        --yes|-y)  ASSUME_YES=1; shift ;;
        -h|--help) sed -n '2,18p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 0 ;;
        *)         die "未知参数：$1" ;;
    esac
done

ensure_docker
load_env

if ! container_running "${RUNTIME_CONTAINER}"; then
    if [ "${AUTO_START}" -eq 1 ]; then
        log_info "机器人未运行，先启动 ..."
        "${SCRIPT_DIR}/start.sh"
    else
        die "机器人未运行，无法自检。请先 scripts/start.sh，或使用 --start 自动启动。"
    fi
fi

if ! wait_for_health "${RUNTIME_CONTAINER}" 60; then
    log_error "容器健康检查未通过，自检中止"
    compose_runtime logs --tail 30 runtime || true
    exit 1
fi

log_step "执行 ROS 2 链路自检"
set +e
runtime_exec_ros ros2 run robot_demo selftest
rc=$?
set -e

if [ "${rc}" -eq 0 ]; then
    log_ok "自检通过（退出码 0）"
else
    log_error "自检失败（退出码 ${rc}）"
    log_error "排查建议：scripts/logs.sh --tail 100 查看节点日志；"
    log_error "          docker compose -f docker/docker-compose.yml exec runtime ros2 topic list"
fi
exit "${rc}"
