#!/usr/bin/env bash
# =============================================================================
# 查看运行日志
# -----------------------------------------------------------------------------
# 用法：
#   scripts/logs.sh                     # 跟踪运行容器日志（最近 200 行，Ctrl-C 退出）
#   scripts/logs.sh --no-follow         # 只看最近日志，不跟踪
#   scripts/logs.sh --tail 500          # 指定显示行数
#   scripts/logs.sh --since 30m         # 只看最近 30 分钟
#   scripts/logs.sh --service builder   # 查看其他服务（builder/dev/runtime）
#   scripts/logs.sh --deploy            # 查看最近一次部署日志
#   scripts/logs.sh --list-deploy       # 列出历史部署日志
#
# 说明：容器日志由 docker json-file 驱动保存（compose 已限制单文件 10MB、最多 3 份），
#       不会无限增长；节点自身的 ROS 日志在 ros2_ws/log/ 下。
# =============================================================================
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=lib/common.sh
source "${SCRIPT_DIR}/lib/common.sh"

FOLLOW=1
TAIL=200
SINCE=""
SERVICE="runtime"
MODE="container"

while [ $# -gt 0 ]; do
    case "$1" in
        --no-follow)    FOLLOW=0; shift ;;
        --follow|-f)    FOLLOW=1; shift ;;
        --tail)         TAIL="${2:?--tail 需要行数}"; shift 2 ;;
        --since)        SINCE="${2:?--since 需要时间，如 30m/2h}"; shift 2 ;;
        --service)      SERVICE="${2:?--service 需要服务名}"; shift 2 ;;
        --deploy)       MODE="deploy"; FOLLOW=0; shift ;;
        --list-deploy)  MODE="list"; shift ;;
        -h|--help)      sed -n '2,18p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 0 ;;
        *)              die "未知参数：$1" ;;
    esac
done

ensure_docker
load_env

case "${MODE}" in
    list)
        log_step "历史部署日志（${LOG_DIR}）"
        ls -1t "${LOG_DIR}"/deploy-*.log 2>/dev/null | head -10 || log_info "暂无部署日志"
        exit 0
        ;;
    deploy)
        latest="$(ls -1t "${LOG_DIR}"/deploy-*.log 2>/dev/null | head -1 || true)"
        [ -n "${latest}" ] || die "暂无部署日志（执行 scripts/deploy.sh 后生成）"
        log_step "部署日志：${latest}"
        tail -n "${TAIL}" "${latest}"
        log_info "提示：--tail 调整行数；--list-deploy 查看全部历史"
        exit 0
        ;;
esac

# 校验服务名，避免 docker compose 报错难以理解
case "${SERVICE}" in
    runtime|builder|dev) ;;
    *) die "未知服务 ${SERVICE}（可选：runtime / builder / dev）" ;;
esac

if ! container_exists "${RUNTIME_CONTAINER}" && [ "${SERVICE}" = "runtime" ]; then
    log_warn "运行容器不存在（尚未启动过）。若需查看构建容器日志，请用 --service builder"
fi

ARGS=(logs --tail "${TAIL}")
if [ -n "${SINCE}" ]; then
    ARGS+=(--since "${SINCE}")
fi
if [ "${FOLLOW}" -eq 1 ]; then
    ARGS+=(-f)
fi
ARGS+=("${SERVICE}")

log_info "docker compose 日志：服务=${SERVICE} 行数=${TAIL} 跟踪=${FOLLOW}${SINCE:+ 起始=${SINCE}}"
# 日志是长时间运行的命令，Ctrl-C 退出属正常行为
# 注意：不能写 `exec compose_runtime`，exec 只能执行外部命令，无法执行 shell 函数
compose_runtime "${ARGS[@]}"
