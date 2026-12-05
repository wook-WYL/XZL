#!/usr/bin/env bash
# =============================================================================
# 查看机器人运行状态（宿主 + 镜像 + 产物 + 容器 + ROS 节点）
# -----------------------------------------------------------------------------
# 用法：
#   scripts/status.sh            # 人类可读状态报告
#   scripts/status.sh --short    # 只输出关键结论（便于脚本/巡检调用）
#
# 退出码：0 = 一切正常；1 = 存在异常（容器未运行 / 健康检查失败 / 架构不匹配等）
# =============================================================================
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=lib/common.sh
source "${SCRIPT_DIR}/lib/common.sh"

SHORT=0
while [ $# -gt 0 ]; do
    case "$1" in
        --short)   SHORT=1; shift ;;
        -h|--help) sed -n '2,12p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 0 ;;
        *)         die "未知参数：$1" ;;
    esac
done

ensure_docker
load_env

ISSUES=0
issue() { log_warn "$*"; ISSUES=$((ISSUES + 1)); }
row() { printf '  %-18s %s\n' "$1" "$2"; }

# 容器资源占用。
# 背景：在 Docker 29.10 + cgroup v2（树莓派 Debian 13）上，docker stats 的
#       MemUsage 会返回 "0B / 0B"（容器内 /sys/fs/cgroup 未暴露 memory.current）。
#       此处如实降级：保留可用的 CPU 值，内存标注"不可读"，避免显示误导性的 0B。
container_usage() {
    local container="$1" out cpu
    out="$(docker stats --no-stream --format '{{.CPUPerc}}|{{.MemUsage}}' "${container}" 2>/dev/null || true)"
    case "${out}" in
        '' ) printf '不可用' ; return ;;
    esac
    cpu="${out%%|*}"
    case "${out}" in
        *'0B / 0B'*)
            if [ -n "${cpu}" ]; then
                printf '%s CPU / 内存不可读（该 Docker 版本 stats 限制）' "${cpu}"
            else
                printf '不可用'
            fi
            ;;
        *) printf '%s CPU / %s 内存' "${cpu}" "${out#*|}" ;;
    esac
}

# ------------------------------------------------------------------ 宿主
if [ "${SHORT}" -eq 0 ]; then
    log_step "宿主环境"
    row "时间" "$(date '+%Y-%m-%d %H:%M:%S %Z')"
    row "主机名" "$(hostname)"
    row "系统" "$( (. /etc/os-release 2>/dev/null && echo "${PRETTY_NAME}") || uname -s )"
    row "内核" "$(uname -r)"
    row "架构" "$(host_arch_raw) → $(host_arch)"
    if grep -qi microsoft /proc/version 2>/dev/null; then
        row "运行环境" "WSL2（Windows 开发端）"
    else
        row "运行环境" "物理机/虚拟机（部署端）"
    fi
    row "Docker" "$(docker version --format '{{.Server.Version}}' 2>/dev/null || echo 不可用)"
    row "Compose" "$(docker compose version --short 2>/dev/null || echo 不可用)"
fi

# ------------------------------------------------------------------ 仓库
if [ "${SHORT}" -eq 0 ]; then
    log_step "代码版本"
    if git_is_repo; then
        row "分支" "$(git_branch)"
        row "提交" "$(git_commit) $(git -C "${REPO_ROOT}" log -1 --format=%s 2>/dev/null | cut -c1-40)"
        dirty="$(git_dirty_lines)"
        if [ -n "${dirty}" ]; then
            row "工作区" "有 $(printf '%s\n' "${dirty}" | wc -l | tr -d ' ') 处未提交改动"
            issue "工作区存在未提交改动，部署前需先提交（scripts/deploy.sh 会拒绝）"
        else
            row "工作区" "干净"
        fi
        if git -C "${REPO_ROOT}" remote get-url origin >/dev/null 2>&1; then
            row "远端" "$(git -C "${REPO_ROOT}" remote get-url origin)"
            behind="$(git -C "${REPO_ROOT}" rev-list --count "HEAD..@{u}" 2>/dev/null || echo '?')"
            row "落后远端" "${behind} 个提交"
        else
            row "远端" "未配置 origin"
        fi
    else
        row "Git" "不是 Git 仓库"
        ISSUES=$((ISSUES + 1))
    fi
fi

# ------------------------------------------------------------------ 镜像
if [ "${SHORT}" -eq 0 ]; then
    log_step "镜像"
fi
for img in "${DEV_IMAGE}" "${RUNTIME_IMAGE}"; do
    if image_exists "${img}"; then
        arch="$(image_arch "${img}")"
        # 注意：inspect 的 .Size 与 docker images 展示的 Size 口径不同，
        # 这里统一用 docker image ls 的输出，避免两处数字打架
        size="$(docker image ls --filter "reference=${img}" --format '{{.Size}}' 2>/dev/null | head -1)"
        if [ "${SHORT}" -eq 0 ]; then
            row "$(basename "${img}")" "${arch} / ${size} / $(docker image inspect "${img}" --format '{{.Id}}' | cut -c8-19)"
        fi
        if [ "${arch}" != "$(host_arch)" ]; then
            issue "镜像 ${img} 架构为 ${arch}，与当前宿主 $(host_arch) 不一致"
        fi
    else
        if [ "${SHORT}" -eq 0 ]; then row "$(basename "${img}")" "不存在"; fi
        issue "镜像 ${img} 不存在（执行 scripts/build-image.sh）"
    fi
done

# ------------------------------------------------------------------ 构建产物
if [ "${SHORT}" -eq 0 ]; then
    log_step "构建产物"
fi
if [ -f "${ROS2_WS}/install/setup.bash" ]; then
    built="$(built_arch)"
    current="$(host_arch)"
    pkgs="$(find "${ROS2_WS}/install" -maxdepth 1 -mindepth 1 -type d 2>/dev/null | wc -l | tr -d ' ')"
    if [ "${SHORT}" -eq 0 ]; then
        row "install" "存在（${pkgs} 个包）"
        row "产物架构" "${built:-未知（旧版本产物，无标记）}"
    fi
    if [ -n "${built}" ] && [ "${built}" != "${current}" ]; then
        issue "构建产物架构 ${built} 与宿主 ${current} 不一致，必须重新编译（scripts/build.sh --clean）"
    fi
    if [ -f "${META_FILE}" ] && [ "${SHORT}" -eq 0 ]; then
        row "编译时间" "$(grep -o '"built_at": *"[^"]*"' "${META_FILE}" | cut -d'"' -f4)"
        row "编译提交" "$(grep -o '"git_commit": *"[^"]*"' "${META_FILE}" | cut -d'"' -f4)"
    fi
else
    if [ "${SHORT}" -eq 0 ]; then row "install" "不存在"; fi
    issue "工作空间未编译（执行 scripts/build.sh）"
fi

# ------------------------------------------------------------------ 容器
if [ "${SHORT}" -eq 0 ]; then
    log_step "运行容器"
fi
state="$(container_state "${RUNTIME_CONTAINER}")"
health="$(container_health "${RUNTIME_CONTAINER}")"
if [ "${SHORT}" -eq 0 ]; then
    row "${RUNTIME_CONTAINER}" "${state} / 健康 ${health}"
fi
if [ "${state}" = "running" ]; then
    started="$(docker inspect -f '{{.State.StartedAt}}' "${RUNTIME_CONTAINER}" 2>/dev/null)"
    restarts="$(docker inspect -f '{{.RestartCount}}' "${RUNTIME_CONTAINER}" 2>/dev/null)"
    if [ "${SHORT}" -eq 0 ]; then
        row "启动时间" "${started}"
        row "重启次数" "${restarts}"
        row "资源占用" "$(container_usage "${RUNTIME_CONTAINER}")"
    fi
    if [ "${health}" = "unhealthy" ] || [ "${health}" = "starting" ]; then
        issue "容器健康状态为 ${health}"
    fi

    if [ "${SHORT}" -eq 0 ]; then
        log_step "ROS 2 运行时"
        # 真机栈的 launch 会注入 ROS_LOCALHOST_ONLY=1，与默认 DDS 组不通；
        # 先按默认组查，查不到再按 loopback 组查一次（与 healthcheck 同思路）。
        nodes="$(runtime_exec_ros ros2 node list 2>/dev/null || true)"
        if [ -z "${nodes}" ]; then
            nodes="$(runtime_exec_ros env ROS_LOCALHOST_ONLY=1 ros2 node list 2>/dev/null || true)"
        fi
        if [ -n "${nodes}" ]; then
            printf '%s\n' "${nodes}" | sed 's/^/  - /'
        else
            row "节点" "未发现（可能仍在启动，或 ROS_DOMAIN_ID 不一致）"
            issue "容器内未发现 ROS 2 节点"
        fi
        topics="$(runtime_exec_ros ros2 topic list 2>/dev/null || true)"
        if [ -z "${topics}" ]; then
            topics="$(runtime_exec_ros env ROS_LOCALHOST_ONLY=1 ros2 topic list 2>/dev/null || true)"
        fi
        if [ -n "${topics}" ]; then
            row "话题数" "$(printf '%s\n' "${topics}" | grep -c .)"
            printf '%s\n' "${topics}" | grep -E '^(/robot|/rosout)' | sed 's/^/  - /' || true
        fi
    fi
else
    if [ "${SHORT}" -eq 0 ]; then row "说明" "机器人未运行（scripts/start.sh 启动）"; fi
fi

# ------------------------------------------------------------------ 磁盘
if [ "${SHORT}" -eq 0 ]; then
    log_step "磁盘占用"
    row "仓库" "$(du -sh "${REPO_ROOT}" 2>/dev/null | awk '{print $1}')"
    row "ros2_ws" "$(du -sh "${ROS2_WS}" 2>/dev/null | awk '{print $1}')"
    row "日志" "$(du -sh "${LOG_DIR}" 2>/dev/null | awk '{print $1}' || echo 0)"
    row "可用空间" "$(df -h "${REPO_ROOT}" | awk 'NR==2 {print $4" / "$2}')"
fi

# ------------------------------------------------------------------ 结论
echo
if [ "${ISSUES}" -eq 0 ]; then
    if [ "${state}" = "running" ]; then
        log_ok "状态正常：机器人正在运行"
    else
        log_ok "状态正常：环境就绪，机器人未运行"
    fi
    exit 0
else
    log_warn "发现 ${ISSUES} 个问题，请按上方提示处理"
    exit 1
fi
