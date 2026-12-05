#!/usr/bin/env bash
# shellcheck disable=SC2034  # 路径/容器名等变量供 source 本文件的其他脚本使用
# =============================================================================
# 公共函数库 —— 所有运维脚本 source 本文件
# 提供：日志输出、仓库路径、环境变量加载、Docker/Compose 调用封装、
#       架构校验（禁止跨架构复用构建产物）、并发锁、人工确认。
#
# 设计原则：
#   1. 只做"基础设施"，不含具体业务流程；
#   2. 所有失败都必须给出可操作的中文提示，不允许静默失败；
#   3. 脚本运行在 Linux 宿主（WSL2 Ubuntu 22.04 或树莓派），Windows 侧通过 WSL 调用。
# =============================================================================

set -euo pipefail

# ----------------------------------------------------------------------------- 路径
_COMMON_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "${_COMMON_DIR}/../.." && pwd)"
COMPOSE_RUNTIME="${REPO_ROOT}/docker/docker-compose.yml"
COMPOSE_DEV="${REPO_ROOT}/docker/docker-compose.dev.yml"
ENV_FILE="${REPO_ROOT}/docker/.env"
ROS2_WS="${REPO_ROOT}/ros2_ws"
LOG_DIR="${REPO_ROOT}/logs"
ARCH_MARKER="${ROS2_WS}/.build-arch"
META_FILE="${ROS2_WS}/.build-meta.json"
RUNTIME_CONTAINER="robot-ros2-runtime"
DEV_CONTAINER="robot-ros2-dev"
BUILDER_CONTAINER="robot-ros2-builder"

# ----------------------------------------------------------------------------- 颜色/日志
if [ -t 1 ] && [ "${NO_COLOR:-}" = "" ]; then
    C_RED=$'\033[31m'; C_GREEN=$'\033[32m'; C_YELLOW=$'\033[33m'
    C_BLUE=$'\033[34m'; C_BOLD=$'\033[1m'; C_RESET=$'\033[0m'
else
    C_RED=''; C_GREEN=''; C_YELLOW=''; C_BLUE=''; C_BOLD=''; C_RESET=''
fi

log_info()  { printf '%s[信息]%s %s\n' "${C_BLUE}"   "${C_RESET}" "$*"; }
log_ok()    { printf '%s[成功]%s %s\n' "${C_GREEN}"  "${C_RESET}" "$*"; }
log_warn()  { printf '%s[警告]%s %s\n' "${C_YELLOW}" "${C_RESET}" "$*" >&2; }
log_error() { printf '%s[错误]%s %s\n' "${C_RED}"    "${C_RESET}" "$*" >&2; }
log_step()  { printf '\n%s==> %s%s\n' "${C_BOLD}" "$*" "${C_RESET}"; }

die() { log_error "$*"; exit 1; }

# ----------------------------------------------------------------------------- 日志目录
# 保证日志目录可写。
# 背景（真机踩坑）：compose 里 `../logs:/var/log/robot` 的宿主目录若不存在，
# 会由 Docker 守护进程创建成 root:root，普通用户在 Linux 宿主上无法写入，
# 导致 deploy.sh 的 tee 直接失败（Windows 的 9p 挂载不受影响，所以开发机上看不出来）。
ensure_log_dir() {
    mkdir -p "${LOG_DIR}" 2>/dev/null || true
    if [ -w "${LOG_DIR}" ]; then
        return 0
    fi
    local fallback="${HOME}/.robot-logs"
    mkdir -p "${fallback}"
    log_warn "日志目录 ${LOG_DIR} 不可写（通常是被 Docker 以 root 属主创建）"
    log_warn "已临时改用 ${fallback}"
    log_warn "修复方法：sudo chown -R $(id -u):$(id -g) '${LOG_DIR}'"
    LOG_DIR="${fallback}"
    export LOG_DIR
}

# ----------------------------------------------------------------------------- 环境变量
# 解析 docker/.env（仅 KEY=VALUE，忽略注释与空行），不执行任何 shell 代码
load_env() {
    if [ -f "${ENV_FILE}" ]; then
        while IFS= read -r line || [ -n "${line}" ]; do
            line="${line%$'\r'}"
            case "${line}" in
                ''|'#'*) continue ;;
            esac
            case "${line}" in
                *=*) ;;
                *) continue ;;
            esac
            local key="${line%%=*}"
            local value="${line#*=}"
            key="$(printf '%s' "${key}" | tr -d '[:space:]')"
            [ -n "${key}" ] || continue
            value="${value#\"}"; value="${value%\"}"
            value="${value#\'}"; value="${value%\'}"
            export "${key}=${value}"
        done < "${ENV_FILE}"
    fi

    IMAGE_NAME="${IMAGE_NAME:-robot-ros2}"
    TAG_PREFIX="${TAG_PREFIX:-humble}"
    DEV_IMAGE="${IMAGE_NAME}:${TAG_PREFIX}-dev"
    RUNTIME_IMAGE="${IMAGE_NAME}:${TAG_PREFIX}-runtime"
    ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-30}"
    # 真机栈节点数取决于硬件/SDK 在线情况，默认 0 = 健康检查只校验 ros2 CLI 可用
    ROBOT_EXPECT_NODES="${ROBOT_EXPECT_NODES:-0}"
    export IMAGE_NAME TAG_PREFIX DEV_IMAGE RUNTIME_IMAGE ROS_DOMAIN_ID ROBOT_EXPECT_NODES
}

# ----------------------------------------------------------------------------- Docker
# 检测 docker CLI 与守护进程。
# 兼容场景：Docker Desktop 未在 WSL 发行版中启用 "WSL integration" 时，
#           回退到 Docker Desktop 自带的 cli-tools 与共享 socket。
ensure_docker() {
    local wsl_bin="/mnt/wsl/docker-desktop/cli-tools/usr/bin/docker"
    local wsl_sock="unix:///mnt/wsl/docker-desktop/shared-sockets/guest-services/docker.proxy.sock"

    if ! docker info >/dev/null 2>&1; then
        if [ -x "${wsl_bin}" ]; then
            log_warn "当前 docker CLI 无法连接守护进程，尝试使用 Docker Desktop 的 WSL 直连通道"
            export PATH="/mnt/wsl/docker-desktop/cli-tools/usr/bin:${PATH}"
            export DOCKER_HOST="${DOCKER_HOST:-${wsl_sock}}"
        fi
    fi

    command -v docker >/dev/null 2>&1 \
        || die "未找到 docker 命令。请安装 Docker（Windows 用 Docker Desktop；树莓派用 Docker Engine）。"

    if ! docker info >/dev/null 2>&1; then
        die "Docker 守护进程不可用。请确认：①Docker Desktop/Docker Engine 已启动；②当前用户有权访问 docker（可执行 'docker info' 自检）。"
    fi

    if ! docker compose version >/dev/null 2>&1; then
        die "缺少 docker compose 插件（v2）。请升级 Docker 或安装 docker-compose-plugin。"
    fi
}

# Compose 封装：统一项目目录、文件与环境变量文件
compose_runtime() {
    local args=(--project-directory "${REPO_ROOT}/docker" -f "${COMPOSE_RUNTIME}")
    if [ -f "${ENV_FILE}" ]; then
        args+=(--env-file "${ENV_FILE}")
    fi
    docker compose "${args[@]}" "$@"
}

compose_dev() {
    local args=(--project-directory "${REPO_ROOT}/docker" -f "${COMPOSE_DEV}")
    if [ -f "${ENV_FILE}" ]; then
        args+=(--env-file "${ENV_FILE}")
    fi
    docker compose "${args[@]}" "$@"
}

container_exists() {
    docker inspect "$1" >/dev/null 2>&1
}

container_state() {
    docker inspect -f '{{.State.Status}}' "$1" 2>/dev/null || echo "absent"
}

container_health() {
    docker inspect -f '{{if .State.Health}}{{.State.Health.Status}}{{else}}none{{end}}' "$1" 2>/dev/null || echo "absent"
}

container_running() {
    [ "$(container_state "$1")" = "running" ]
}

# 在运行容器内执行命令，并保证 ROS 2 环境已加载。
#
# 为什么需要它：`docker exec` 使用的是容器"配置里的环境变量"，而不是 PID 1
# 在运行时通过 source 修改后的环境；`bash -lc` 也不会加载 ~/.bashrc。
# 因此直接 `docker exec ... ros2 node list` 会报 "ros2: command not found"。
runtime_exec_ros() {
    compose_runtime exec -T runtime bash -c '
        if [ -f "/opt/ros/${ROS_DISTRO}/setup.bash" ]; then
            . "/opt/ros/${ROS_DISTRO}/setup.bash"
        fi
        if [ -f "${ROS2_WS}/install/setup.bash" ]; then
            . "${ROS2_WS}/install/setup.bash"
        fi
        exec "$@"
    ' _ "$@"
}

image_exists() {
    docker image inspect "$1" >/dev/null 2>&1
}

image_arch() {
    docker image inspect "$1" --format '{{.Architecture}}' 2>/dev/null || true
}

# ----------------------------------------------------------------------------- 平台差异
# 是否运行在 Windows 宿主的 WSL2 中（Docker Desktop 场景）
is_windows_host() {
    [ -r /proc/version ] && grep -qi microsoft /proc/version 2>/dev/null
}

# 构建容器需要追加的用户参数。
#
# 背景（实测结论，见 docs/03_跨平台构建指南.md）：
#   Docker Desktop 在 Windows 上把 D:\ 以 9p 挂载进容器，所有文件被映射成
#   root:root 且权限 777，普通用户执行 chmod 会返回 EPERM。
#   CMake 的 configure_file 内部必然调用 chmod，因此在 Windows 绑定挂载上
#   以普通用户编译 ROS 2 包会 100% 失败（Operation not permitted）。
#   以 root 编译可绕过（9p 对 root 的 chmod 返回成功），且不影响宿主文件归属。
#
# 树莓派等 Linux 宿主为原生文件系统，保持默认非 root 用户，产物属主正确，
# 不需要也不应该用 root 编译。
build_user_args() {
    if is_windows_host; then
        printf '%s\n' "--user" "0:0"
    fi
}

# ----------------------------------------------------------------------------- 架构校验
host_arch_raw() { uname -m; }
normalize_arch() {
    case "$1" in
        x86_64|amd64)   echo "amd64" ;;
        aarch64|arm64)  echo "arm64" ;;
        armv7l|armhf)   echo "armhf" ;;
        *)              echo "$1" ;;
    esac
}

host_arch() { normalize_arch "$(host_arch_raw)"; }

built_arch() {
    if [ -f "${ARCH_MARKER}" ]; then
        tr -d '[:space:]' < "${ARCH_MARKER}"
    else
        echo ""
    fi
}

# 禁止跨架构复用 build/install/log：产物由具体架构编译，混用会在运行期崩溃或链接失败
assert_arch_consistent() {
    local current built
    current="$(host_arch)"
    built="$(built_arch)"
    if [ -z "${built}" ]; then
        return 0
    fi
    if [ "${built}" != "${current}" ]; then
        die "构建产物架构不匹配：现有产物为 ${built}，当前环境为 ${current}。
      禁止跨架构复用 build/install/log（会在运行期出现链接错误或直接崩溃）。
      处理方式：执行 scripts/build.sh --clean 在本机重新编译。"
    fi
}

# ----------------------------------------------------------------------------- 并发锁
LOCK_FILE=""
acquire_lock() {
    local name="$1"
    mkdir -p "${REPO_ROOT}/.run"
    LOCK_FILE="${REPO_ROOT}/.run/${name}.lock"
    if command -v flock >/dev/null 2>&1; then
        exec 200>"${LOCK_FILE}"
        if ! flock -n 200; then
            die "另一个 ${name} 操作正在执行（锁：${LOCK_FILE}），请等待其结束或排查残留进程。"
        fi
        printf '%s\n' "$$" >&200
    else
        log_warn "系统缺少 flock，跳过 ${name} 的并发保护（建议安装 util-linux）"
    fi
}

# ----------------------------------------------------------------------------- 人工确认
# ASSUME_YES=1 或 --yes 时跳过交互；非交互环境（无 TTY）默认拒绝执行危险操作
ASSUME_YES="${ASSUME_YES:-0}"
confirm() {
    local prompt="$1"
    if [ "${ASSUME_YES}" = "1" ]; then
        log_info "已按 --yes 自动确认：${prompt}"
        return 0
    fi
    if [ ! -t 0 ]; then
        die "当前为非交互环境，需要显式确认：${prompt}；如确认请加 --yes 参数。"
    fi
    local answer
    read -r -p "${C_YELLOW}${prompt}${C_RESET} [y/N] " answer
    case "${answer}" in
        y|Y|yes|YES) return 0 ;;
        *) return 1 ;;
    esac
}

# ----------------------------------------------------------------------------- Git
git_branch() {
    git -C "${REPO_ROOT}" rev-parse --abbrev-ref HEAD 2>/dev/null || echo "unknown"
}

git_commit() {
    git -C "${REPO_ROOT}" rev-parse --short HEAD 2>/dev/null || echo "unknown"
}

git_dirty_lines() {
    git -C "${REPO_ROOT}" status --porcelain 2>/dev/null || true
}

git_is_repo() {
    git -C "${REPO_ROOT}" rev-parse --git-dir >/dev/null 2>&1
}

# ----------------------------------------------------------------------------- 等待健康
# 等待容器健康检查通过；超时返回非 0
wait_for_health() {
    local container="$1" timeout="${2:-90}" waited=0
    while [ "${waited}" -lt "${timeout}" ]; do
        local status
        status="$(container_health "${container}")"
        case "${status}" in
            healthy) return 0 ;;
            unhealthy)
                return 1 ;;
        esac
        sleep 2
        waited=$((waited + 2))
    done
    return 1
}
