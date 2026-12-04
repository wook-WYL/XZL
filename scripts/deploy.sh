#!/usr/bin/env bash
# =============================================================================
# 一键部署（树莓派端主用）：拉取代码 → 容器内编译 → 原子切换 → 重启 → 自检 → 失败回滚
# -----------------------------------------------------------------------------
# 用法：
#   scripts/deploy.sh                 # 标准部署（交互确认）
#   scripts/deploy.sh --yes           # 无人值守部署（确认项自动通过）
#   scripts/deploy.sh --skip-smoke    # 跳过自检（不推荐，仅用于现场急救）
#   scripts/deploy.sh --force         # 代码无变化也强制重新编译并重启
#   scripts/deploy.sh --branch dev    # 指定分支
#   scripts/deploy.sh --rollback      # 回滚到上一版本（使用 install.previous）
#
# 安全设计（对应实施要求"不能在未确认的情况下覆盖正在运行的机器人程序"）：
#   1. 工作区有未提交改动 → 拒绝部署（--stash 可自动暂存）；
#   2. 本地与远端分叉（无法快进）→ 拒绝部署，提示人工处理；
#   3. 机器人正在运行 → 必须人工确认（--yes 跳过）；
#   4. 编译在 install.staging 中进行，编译失败绝不触碰正在运行的 install；
#   5. 切换后健康检查或自检失败 → 自动回滚到 install.previous 并重启；
#   6. 全程写日志到 logs/deploy-*.log，便于事后追溯。
# =============================================================================
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=lib/common.sh
source "${SCRIPT_DIR}/lib/common.sh"

usage() {
    sed -n '2,26p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
}

REMOTE="origin"
BRANCH=""
NO_PULL=0
SKIP_SMOKE=0
FORCE=0
STASH=0
MODE="deploy"
HEALTH_TIMEOUT=90
FETCH_RETRIES=3
BUNDLE_FILE=""

while [ $# -gt 0 ]; do
    case "$1" in
        --yes|-y)      ASSUME_YES=1; shift ;;
        --branch)      BRANCH="${2:?--branch 需要分支名}"; shift 2 ;;
        --remote)      REMOTE="${2:?--remote 需要远端名}"; shift 2 ;;
        --no-pull)     NO_PULL=1; shift ;;
        --bundle)      BUNDLE_FILE="${2:?--bundle 需要 bundle 文件路径}"; shift 2 ;;
        --skip-smoke)  SKIP_SMOKE=1; shift ;;
        --force)       FORCE=1; shift ;;
        --stash)       STASH=1; shift ;;
        --retries)     FETCH_RETRIES="${2:?--retries 需要次数}"; shift 2 ;;
        --rollback)    MODE="rollback"; shift ;;
        --timeout)     HEALTH_TIMEOUT="${2:?--timeout 需要秒数}"; shift 2 ;;
        -h|--help)     usage; exit 0 ;;
        *)             die "未知参数：$1（使用 --help 查看用法）" ;;
    esac
done
export ASSUME_YES

ensure_docker
load_env
ensure_log_dir
acquire_lock "deploy"

mkdir -p "${LOG_DIR}"
DEPLOY_LOG="${LOG_DIR}/deploy-$(date +%Y%m%d-%H%M%S).log"
# 同时输出到终端与日志文件（后续所有输出都会被记录）
exec > >(tee -a "${DEPLOY_LOG}") 2>&1
# 只保留最近 10 份部署日志
ls -1t "${LOG_DIR}"/deploy-*.log 2>/dev/null | tail -n +11 | xargs -r rm -f

# ----------------------------------------------------------------------------- 异常退出保护
# 安装目录切换是两次 rename：install → install.previous，再 staging → install。
# 若进程在这两步之间被 Ctrl-C / kill，install 会短暂缺失。此 trap 负责自动还原，
# 保证"任何异常退出都不会让机器人处于无版本可运行的状态"。
cleanup_on_exit() {
    if [ ! -d "${ROS2_WS}/install" ] && [ -d "${ROS2_WS}/install.previous" ]; then
        mv "${ROS2_WS}/install.previous" "${ROS2_WS}/install"
        log_warn "检测到 install 目录缺失，已自动从 install.previous 还原（异常退出保护）"
    fi
}
trap cleanup_on_exit EXIT INT TERM

log_step "机器人部署开始"
log_info "时间：$(date '+%Y-%m-%d %H:%M:%S')"
log_info "仓库：${REPO_ROOT}"
log_info "分支：${BRANCH:-$(git_branch)}  远端：${REMOTE}"
log_info "架构：$(host_arch_raw)（归一化 $(host_arch)）"
log_info "部署日志：${DEPLOY_LOG}"

# ----------------------------------------------------------------------------- 工具函数
swap_install_back() {
    # 用 install.previous 回滚（调用前 install 应存在）
    rm -rf "${ROS2_WS}/install.failed"
    if [ -d "${ROS2_WS}/install" ]; then
        mv "${ROS2_WS}/install" "${ROS2_WS}/install.failed"
    fi
    mv "${ROS2_WS}/install.previous" "${ROS2_WS}/install"
}

restart_runtime() {
    local timeout="$1"
    log_info "重启运行容器 ..."
    if ! image_exists "${RUNTIME_IMAGE}"; then
        "${SCRIPT_DIR}/build-image.sh" --runtime
    fi
    compose_runtime up -d --force-recreate --no-build runtime
    if wait_for_health "${RUNTIME_CONTAINER}" "${timeout}"; then
        log_ok "容器已重启并通过健康检查"
        return 0
    fi
    log_error "容器重启后健康检查未通过（最近 30 行日志）"
    compose_runtime logs --tail 30 runtime || true
    return 1
}

rollback_and_fail() {
    local reason="$1"
    log_error "部署失败：${reason}"
    if [ -d "${ROS2_WS}/install.previous" ]; then
        log_warn "开始自动回滚到上一版本 ..."
        swap_install_back
        if restart_runtime "${HEALTH_TIMEOUT}"; then
            log_warn "已回滚到上一版本，机器人恢复运行；失败产物保留在 install.failed 供分析"
            # 回滚后做一次功能复核：确认"回滚"不只是容器起来了，而是旧版本功能确实可用。
            # 注意：部署使用复制式 install，因此 install.previous 中的代码与配置都是快照，
            #       回滚后自检应恢复到旧版本行为。
            if [ "${SKIP_SMOKE}" -ne 1 ]; then
                log_info "回滚后功能复核 ..."
                if "${SCRIPT_DIR}/smoke-test.sh" >/dev/null 2>&1; then
                    log_warn "回滚后自检通过：旧版本功能正常"
                else
                    log_error "回滚后自检仍未通过，需人工介入：scripts/status.sh / scripts/logs.sh"
                fi
            fi
        else
            log_error "回滚后仍不健康，需要人工介入：scripts/status.sh / scripts/logs.sh"
        fi
    else
        log_error "没有可回滚的上一版本（install.previous 不存在），需人工处理"
    fi
    log_error "完整日志：${DEPLOY_LOG}"
    exit 1
}

# ----------------------------------------------------------------------------- 回滚模式
if [ "${MODE}" = "rollback" ]; then    log_step "回滚模式"
    if [ ! -d "${ROS2_WS}/install.previous" ]; then
        die "没有可回滚的版本（${ROS2_WS}/install.previous 不存在）"
    fi
    if container_running "${RUNTIME_CONTAINER}"; then
        confirm "将回滚到上一版本并重启机器人，当前版本会被保留为 install.failed。确认？" \
            || die "已取消回滚"
    fi
    swap_install_back
    restart_runtime "${HEALTH_TIMEOUT}" || rollback_and_fail "回滚后健康检查失败"
    log_ok "回滚完成"
    exit 0
fi

# ----------------------------------------------------------------------------- 0. 前置检查
log_step "0/6 前置检查"
git_is_repo || die "当前目录不是 Git 仓库，无法部署"

if [ -z "${BRANCH}" ]; then
    BRANCH="$(git_branch)"
fi
if [ "${BRANCH}" = "HEAD" ]; then
    die "当前处于 detached HEAD 状态，请先切换到具体分支（git switch <branch>）"
fi

DIRTY="$(git_dirty_lines)"
if [ -n "${DIRTY}" ]; then
    printf '%s\n' "${DIRTY}" | sed 's/^/    /'
    if [ "${STASH}" -eq 1 ]; then
        log_warn "检测到未提交改动，按 --stash 自动暂存 ..."
        git -C "${REPO_ROOT}" stash push -u -m "deploy-auto-$(date +%s)"
        log_ok "已暂存，可用 'git stash list' 找回"
    else
        die "工作区存在未提交改动，拒绝部署（避免覆盖现场修改）。
      处理方式：①提交改动：git add -A && git commit -m '...'；②或临时暂存：scripts/deploy.sh --stash"
    fi
fi

BEFORE_SHA="$(git rev-parse HEAD)"
log_info "当前提交：${BEFORE_SHA:0:8} $(git log -1 --format=%s | cut -c1-50)"

# ---- 上次部署的异常残留自愈 ----
if [ -d "${ROS2_WS}/install.staging" ]; then
    log_warn "发现上次部署残留的 install.staging（部署可能被中断），先清理"
    rm -rf "${ROS2_WS}/install.staging"
fi
if [ ! -d "${ROS2_WS}/install" ] && [ -d "${ROS2_WS}/install.previous" ]; then
    log_warn "install 缺失但存在 install.previous（上次部署异常退出），自动还原上一版本"
    mv "${ROS2_WS}/install.previous" "${ROS2_WS}/install"
fi
if [ -d "${ROS2_WS}/install" ] && [ ! -f "${ROS2_WS}/install/setup.bash" ]; then
    log_warn "现有 install 目录不完整（缺 setup.bash）"
fi

# ----------------------------------------------------------------------------- 1. 拉取代码
log_step "1/6 拉取代码"
TARGET_SHA=""
if [ "${NO_PULL}" -eq 1 ]; then
    log_warn "按 --no-pull 跳过代码同步，直接使用本地代码"
elif [ -n "${BUNDLE_FILE}" ]; then
    # 离线同步：树莓派访问 GitHub 不稳定时，用开发机生成的 git bundle 经局域网传输。
    # 生成方式（开发机）：git bundle create xzl.bundle main
    [ -f "${BUNDLE_FILE}" ] || die "bundle 文件不存在：${BUNDLE_FILE}"
    log_info "校验并读取 bundle：${BUNDLE_FILE}"
    git -C "${REPO_ROOT}" bundle verify "${BUNDLE_FILE}" >/dev/null 2>&1 \
        || die "bundle 校验失败（文件损坏，或与本地仓库没有共同历史）"
    git -C "${REPO_ROOT}" fetch "${BUNDLE_FILE}" "${BRANCH}" >/dev/null 2>&1 \
        || die "从 bundle 取 ${BRANCH} 失败：${BUNDLE_FILE}"
    TARGET_SHA="$(git -C "${REPO_ROOT}" rev-parse FETCH_HEAD)"
    log_ok "已从 bundle 取得 ${BRANCH}：${TARGET_SHA:0:8}"
else
    if ! git -C "${REPO_ROOT}" remote get-url "${REMOTE}" >/dev/null 2>&1; then
        die "远端 ${REMOTE} 未配置。请先执行：git remote add origin <仓库地址>"
    fi
    log_info "git fetch ${REMOTE} ${BRANCH}（最多尝试 ${FETCH_RETRIES} 次）..."
    FETCH_OK=0
    attempt=1
    while [ "${attempt}" -le "${FETCH_RETRIES}" ]; do
        # 低速率阈值：避免在"能连上但几乎没速度"的网络下无限等待
        if git -C "${REPO_ROOT}" -c http.lowSpeedLimit=1000 -c http.lowSpeedTime=30 \
                fetch --prune "${REMOTE}" "${BRANCH}"; then
            FETCH_OK=1
            break
        fi
        log_warn "第 ${attempt}/${FETCH_RETRIES} 次拉取失败"
        attempt=$((attempt + 1))
        [ "${attempt}" -le "${FETCH_RETRIES}" ] && sleep 5
    done
    if [ "${FETCH_OK}" -ne 1 ]; then
        die "拉取远端失败（重试 ${FETCH_RETRIES} 次仍不通）。常见原因：国内网络访问 GitHub 不稳定。
      处理方式：①稍后重试；②开发机 git bundle 后用 --bundle 走局域网；
                ③现场无网络时用 --no-pull 部署本地已提交代码。"
    fi
    TARGET_SHA="$(git -C "${REPO_ROOT}" rev-parse "${REMOTE}/${BRANCH}")"
fi

if [ -n "${TARGET_SHA}" ]; then
    LOCAL_SHA="$(git -C "${REPO_ROOT}" rev-parse HEAD)"
    if [ "${LOCAL_SHA}" = "${TARGET_SHA}" ]; then
        log_info "本地已与目标提交一致：${LOCAL_SHA:0:8}"
    else
        if ! git -C "${REPO_ROOT}" merge-base --is-ancestor "${LOCAL_SHA}" "${TARGET_SHA}"; then
            die "本地分支与目标提交分叉（存在本地独有提交或历史不一致），拒绝自动合并以免覆盖现场代码。
      处理方式：人工执行 git status / git log 对比后手动 merge/rebase。"
        fi
        log_info "快进合并到 ${TARGET_SHA:0:8} ..."
        git -C "${REPO_ROOT}" merge --ff-only "${TARGET_SHA}"
        log_ok "代码已更新：${LOCAL_SHA:0:8} → ${TARGET_SHA:0:8}"
    fi
fi

AFTER_SHA="$(git rev-parse HEAD)"
CHANGED=1
if [ "${BEFORE_SHA}" = "${AFTER_SHA}" ]; then
    CHANGED=0
fi

if [ "${CHANGED}" -eq 0 ] && [ "${FORCE}" -ne 1 ] && [ -f "${ROS2_WS}/install/setup.bash" ]; then
    log_ok "代码无变化且已有编译产物，无需部署（--force 可强制重新编译并重启）"
    exit 0
fi

# ----------------------------------------------------------------------------- 2. 运行保护
log_step "2/6 运行状态保护"
if container_running "${RUNTIME_CONTAINER}"; then
    log_warn "机器人当前正在运行，部署将编译新版本并重启容器（会中断当前任务）"
    confirm "确认现在部署并重启机器人？" || die "已取消部署，正在运行的程序未受影响"
else
    log_info "机器人当前未运行，可安全部署"
fi

# ----------------------------------------------------------------------------- 3. 编译（隔离目录）
log_step "3/6 编译新版本（隔离到 install.staging）"
# 注意：必须同时切换 build 目录。
#   实测教训：只传 --install-base 时，CMake 缓存里仍是上一次的 CMAKE_INSTALL_PREFIX，
#   ament 的 symlink-install 会把符号链接继续指向旧 install/，导致 staging 目录
#   只有空壳；切换后运行期出现 "Package 'robot_bringup' not found" 与断链。
#   使用独立 build.staging 可强制重新 configure，代价是每次部署全量编译（本项目可接受）。
rm -rf "${ROS2_WS}/install.staging" "${ROS2_WS}/build.staging"
START_TS="$(date +%s)"
mapfile -t DEPLOY_USER_ARGS < <(build_user_args)
set +e
compose_runtime run --rm --no-deps -T "${DEPLOY_USER_ARGS[@]}" builder \
    bash /workspace/scripts/lib/build_in_container.sh \
        --copy-install --build-base build.staging --install-base install.staging
BUILD_RC=$?
set -e
DURATION=$(( $(date +%s) - START_TS ))

if [ "${BUILD_RC}" -ne 0 ]; then
    rm -rf "${ROS2_WS}/install.staging" "${ROS2_WS}/build.staging"
    die "编译失败（退出码 ${BUILD_RC}，耗时 ${DURATION}s）。正在运行的版本未受影响。
      排查：查看上方 colcon 输出；必要时 scripts/build.sh --clean 后重试。"
fi
[ -f "${ROS2_WS}/install.staging/setup.bash" ] \
    || die "编译返回成功但未生成 install.staging/setup.bash，产物不完整，已中止部署"

# 产物完整性校验：staging 中的包数必须不小于源码中的包数，
# 防止"编译成功但产物缺包"的情况被切换到生产目录（历史故障：符号链接指错前缀）。
EXPECTED_PKGS="$(find "${ROS2_WS}/src" -mindepth 2 -maxdepth 3 -name package.xml 2>/dev/null | wc -l | tr -d ' ')"
ACTUAL_PKGS="$(find "${ROS2_WS}/install.staging" -maxdepth 1 -mindepth 1 -type d 2>/dev/null | wc -l | tr -d ' ')"
log_info "产物包数：${ACTUAL_PKGS} / 源码包数：${EXPECTED_PKGS}"
if [ "${ACTUAL_PKGS}" -lt "${EXPECTED_PKGS}" ]; then
    rm -rf "${ROS2_WS}/install.staging" "${ROS2_WS}/build.staging"
    die "staging 产物包数 ${ACTUAL_PKGS} 少于源码包数 ${EXPECTED_PKGS}，判定产物不完整，已中止部署（运行版本未受影响）。"
fi
log_ok "编译完成（${DURATION}s），产物完整"

# ----------------------------------------------------------------------------- 4. 原子切换
log_step "4/6 切换安装目录"
rm -rf "${ROS2_WS}/install.previous"
if [ -d "${ROS2_WS}/install" ]; then
    mv "${ROS2_WS}/install" "${ROS2_WS}/install.previous"
    log_info "旧版本已备份为 install.previous（回滚用）"
fi
mv "${ROS2_WS}/install.staging" "${ROS2_WS}/install"
log_ok "新版本已就位：install（提交 ${AFTER_SHA:0:8}）"

# ----------------------------------------------------------------------------- 5. 重启
log_step "5/6 重启机器人"
restart_runtime "${HEALTH_TIMEOUT}" || rollback_and_fail "重启后健康检查失败"

# ----------------------------------------------------------------------------- 6. 自检
log_step "6/6 部署后自检"
if [ "${SKIP_SMOKE}" -eq 1 ]; then
    log_warn "按 --skip-smoke 跳过链路自检（无法确认功能正常，请人工验证）"
else
    if ! "${SCRIPT_DIR}/smoke-test.sh"; then
        rollback_and_fail "部署后自检未通过"
    fi
fi

log_step "部署成功"
log_info "版本：${AFTER_SHA:0:8} $(git log -1 --format=%s | cut -c1-50)"
log_info "回滚命令：scripts/deploy.sh --rollback"
log_info "日志文件：${DEPLOY_LOG}"
log_ok "机器人已运行新版本。"
