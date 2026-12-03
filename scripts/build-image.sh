#!/usr/bin/env bash
# =============================================================================
# 构建镜像脚本
# -----------------------------------------------------------------------------
# 用法：
#   scripts/build-image.sh                  # 构建 dev + runtime（当前平台）
#   scripts/build-image.sh --dev            # 只构建开发镜像
#   scripts/build-image.sh --runtime        # 只构建运行镜像
#   scripts/build-image.sh --platform linux/arm64   # 指定平台（交叉构建用于验证）
#   scripts/build-image.sh --no-cache       # 强制全量重建（依赖变更后使用）
#
# 说明：
#   * 默认平台由宿主架构推导（amd64/aarch64 → linux/amd64、linux/arm64）；
#   * 不做交叉编译：树莓派上应当本地构建 arm64 镜像，避免仿真环境产物混入部署。
# =============================================================================
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=lib/common.sh
source "${SCRIPT_DIR}/lib/common.sh"

usage() {
    sed -n '2,20p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
}

BUILD_DEV=0
BUILD_RUNTIME=0
PLATFORM=""
NO_CACHE=0

while [ $# -gt 0 ]; do
    case "$1" in
        --dev)        BUILD_DEV=1; shift ;;
        --runtime)    BUILD_RUNTIME=1; shift ;;
        --all)        BUILD_DEV=1; BUILD_RUNTIME=1; shift ;;
        --platform)   PLATFORM="${2:?--platform 需要参数，如 linux/arm64}"; shift 2 ;;
        --no-cache)   NO_CACHE=1; shift ;;
        -h|--help)    usage; exit 0 ;;
        *)            die "未知参数：$1（使用 --help 查看用法）" ;;
    esac
done

if [ "${BUILD_DEV}" -eq 0 ] && [ "${BUILD_RUNTIME}" -eq 0 ]; then
    BUILD_DEV=1
    BUILD_RUNTIME=1
fi

ensure_docker
load_env

if [ -z "${PLATFORM}" ]; then
    case "$(host_arch)" in
        amd64) PLATFORM="linux/amd64" ;;
        arm64) PLATFORM="linux/arm64" ;;
        *)     PLATFORM="linux/$(host_arch)" ;;
    esac
fi

log_step "镜像构建计划"
log_info "仓库根目录：${REPO_ROOT}"
log_info "目标平台：${PLATFORM}"
log_info "开发镜像：${DEV_IMAGE}（构建 ${BUILD_DEV}）"
log_info "运行镜像：${RUNTIME_IMAGE}（构建 ${BUILD_RUNTIME}）"

info_json="$(docker info --format '{{.OSType}}/{{.Architecture}}' 2>/dev/null || echo unknown)"
log_info "Docker 引擎：${info_json}"

CACHE_ARGS=()
if [ "${NO_CACHE}" -eq 1 ]; then
    CACHE_ARGS+=(--no-cache)
    log_warn "已启用 --no-cache：将重新执行所有构建层，耗时较长"
fi

build_one() {
    local target="$1" tag="$2" start_ts end_ts
    log_step "构建 ${target} 阶段 → ${tag}"
    start_ts="$(date +%s)"
    docker build \
        --platform "${PLATFORM}" \
        --progress=plain \
        --file "${REPO_ROOT}/docker/Dockerfile" \
        --target "${target}" \
        --tag "${tag}" \
        "${CACHE_ARGS[@]}" \
        "${REPO_ROOT}"
    end_ts="$(date +%s)"
    log_ok "${tag} 构建完成（$((end_ts - start_ts))s，架构 $(image_arch "${tag}")）"
}

if [ "${BUILD_DEV}" -eq 1 ]; then
    build_one dev "${DEV_IMAGE}"
fi
if [ "${BUILD_RUNTIME}" -eq 1 ]; then
    build_one runtime "${RUNTIME_IMAGE}"
fi

log_step "镜像构建结果"
docker images --filter "reference=${IMAGE_NAME}" --format 'table {{.Repository}}:{{.Tag}}\t{{.ID}}\t{{.Size}}\t{{.CreatedSince}}' || true
log_ok "全部完成。下一步：scripts/build.sh 编译工作空间，或 scripts/start.sh 启动系统。"
