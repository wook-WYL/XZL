#!/usr/bin/env bash
# =============================================================================
# 镜像离线传输（弱网/无外网时的跨机分发）
# -----------------------------------------------------------------------------
# 背景：
#   树莓派在国内网络下拉取 ROS 基础镜像可能只有 0.1~0.3 MB/s（实测），
#   一次完整镜像构建的网络耗时可达 1 小时以上。
#   本脚本把开发机上已构建好的**同架构**镜像打包，经局域网传输到目标机导入。
#
# 重要：这不是"跨架构复用构建产物"。
#   - 镜像本身必须是目标机架构（导出时校验，导入时再校验）；
#   - 代码（ros2_ws）仍由目标机本地 colcon build，不会随镜像搬运。
#
# 用法：
#   源机（开发机）：
#     scripts/image-transfer.sh export --role runtime --platform linux/arm64 --out ./images
#     scripts/image-transfer.sh export --role dev     --platform linux/arm64 --out ./images
#   目标机（树莓派）：
#     scripts/image-transfer.sh import --in ./images
#
# 说明：
#   * 导出的文件名形如 robot-ros2-runtime-arm64.tar，导入时自动重命名为
#     ${IMAGE_NAME}:${TAG_PREFIX}-runtime（与 compose/脚本使用的规范标签一致）；
#   * 不做压缩：局域网带宽通常远高于压缩速度收益；如需压缩请手工 gzip。
# =============================================================================
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=lib/common.sh
source "${SCRIPT_DIR}/lib/common.sh"

usage() {
    sed -n '2,30p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
}

MODE="${1:-}"
shift || true

ROLE=""
PLATFORM=""
OUT_DIR=""
IN_DIR=""

while [ $# -gt 0 ]; do
    case "$1" in
        --role)      ROLE="${2:?--role 需要 dev 或 runtime}"; shift 2 ;;
        --platform)  PLATFORM="${2:?--platform 需要值，如 linux/arm64}"; shift 2 ;;
        --out)       OUT_DIR="${2:?--out 需要目录}"; shift 2 ;;
        --in)        IN_DIR="${2:?--in 需要目录}"; shift 2 ;;
        -h|--help)   usage; exit 0 ;;
        *)           die "未知参数：$1" ;;
    esac
done

case "${MODE}" in
    -h|--help|"") usage; exit 0 ;;
    export|import) ;;
    *) die "未知子命令：${MODE}（支持 export / import）" ;;
esac

# 帮助信息不依赖 Docker；真正的子命令才检查环境
ensure_docker
load_env

# ----------------------------------------------------------------------------- 导出
do_export() {
    [ -n "${ROLE}" ] || die "export 需要 --role dev|runtime"
    [ -n "${OUT_DIR}" ] || die "export 需要 --out 目录"

    case "${ROLE}" in
        dev)     SRC_IMAGE="${DEV_IMAGE}" ;;
        runtime) SRC_IMAGE="${RUNTIME_IMAGE}" ;;
        *)       die "--role 只能是 dev 或 runtime" ;;
    esac

    image_exists "${SRC_IMAGE}" \
        || die "镜像 ${SRC_IMAGE} 不存在。请先执行 scripts/build-image.sh --${ROLE}"

    if [ -z "${PLATFORM}" ]; then
        case "$(host_arch)" in
            amd64) PLATFORM="linux/amd64" ;;
            arm64) PLATFORM="linux/arm64" ;;
            *)     PLATFORM="linux/$(host_arch)" ;;
        esac
    fi
    EXPECT_ARCH="${PLATFORM#linux/}"
    ACTUAL_ARCH="$(image_arch "${SRC_IMAGE}")"
    if [ -n "${ACTUAL_ARCH}" ] && [ "${ACTUAL_ARCH}" != "${EXPECT_ARCH}" ]; then
        die "镜像架构为 ${ACTUAL_ARCH}，与要求的 ${EXPECT_ARCH} 不符，拒绝导出（避免跨架构分发）。"
    fi

    mkdir -p "${OUT_DIR}"
    TAR_PATH="${OUT_DIR}/${IMAGE_NAME}-${ROLE}-${ACTUAL_ARCH}.tar"
    log_step "导出镜像 ${SRC_IMAGE}（架构 ${ACTUAL_ARCH}）"
    log_info "目标文件：${TAR_PATH}"
    docker save --output "${TAR_PATH}" "${SRC_IMAGE}"
    SIZE="$(du -h "${TAR_PATH}" | awk '{print $1}')"
    log_ok "导出完成：${TAR_PATH}（${SIZE}）"
    log_info "传输示例：scp ${TAR_PATH} <用户>@<目标机>:~/images/"
    log_info "目标机导入：scripts/image-transfer.sh import --in <目录>"
}

# ----------------------------------------------------------------------------- 导入
do_import() {
    [ -n "${IN_DIR}" ] || die "import 需要 --in 目录"
    [ -d "${IN_DIR}" ] || die "目录不存在：${IN_DIR}"

    local current tar role loaded arch tagged=0
    current="$(host_arch)"

    shopt -s nullglob
    local tars=("${IN_DIR}"/*.tar)
    shopt -u nullglob
    [ "${#tars[@]}" -gt 0 ] || die "${IN_DIR} 下没有 .tar 镜像包"

    for tar in "${tars[@]}"; do
        case "$(basename "${tar}")" in
            *-runtime-*.tar) role="runtime" ;;
            *-dev-*.tar)     role="dev" ;;
            *) log_warn "跳过无法识别角色的文件：${tar}"; continue ;;
        esac

        log_step "导入 $(basename "${tar}")（角色 ${role}）"
        loaded="$(docker load --input "${tar}" | sed -n 's/^Loaded image: //p' | head -1)"
        [ -n "${loaded}" ] || die "docker load 未返回镜像名，导入失败：${tar}"

        arch="$(image_arch "${loaded}")"
        if [ -n "${arch}" ] && [ "${arch}" != "${current}" ]; then
            die "镜像架构 ${arch} 与本机 ${current} 不符！禁止导入（会在运行期崩溃）。"
        fi

        TARGET="${IMAGE_NAME}:${TAG_PREFIX}-${role}"
        docker tag "${loaded}" "${TARGET}"
        log_ok "已导入并标记为 ${TARGET}（架构 ${arch}）"
        tagged=$((tagged + 1))
    done

    [ "${tagged}" -gt 0 ] || die "没有任何镜像被导入"
    log_step "当前镜像"
    docker images --filter "reference=${IMAGE_NAME}" \
        --format 'table {{.Repository}}:{{.Tag}}\t{{.ID}}\t{{.Size}}\t{{.CreatedSince}}' || true
    log_ok "导入完成。下一步：scripts/build.sh（本地编译代码）→ scripts/start.sh --smoke"
}

case "${MODE}" in
    export) do_export ;;
    import) do_import ;;
esac
