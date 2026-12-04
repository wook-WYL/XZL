#!/usr/bin/env bash
# =============================================================================
# 脚本静态检查（提交前必跑）
# -----------------------------------------------------------------------------
# 用法：
#   scripts/lint.sh            # bash -n 语法检查 + shellcheck
#   scripts/lint.sh --syntax   # 只做语法检查（不依赖 Docker / shellcheck）
#
# 背景：真实踩坑——手工插入函数时少了一个换行，导致
#       `common.sh` 出现 "syntax error near unexpected token `}'"，
#       且该错误被推到远端后才在树莓派上暴露。此类问题应在本机拦截。
# =============================================================================
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=lib/common.sh
source "${SCRIPT_DIR}/lib/common.sh"

SYNTAX_ONLY=0
[ "${1:-}" = "--syntax" ] && SYNTAX_ONLY=1

mapfile -t FILES < <(
    find "${REPO_ROOT}/scripts" "${REPO_ROOT}/docker" -type f -name '*.sh' | sort
)

[ "${#FILES[@]}" -gt 0 ] || die "未找到任何 .sh 文件"

log_step "一、bash 语法检查（${#FILES[@]} 个文件）"
FAILED=0
for f in "${FILES[@]}"; do
    if bash -n "${f}" 2>/tmp/lint_err; then
        printf '  [通过] %s\n' "${f#"${REPO_ROOT}/"}"
    else
        printf '  [失败] %s\n' "${f#"${REPO_ROOT}/"}"
        sed 's/^/         /' /tmp/lint_err
        FAILED=$((FAILED + 1))
    fi
done
[ "${FAILED}" -eq 0 ] || die "有 ${FAILED} 个脚本存在语法错误"

if [ "${SYNTAX_ONLY}" -eq 1 ]; then
    log_ok "语法检查全部通过（已跳过 shellcheck）"
    exit 0
fi

log_step "二、shellcheck（在开发镜像内执行）"
load_env
ensure_docker
if ! image_exists "${DEV_IMAGE}"; then
    log_warn "开发镜像 ${DEV_IMAGE} 不存在，跳过 shellcheck（可先 scripts/build-image.sh --dev）"
    exit 0
fi

set +e
docker run --rm -v "${REPO_ROOT}:/workspace" --entrypoint bash "${DEV_IMAGE}" -lc '
    set -e
    cd /workspace
    files=$(find scripts docker -type f -name "*.sh" | sort)
    shellcheck -S warning ${files}
'
RC=$?
set -e

if [ "${RC}" -ne 0 ]; then
    die "shellcheck 未通过（告警级别及以上），请按上方提示修复"
fi
log_ok "shellcheck 通过"
