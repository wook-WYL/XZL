#!/usr/bin/env bash
# =============================================================================
# 环境检查脚本（阶段一/阶段三用；Windows 侧在 WSL Ubuntu 中执行，树莓派侧直接执行）
# -----------------------------------------------------------------------------
# 用法：
#   scripts/env-check.sh            # 打印环境报告
#   scripts/env-check.sh --strict   # 存在阻断性问题时返回非 0
#
# 检查项：系统与架构、CPU/内存/磁盘、Docker 与 Compose、Git、设备节点、网络。
# 说明：只读检查，不修改任何系统配置。
# =============================================================================
set -uo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=lib/common.sh
source "${SCRIPT_DIR}/lib/common.sh"

STRICT=0
[ "${1:-}" = "--strict" ] && STRICT=1

PROBLEMS=0
problem() { printf '  %s[问题]%s %s\n' "${C_RED}" "${C_RESET}" "$*"; PROBLEMS=$((PROBLEMS + 1)); }
ok()      { printf '  %s[通过]%s %s\n' "${C_GREEN}" "${C_RESET}" "$*"; }
warn()    { printf '  %s[注意]%s %s\n' "${C_YELLOW}" "${C_RESET}" "$*"; }
row()     { printf '  %-16s %s\n' "$1" "$2"; }

echo "======================================================================"
echo " ROS 2 Humble 跨平台环境检查"
echo " 时间：$(date '+%Y-%m-%d %H:%M:%S %Z')"
echo "======================================================================"

# ------------------------------------------------------------------- 系统
log_step "一、操作系统与架构"
if [ -r /etc/os-release ]; then
    # shellcheck disable=SC1091
    . /etc/os-release
    row "发行版" "${PRETTY_NAME:-unknown}"
    case "${ID:-}:${VERSION_ID:-}" in
        ubuntu:22.04)
            ok "Ubuntu 22.04（与 ROS 2 Humble 官方目标一致）" ;;
        debian:12|debian:13|raspbian:*)
            ok "Debian/Raspberry Pi OS ${VERSION_ID}（宿主版本不影响容器，容器内始终是 Ubuntu 22.04 + ROS 2 Humble）"
            warn "已实测：Raspberry Pi OS 64-bit（Debian 13 trixie）可作为部署端宿主" ;;
        *)
            warn "发行版为 ${PRETTY_NAME:-unknown}，容器内始终是 Ubuntu 22.04，宿主版本不影响容器" ;;
    esac
fi
row "内核" "$(uname -r)"
row "架构" "$(uname -m) → $(host_arch)"
case "$(host_arch)" in
    amd64) ok "x86_64（Windows/Docker Desktop 开发端）" ;;
    arm64) ok "aarch64（树莓派 5 / Jetson 部署端）" ;;
    *)     problem "非常见架构 $(host_arch)，本项目未验证" ;;
esac
if grep -qi microsoft /proc/version 2>/dev/null; then
    row "运行环境" "WSL2"
else
    row "运行环境" "物理机/虚拟机"
fi

# ------------------------------------------------------------------- 资源
log_step "二、硬件资源"
# ARM 板卡（树莓派等）的 /proc/cpuinfo 没有 "model name"，型号在 device-tree 里
cpu_model() {
    if grep -q "model name" /proc/cpuinfo 2>/dev/null; then
        awk -F': ' '/model name/ {print $2; exit}' /proc/cpuinfo
    elif [ -r /proc/device-tree/model ]; then
        tr -d '\0' < /proc/device-tree/model
    else
        awk -F': ' '/^(Model|Hardware)/ {print $2; exit}' /proc/cpuinfo 2>/dev/null || echo unknown
    fi
}
row "CPU 型号" "$(cpu_model)"
row "CPU 核数" "$(nproc 2>/dev/null || echo unknown)"
row "内存" "$(free -h 2>/dev/null | awk '/^Mem:/ {print $2"（可用 "$7"）"}' || echo unknown)"
repo_fs="$(df -h "${REPO_ROOT}" 2>/dev/null | awk 'NR==2 {print $4" 可用 / "$2}')"
row "仓库所在磁盘" "${repo_fs:-unknown}"
avail_kb="$(df -k "${REPO_ROOT}" 2>/dev/null | awk 'NR==2 {print $4}')"
if [ -n "${avail_kb}" ] && [ "${avail_kb}" -lt 5242880 ]; then
    problem "可用空间不足 5GB（镜像与编译产物需要空间）"
else
    ok "磁盘空间充足"
fi

# ------------------------------------------------------------------- Docker
log_step "三、Docker 环境"
if command -v docker >/dev/null 2>&1; then
    if docker info >/dev/null 2>&1; then
        ok "docker 可用：$(docker version --format '{{.Server.Version}}' 2>/dev/null)"
        row "引擎架构" "$(docker info --format '{{.OSType}}/{{.Architecture}}' 2>/dev/null)"
        row "存储驱动" "$(docker info --format '{{.Driver}}' 2>/dev/null)"
        row "CGroup" "$(docker info --format '{{.CgroupVersion}}' 2>/dev/null)"
        if docker compose version >/dev/null 2>&1; then
            ok "docker compose 可用：$(docker compose version --short 2>/dev/null)"
        else
            problem "缺少 docker compose v2 插件"
        fi
    else
        problem "docker 守护进程不可用（未启动或无权限）"
        warn "Windows：启动 Docker Desktop；树莓派：sudo systemctl start docker"
    fi
else
    problem "未安装 docker"
fi
if id -nG 2>/dev/null | grep -qw docker; then
    ok "当前用户属于 docker 组（可免 sudo）"
else
    warn "当前用户不在 docker 组，需 sudo 或执行：sudo usermod -aG docker \$USER"
fi

# ------------------------------------------------------------------- Git
log_step "四、版本控制"
if command -v git >/dev/null 2>&1; then
    ok "git：$(git --version)"
    if git_is_repo; then
        row "仓库分支" "$(git_branch)"
        row "当前提交" "$(git_commit)"
        if git -C "${REPO_ROOT}" remote get-url origin >/dev/null 2>&1; then
            ok "origin：$(git -C "${REPO_ROOT}" remote get-url origin)"
        else
            warn "未配置 origin 远端（阶段四需要）"
        fi
    else
        warn "当前目录不是 Git 仓库（执行 git init 后纳入版本管理）"
    fi
else
    problem "未安装 git"
fi

# ------------------------------------------------------------------- 设备
log_step "五、硬件设备节点（部署端相关性）"
found_dev=0
# 说明：树莓派上 /dev/video10+ 多为编解码节点，逐个列出会淹没输出，
# 因此只详细列出 video0-9（真实相机常见区间），其余只报数量。
for pattern in "/dev/ttyUSB*" "/dev/ttyACM*" "/dev/ttyAMA*" "/dev/video[0-9]" "/dev/i2c-[0-9]*" "/dev/spidev*"; do
    for dev in ${pattern}; do
        [ -e "${dev}" ] || continue
        found_dev=1
        row "$(basename "${dev}")" "$(stat -c '%A %U:%G' "${dev}" 2>/dev/null)"
    done
done
extra_video=0
for dev in /dev/video*; do
    [ -e "${dev}" ] || continue
    case "${dev}" in
        /dev/video[0-9]) ;;
        *) extra_video=$((extra_video + 1)) ;;
    esac
done
if [ "${extra_video}" -gt 0 ]; then
    row "video(其它)" "${extra_video} 个编解码/附加节点（未逐个列出）"
fi
if [ "${found_dev}" -eq 0 ]; then
    warn "未发现串口/摄像头/GPIO 设备（开发机正常；树莓派上需确认硬件已连接）"
else
    warn "请确认运行容器用户（uid 1000）属于设备所属组（如 dialout），否则容器内无权限访问"
fi

# ------------------------------------------------------------------- 网络
log_step "六、网络与 ROS 2 通信参数"
row "ROS_DOMAIN_ID" "${ROS_DOMAIN_ID:-未设置（compose 默认 30）}"
row "RMW" "${RMW_IMPLEMENTATION:-未设置（compose 默认 rmw_fastrtps_cpp）}"
if command -v ip >/dev/null 2>&1; then
    row "IPv4 地址" "$(ip -4 -o addr show scope global 2>/dev/null | awk '{print $2"="$4}' | paste -sd' ' -)"
    row "默认路由" "$(ip route show default 2>/dev/null | head -1)"
fi
warn "跨主机 DDS 通信为第二阶段之后的能力，当前阶段只要求容器内/单机通信正常"

# ------------------------------------------------------------------- 结论
echo
echo "======================================================================"
if [ "${PROBLEMS}" -eq 0 ]; then
    printf ' %s检查通过：未发现阻断性问题%s\n' "${C_GREEN}" "${C_RESET}"
else
    printf ' %s发现 %d 个阻断性问题%s\n' "${C_RED}" "${PROBLEMS}" "${C_RESET}"
fi
echo "======================================================================"

if [ "${STRICT}" -eq 1 ] && [ "${PROBLEMS}" -gt 0 ]; then
    exit 1
fi
exit 0
