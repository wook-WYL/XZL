#!/usr/bin/env python3
"""ylr1d_test 公共工具：进程组管理 / 残留清理 / 结果记录 / 路径定位。

约定：
- 每个测试独立进程组启动（os.setsid），结束后 killpg 整组清理（修订 4）。
- 残留清理一律用字符类 pkill（"[g]zserver" 等），避免 pkill 自匹配（CLAUDE 坑 11）。
"""
import os
import signal
import subprocess
import re
import time

# 测试相关进程模式（用于残留核查与清理）。
# 用字符类正则避免 pkill/pgrep 自匹配到命令行里的同名文本。
PROCESS_PATTERNS = [
    "[g]zserver",
    "[g]zclient",
    "[s]teering_sim",
    "[w]heels_sim",
    "[t]orso_sim",
    "[l]eft_arm_sim",
    "[r]ight_arm_sim",
    "[t]ranslate_server",
    "[s]pawner",
    "[r]obot_state_publisher",
    "[r]viz2",
    "[y]lr1d_hmi",
    # 感知层 11 个独立节点（perception.launch.py）
    "[i]mage_receiver",
    "[c]amera_info_receiver",
    "[p]oint_cloud_receiver",
    "[l]aser_scan_receiver",
    "[i]mu_receiver",
    "[h]ealth_aggregator",
    "[j]oint_state_receiver",
    "[j]oint_state_estimator",
    "[w]heel_odometry",
    "[c]ontrol_feedback_guard",
    "[s]ensor_dispatch",
    # composition 容器（component_container_mt：plant/arm/chassis/translate）与独立控制节点
    "[c]omponent_container_mt",
    "[a]rm_control",
    "[c]hassis_control",
    # 规划层 moveit（2026-08-18：曾因残留 moveit_bridge 占 FastDDS SHM 端口 7411/7413
    # 导致新 move_group RTPS 初始化失败、compute_ik 不注册——必须纳入清理；
    # 2026-08-20 加 moveit_goal_server：action 服务器 + --fk-self-test 自检进程）
    "[m]oveit_bridge",
    "[m]ove_group",
    "[m]oveit_goal_server",
    # 决策层（2026-08-21）：composition 容器（component_container_mt 已覆盖）+ 独立可执行
    "[d]ecision_container",
    "[p]lan_client",
    "[m]ission_server",
    # effort 变体裸 gazebo 二进制 + 展示 launch 的 GUI 发布器。
    # 锚定行首 ^ 防自匹配：`--skip-gazebo` 等参数里也含 "gazebo" 字样，
    # 不加锚会 pkill 掉带该参数启动的测试 runner 自身（陷阱 11 变体）。
    "^[g]azebo",
    "[j]oint_state_publisher_gui",
]

# 当前测试的日志文件路径（run_all 在每个测试前设置）
log_path = None

# ros2 CLI 输出可能带 ANSI 颜色码（如 list_controllers 的 ^[[92mactive^[[0m），
# 解析前剥离，避免行尾状态字段匹配失败。
_ANSI_RE = re.compile(r"\x1b\[[0-9;]*m")


def strip_ansi(text):
    """剥除 ANSI 颜色/样式转义序列。"""
    return _ANSI_RE.sub("", text)


def log(msg):
    """写当前测试日志（文件 + 控制台）。"""
    line = "[%s] %s" % (time.strftime("%H:%M:%S"), msg)
    print(line, flush=True)
    if log_path:
        try:
            with open(log_path, "a") as f:
                f.write(line + "\n")
        except OSError:
            pass


def find_ws_root():
    """从 CWD 向上定位工作空间根（含 install/ 与 src/ 的目录）。"""
    env = os.environ.get("YLR1D_WS_ROOT")
    if env and os.path.isdir(os.path.join(env, "install")):
        return env
    d = os.getcwd()
    while True:
        if os.path.isdir(os.path.join(d, "install")) and os.path.isdir(os.path.join(d, "src")):
            return d
        parent = os.path.dirname(d)
        if parent == d:
            return None
        d = parent


def run_cmd(cmd, timeout=30, cwd=None, env=None):
    """运行命令，返回 (returncode, stdout, stderr)。超时抛 TimeoutExpired。"""
    proc = subprocess.run(cmd, capture_output=True, text=True,
                          timeout=timeout, cwd=cwd, env=env)
    return proc.returncode, proc.stdout, proc.stderr


def start_process_group(cmd, env=None):
    """在独立进程组启动命令，输出追加到当前测试日志。返回 Popen（非阻塞）。"""
    log_fd = open(log_path, "a") if log_path else None
    full_env = os.environ.copy()
    if env:
        full_env.update(env)
    proc = subprocess.Popen(
        cmd, stdout=log_fd, stderr=subprocess.STDOUT,
        preexec_fn=os.setsid, env=full_env,
    )
    proc._log_fd = log_fd  # 保持引用，避免 fd 被回收
    return proc


def kill_process_group(proc):
    """SIGTERM 进程组，宽限后 SIGKILL。"""
    if proc is None:
        return
    try:
        os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
    except (ProcessLookupError, PermissionError):
        pass
    try:
        proc.wait(timeout=5)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
        except (ProcessLookupError, PermissionError):
            pass
    try:
        if proc._log_fd is not None:
            proc._log_fd.close()
    except (OSError, AttributeError):
        pass


def pgrep_matching():
    """返回当前匹配测试相关模式的进程 PID 集合（不含本进程）。"""
    pids = set()
    for pat in PROCESS_PATTERNS:
        try:
            proc = subprocess.run(["pgrep", "-f", pat],
                                  capture_output=True, text=True, timeout=15)
        except subprocess.TimeoutExpired:
            continue
        if proc.returncode == 0:
            for line in proc.stdout.split():
                try:
                    pids.add(int(line))
                except ValueError:
                    pass
    return pids


def cleanup_residual(verbose=True):
    """清理测试相关残留进程，返回 (被杀进程数, 残留 PID 列表)。

    2026-08-16：第二项从"残留 PID 数(int)"改为"残留 PID 列表"——run_all 的
    cleanup 分支按列表使用（len / sorted / join），有残留时 int 会 TypeError。
    """
    before = pgrep_matching()
    for pat in PROCESS_PATTERNS:
        try:
            subprocess.run(["pkill", "-f", pat],
                           capture_output=True, timeout=15)
        except subprocess.TimeoutExpired:
            pass
    # gzserver/gzclient/容器可能忽略 SIGTERM（Gazebo 生命周期，Problems.md P23 加固）——
    # 宽限后第二遍 SIGKILL；否则残留 gzserver 会占 FastDDS SHM 端口 7411/7413 锁，
    # 导致下一个测试的 gzserver 起不来（CLAUDE 陷阱 28.1/28.20）。
    time.sleep(0.8)
    for pat in ["^[g]zserver", "^[g]zclient", "[c]omponent_container_mt",
                "[r]os2 launch", "[g]azebo", "[s]pawner"]:
        try:
            subprocess.run(["pkill", "-9", "-f", pat],
                           capture_output=True, timeout=15)
        except subprocess.TimeoutExpired:
            pass
    time.sleep(0.5)
    # 清陈旧 SHM 锁文件（持有者已 SIGKILL；残留锁会让下个 DDS 参与者 init 失败）
    for lock in ("/dev/shm/fastrtps_port7411.lock", "/dev/shm/fastrtps_port7413.lock"):
        try:
            os.remove(lock)
        except OSError:
            pass
    # pkill 是异步信号，稍等再核查
    time.sleep(1.0)
    after = pgrep_matching()
    if verbose and before:
        log("清理残留进程 %d 个" % len(before))
    return len(before), sorted(after)


def wait_for_controllers(expect=6, timeout=120):
    """轮询 ros2 control list_controllers 直到 expect 个 active。返回最终 active 数。"""
    active = 0
    deadline = time.time() + timeout
    while time.time() < deadline:
        try:
            rc, out, err = run_cmd(["ros2", "control", "list_controllers"], timeout=15)
            text = strip_ansi(out or err)
            # 行尾状态字段精确匹配："…] active" 计 1；"inactive" 含子串 "active" 但前面是
            # 词字符（n），\b 不匹配 → 不计（修复假 PASS：inactive 控制器也被数成 active）。
            active = sum(1 for ln in text.splitlines()
                         if re.search(r"\bactive$", ln.strip()))
            if active >= expect:
                return active
        except subprocess.TimeoutExpired:
            pass
        time.sleep(3.0)
    return active


def wait_for_action_servers(expect, timeout=60):
    """轮询 ros2 action list 直到期望的 action server 全部在线。返回已见集合。"""
    seen = set()
    deadline = time.time() + timeout
    while time.time() < deadline:
        try:
            rc, out, err = run_cmd(["ros2", "action", "list"], timeout=15)
            text = strip_ansi(out or err)
            for ln in text.splitlines():
                name = ln.strip().strip("/")
                if name:
                    seen.add(name)
            if expect <= seen:
                return seen
        except subprocess.TimeoutExpired:
            pass
        time.sleep(3.0)
    return seen
