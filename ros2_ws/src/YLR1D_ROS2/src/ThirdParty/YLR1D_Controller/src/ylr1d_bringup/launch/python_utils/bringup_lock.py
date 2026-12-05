"""bringup 单实例互斥锁（B5 并发保护）。

两个 bringup（bringup_control / bringup_translate）都会启动 Gazebo，并行实例
会抢 Gazebo 11345 端口（Problems.md P21）。本模块在 generate_launch_description
阶段原子创建 /tmp/ylr1d_bringup.lock（O_CREAT|O_EXCL），持锁进程已退出时
（kill -9 残留）按 pid 存活检测清除陈旧锁重试一次；正常退出经 OnShutdown 释放（make_release_action）；
stop_all.sh 亦删除该锁兜底。

用法（bringup launch 顶部）：
    sys.path.insert(0, os.path.join(
        get_package_share_directory("ylr1d_bringup"), "launch", "python_utils"))
    from bringup_lock import acquire_bringup_lock, make_release_action

    acquire_bringup_lock()          # generate_launch_description() 开头调用
    ...
    return LaunchDescription([..., make_release_action()])
"""
import os


_LOCK = "/tmp/ylr1d_bringup.lock"
_held = False


def _pid_alive(pid):
    """pid 存活检测：os.kill(pid, 0) 不发信号只探测。"""
    try:
        os.kill(pid, 0)
        return True
    except ProcessLookupError:
        return False
    except PermissionError:
        return True          # 存在但无权限（跨用户），保守视为存活
    except OSError:
        return False


def acquire_bringup_lock():
    """原子创建锁文件；持锁进程存活则抛错终止启动，陈旧锁自动清除重试一次。"""
    global _held
    if _held:
        return
    for _ in range(2):
        try:
            fd = os.open(_LOCK, os.O_CREAT | os.O_EXCL | os.O_WRONLY, 0o644)
            with os.fdopen(fd, "w") as f:
                f.write("pid={}\n".format(os.getpid()))
            _held = True
            return
        except FileExistsError:
            holder = None
            try:
                with open(_LOCK, "r") as f:
                    for line in f:
                        if line.startswith("pid="):
                            holder = int(line.strip().split("=", 1)[1])
                            break
            except (OSError, ValueError):
                holder = None
            if holder is not None and _pid_alive(holder):
                raise RuntimeError(
                    "另一个 bringup 实例正在运行（锁 {} 由 pid={} 持有）。"
                    "请先运行 stop_all.sh 清理后再启动（B5 并发保护）。".format(_LOCK, holder))
            # 陈旧锁：持有者已退出（如 kill -9），清除后重试
            try:
                os.unlink(_LOCK)
            except OSError:
                pass
    raise RuntimeError("无法获取 bringup 锁 {}".format(_LOCK))


def release_bringup_lock():
    """删除锁文件（幂等：不存在也不报错）。"""
    global _held
    try:
        os.unlink(_LOCK)
    except OSError:
        pass
    _held = False


def make_release_action():
    """OnShutdown 释放动作：launch 正常退出 / Ctrl-C 均触发（P0-2 修复）。

    原实现返回 OpaqueFunction：launch 库语义（Action.visit 启动时同步执行）下，
    该函数在启动瞬间即执行 → 锁在启动 ~1s 内被删除、运行期无互斥。改为
    RegisterEventHandler(OnShutdown(...))：启动时仅注册处理器，关闭阶段才删锁。
    """
    from launch.actions import RegisterEventHandler
    from launch.actions import OpaqueFunction
    from launch.event_handlers import OnShutdown

    def _fn(_context):
        release_bringup_lock()
        return []

    return RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=_fn)]))
