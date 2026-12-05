#!/usr/bin/env python3
"""Tier0 环境测试：无 ROS 依赖，秒级，逐项 PASS/FAIL/WARN。

检查项：
  1. 工具链    ros2 / colcon / gazebo / xacro（xacro 为空是正常，需经 xacro_utils）
  2. Python 依赖 rclpy / yaml / ament_index_python / launch / launch_ros
  3. 工作空间   install/setup.bash、10 包 install/share 齐全、各包 launch/config 存在
  4. 配置完整性 description limits.yaml、description joint_config.hpp、plant controllers.yaml
  5. 残留进程   gzserver/gzclient 有 → WARN
  6. WSL 环境   /proc/version 含 microsoft、DISPLAY、/mnt/wslg
  7. GAZEBO_MODEL_PATH 是否含 src
  8. 软渲染     LIBGL_ALWAYS_SOFTWARE 未设置 → WARN
  9. 跨层一致性 D3/D4：关节名/分组/限位跨层交叉核对（config_consistency 模块）
"""
import os
import sys

from . import common
from . import config_consistency

PACKAGES = ["ylr1d_description", "ylr1d_plant", "ylr1d_control",
            "ylr1d_algorithm", "ylr1d_translate", "ylr1d_hmi", "ylr1d_bringup",
            "ylr1d_perception", "ylr1d_plan_nav", "ylr1d_plan_moveit"]

# 双包目录（src/<group>/<pkg>）映射：其余包默认在 src/<pkg>
SRC_PREFIX = {"ylr1d_plan_nav": os.path.join("src", "ylr1d_plan", "ylr1d_plan_nav"),
              "ylr1d_plan_moveit": os.path.join("src", "ylr1d_plan", "ylr1d_plan_moveit")}

# 各包期望存在的 launch / config 文件（相对 src/<pkg>/）
PACKAGE_FILES = {
    "ylr1d_description": ["launch", "urdf/ylr1d.xacro", "config/limits.yaml",
                          "config/sensors.yaml", "worlds/empty.world",
                          "include/ylr1d_description/config/joint_config.hpp"],
    "ylr1d_plant": ["launch/gazebo_position.launch.py", "config/controllers.yaml"],
    "ylr1d_control": ["launch/control.launch.py", "launch/control_separate.launch.py"],
    "ylr1d_algorithm": ["launch/sim_controller.launch.py",
                            "launch/sim_controller_separate.launch.py",
                            "include/ylr1d_algorithm/interface/controller.hpp",
                            "include/ylr1d_algorithm/controller/control_law/pid.hpp",
                            "include/ylr1d_algorithm/steering_node.hpp",
                            "include/ylr1d_algorithm/wheel_node.hpp",
                            "include/ylr1d_algorithm/torso_node.hpp",
                            "include/ylr1d_algorithm/left_arm_node.hpp",
                            "include/ylr1d_algorithm/right_arm_node.hpp"],
    "ylr1d_translate": ["launch/translate.launch.py", "launch/translate_separate.launch.py"],
    "ylr1d_hmi": ["launch/hmi_control.launch.py", "launch/hmi_translate.launch.py",
                  "launch/hmi_algorithm.launch.py", "launch/hmi_sensor.launch.py"],
    "ylr1d_bringup": ["launch/bringup_control.launch.py",
                      "launch/bringup_translate.launch.py"],
    "ylr1d_perception": ["launch/perception.launch.py",
                         "msg/JointGroupEstimate.msg", "msg/JointStateEstimate.msg",
                         "include/ylr1d_perception/config/sensor_topics.hpp",
                         "include/ylr1d_perception/estimator/tracking_differentiator.hpp"],
    # 规划层（双包目录 src/ylr1d_plan/，见 SRC_PREFIX）
    "ylr1d_plan_nav": ["launch/nav.launch.py", "config/nav2_params.yaml",
                       "src/cmd_vel_bridge.cpp", "src/command_converter.cpp",
                       "include/ylr1d_plan_nav/command_converter.hpp"],
    "ylr1d_plan_moveit": ["launch/moveit.launch.py", "config/ylr1d.srdf",
                          "src/moveit_bridge.cpp", "msg/MoveItGoal.msg",
                          "include/ylr1d_plan_moveit/moveit_bridge.hpp"],
}

CONFIG_CHECKS = [
    "src/ylr1d_description/config/limits.yaml",
    "src/ylr1d_description/include/ylr1d_description/config/joint_config.hpp",
    # 命令话题常量（*_controller/commands）随发布权移交：控制层 → 物理层
    "src/ylr1d_plant/include/ylr1d_plant/config/command_topics.hpp",
    "src/ylr1d_plant/config/controllers.yaml",
    # 传感器话题单一来源（description，感知层 / HMI 引用；对照物理层 sensors.yaml / xacro）
    "src/ylr1d_description/include/ylr1d_description/config/sensor_topics.hpp",
    # 底座运动学参数单一来源（description，translate / 感知层 C1 共用）
    "src/ylr1d_description/include/ylr1d_description/config/chassis_kinematics.hpp",
]


def _which(tool):
    rc, out, _ = common.run_cmd(["which", tool], timeout=15)
    return (rc == 0 and out.strip()) or None


def _import_ok(mod):
    try:
        __import__(mod)
        return True
    except ImportError:
        return False


def run():
    """执行环境检查，返回 (ok, detail_lines, None)。"""
    ws = common.find_ws_root()
    lines = []
    fails = []

    def check(name, ok, warn=False, note=""):
        status = "FAIL" if not ok else ("WARN" if warn else "PASS")
        lines.append("%-4s %-22s %s" % (status, name, note))
        if not ok and not warn:
            fails.append(name)

    # 1) 工具链
    ros2 = _which("ros2")
    colcon = _which("colcon")
    gazebo = _which("gzserver") or _which("gazebo")
    xacro = _which("xacro")
    check("ros2", bool(ros2), note=ros2 or "未找到 ros2（需 source install/setup.bash）")
    check("colcon", bool(colcon), note=colcon or "未找到 colcon")
    check("gazebo", bool(gazebo), note=gazebo or "未找到 gzserver/gazebo")
    check("xacro", True, warn=True,
          note="裸 xacro 不可用属正常（须经 xacro_utils）" if not xacro
          else "检测到 xacro（部分可用，正式用 xacro_utils）")

    # 2) Python 依赖
    for mod in ["rclpy", "yaml", "ament_index_python", "launch", "launch_ros"]:
        check("py:" + mod, _import_ok(mod), note="import %s" % mod)

    # 3) 工作空间
    check("ws_root", bool(ws), note=ws or "未定位到工作空间根（需在 WS 下运行）")
    if ws:
        check("install/setup.bash",
              os.path.isfile(os.path.join(ws, "install", "setup.bash")),
              note="install/setup.bash" + (" 存在" if os.path.isfile(os.path.join(ws, "install", "setup.bash")) else " 缺失（未构建）"))
        def _installed(p):
            # colcon 布局两种可能：install/<pkg>/share/<pkg> 或 install/share/<pkg>
            return (os.path.isdir(os.path.join(ws, "install", p, "share", p)) or
                    os.path.isdir(os.path.join(ws, "install", "share", p)))
        missing_pkgs = [p for p in PACKAGES if not _installed(p)]
        check("10 包已安装", not missing_pkgs,
              note=("齐全" if not missing_pkgs else "缺失: " + ",".join(missing_pkgs)))
        # 3.5) install 内容完整性（防陷阱 16：install 与 src 脱节静默生效）
        # 各包关键产物（launch/配置/库）必须实际存在于 install，而不仅是目录存在。
        install_key = {
            "ylr1d_description": ["share/ylr1d_description/urdf/ylr1d.xacro",
                                  "share/ylr1d_description/launch/python_utils/xacro_utils.py"],
            "ylr1d_plant": ["share/ylr1d_plant/launch/gazebo_position.launch.py",
                            "share/ylr1d_plant/launch/gazebo_effort.launch.py",
                            "lib/libplant_sim_component.so"],
            "ylr1d_control": ["share/ylr1d_control/launch/control.launch.py"],
            "ylr1d_algorithm": ["share/ylr1d_algorithm/launch/sim_controller.launch.py",
                                "lib/libylr1d_algorithm_core.so"],
            "ylr1d_translate": ["share/ylr1d_translate/launch/translate.launch.py"],
            "ylr1d_hmi": ["share/ylr1d_hmi/launch/hmi_control.launch.py"],
            "ylr1d_bringup": ["share/ylr1d_bringup/launch/bringup_control.launch.py",
                              "share/ylr1d_bringup/launch/python_utils/bringup_lock.py"],
            "ylr1d_perception": ["share/ylr1d_perception/launch/perception.launch.py"],
        }
        inst_missing = {}
        for p, rels in install_key.items():
            bad = [r for r in rels if not os.path.exists(os.path.join(ws, "install", p, r))]
            if bad:
                inst_missing[p] = bad
        check("install 内容完整", not inst_missing,
              note=("齐全" if not inst_missing else
                    "; ".join("%s:%s" % (p, ",".join(b)) for p, b in inst_missing.items())))
        # install 下存在 src 没有的孤儿包（如 ylr1d_control_sim）→ WARN
        all_pkgs = set(PACKAGES) | {"ylr1d_test"}
        orphans = [d for d in os.listdir(os.path.join(ws, "install"))
                   if os.path.isdir(os.path.join(ws, "install", d)) and d not in all_pkgs]
        check("install 无孤儿包", not orphans, warn=bool(orphans),
              note=("无" if not orphans else
                    "孤儿包: " + ",".join(sorted(orphans)) + "（src 无对应包，可删 install/<pkg> 后重建）"))
        src_missing = {}
        for p, rels in PACKAGE_FILES.items():
            base = SRC_PREFIX.get(p, os.path.join("src", p))
            bad = [r for r in rels if not os.path.exists(os.path.join(ws, base, r))]
            if bad:
                src_missing[p] = bad
        check("各包 launch/config", not src_missing,
              note=("齐全" if not src_missing else
                    "; ".join("%s:%s" % (p, ",".join(b)) for p, b in src_missing.items())))

    # 4) 配置完整性
    if ws:
        miss = [c for c in CONFIG_CHECKS if not os.path.exists(os.path.join(ws, c))]
        check("配置完整性", not miss,
              note=("齐全" if not miss else "缺失: " + ",".join(miss)))

    # 5) 残留进程
    rc, out, _ = common.run_cmd(["pgrep", "-x", "gzserver"], timeout=15)
    gzserver_pid = rc == 0 and out.strip()
    rc, out, _ = common.run_cmd(["pgrep", "-x", "gzclient"], timeout=15)
    gzclient_pid = rc == 0 and out.strip()
    if gzserver_pid or gzclient_pid:
        check("残留进程", True, warn=True,
              note="gzserver=%s gzclient=%s（建议 pkill 后再测）" % (gzserver_pid, gzclient_pid))
    else:
        check("残留进程", True, note="无 gzserver/gzclient 残留")

    # 6) WSL 环境
    is_wsl = False
    try:
        with open("/proc/version") as f:
            is_wsl = "microsoft" in f.read().lower()
    except OSError:
        pass
    check("WSL", is_wsl, warn=not is_wsl,
          note="检测到 WSL" if is_wsl else "非 WSL 或无法读取 /proc/version")
    display = os.environ.get("DISPLAY", "")
    wslg = os.path.isdir("/mnt/wslg")
    if not display and not wslg:
        check("X server", True, warn=True,
              note="DISPLAY 未设置且无 /mnt/wslg（GUI 相关测试需 X server/offscreen）")
    else:
        check("X server", True, note="DISPLAY=%s wslg=%s" % (display or "-", wslg))

    # 7) GAZEBO_MODEL_PATH
    gmp = os.environ.get("GAZEBO_MODEL_PATH", "")
    if ws and gmp and ("src" in gmp or ws in gmp):
        check("GAZEBO_MODEL_PATH", True, note="已含 WS/src 资产路径")
    else:
        check("GAZEBO_MODEL_PATH", True, warn=True,
              note="未含 src 资产路径（Gazebo 可能找不到模型），可 export GAZEBO_MODEL_PATH=$PWD/src")

    # 8) 软渲染
    if os.environ.get("LIBGL_ALWAYS_SOFTWARE"):
        check("软渲染", True, note="LIBGL_ALWAYS_SOFTWARE=1")
    else:
        check("软渲染", True, warn=True,
              note="LIBGL_ALWAYS_SOFTWARE 未设置（WSL 下 Gazebo 建议置 1）")

    # 9) 跨层配置一致性（D3/D4，见 config_consistency 模块）
    if ws:
        for name, ok, warn, note in config_consistency.run_checks(ws):
            check(name, ok, warn=warn, note=note)

    ok = not fails
    return ok, lines, None
