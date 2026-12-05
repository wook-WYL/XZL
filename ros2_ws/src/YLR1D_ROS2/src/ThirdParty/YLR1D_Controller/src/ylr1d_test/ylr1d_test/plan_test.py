#!/usr/bin/env python3
"""Tier1 plan 层静态/单元测试（无 Gazebo、无 DDS 网络，规划层 P2，2026-08-16）。

规划层单独验证：不依赖物理层/感知层/转译层实例，也不依赖 DDS 发现（WSL 网络异常
时仍可跑）。覆盖两块——

1. 静态配置校验（读**安装副本** install/share，陷阱 16）：
   - nav2_params.yaml 可解析；global/local_costmap 为 nav2 Humble 要求的
     双层命名空间（global_costmap.global_costmap.ros__parameters，单层会被忽略用默认值）；
   - 两个 costmap 的 robot_base_frame == Link_Base（与 URDF/TF 一致）；
   - bt_navigator.plugin_lib_names 全部在 /opt/ros/humble/lib 存在
     （libnav2_transform_availability_bt_node 这类不存在名在此暴露）；
   - bt_navigator.default_server_timeout >= 5000（20ms 默认在 WSL 重负载下必超时）；
   - nav.launch.py 含 planner/controller/bt/behavior/lifecycle/bridge 六节点；
   - 规划 rviz2 视角（nav_display.rviz，nav.launch.py rviz:=true 加载）：YAML 可解析、
     Fixed Frame=map、8 个关键监视显示项（map/global+local costmap/scan/odom/global+
     local plan/particle_cloud）话题正确、**不含** Navigation 2 面板（纯观测无按钮，
     2026-08-16 用户要求；nav_test.rviz 已删，2026-08-19）、**不含** RobotModel（省算力）。

2. cmd_vel_bridge 决策状态机自测（--logic-test，**无 DDS**）：
   直接运行 install 的 cmd_vel_bridge 二进制自测模式（command_converter.hpp 纯逻辑，无 ROS）：
   - (0,0,0)          -> MODE_STOP
   - (0,0,+ω)         -> MODE_ROTATE speed=ω
   - (vx,vy,0)        -> MODE_TRANSLATE dir=atan2(vy,vx) speed=|v|
   - 防抢占风暴去重：同目标执行中不重发 / 500ms 节流 / 在途不叠加 / 目标切换发新。
"""
import os
import subprocess

from . import common

PLAN_PKG = "ylr1d_plan_nav"
PARAMS_FILE = os.path.join("config", "nav2_params.yaml")
LAUNCH_FILE = os.path.join("launch", "nav.launch.py")


# ---------------------------------------------------------------------------
# 1) 静态配置校验
# ---------------------------------------------------------------------------
def _find_share(pkg):
    from ament_index_python.packages import get_package_share_directory
    return get_package_share_directory(pkg)


def static_checks(lines):
    try:
        import yaml
    except ImportError:
        lines.append("FAIL yaml 模块缺失")
        return False
    ok = True
    try:
        share = _find_share(PLAN_PKG)
        with open(os.path.join(share, PARAMS_FILE)) as f:
            params = yaml.safe_load(f)
    except Exception as e:
        lines.append("FAIL 读取 nav2_params.yaml: %r" % e)
        return False

    # 1a) costmap 双层命名空间 + robot_base_frame
    for cm in ("global_costmap", "local_costmap"):
        try:
            sec = params[cm][cm]["ros__parameters"]
            rbf = sec.get("robot_base_frame")
        except KeyError:
            lines.append("FAIL %s 缺少双层命名空间 %s.%s.ros__parameters（nav2 Humble 要求）"
                         % (cm, cm, cm))
            ok = False
            continue
        lines.append("%s %s 双层命名空间存在, robot_base_frame=%s" %
                     ("PASS" if rbf == "Link_Base" else "FAIL", cm, rbf))
        if rbf != "Link_Base":
            ok = False
        tt = sec.get("transform_tolerance")
        if tt is None or tt < 0.5:
            lines.append("FAIL %s transform_tolerance=%s（<0.5，WSL 低频 TF 下 Message Filter 丢帧）" % (cm, tt))
            ok = False
        else:
            lines.append("PASS %s transform_tolerance=%.1f" % (cm, tt))
        # local costmap 必须滚动窗口（默认固定窗口 → EKF 位姿漂移后机器人出界 out of bounds）
        if cm == "local_costmap" and not sec.get("rolling_window"):
            lines.append("FAIL local_costmap 未设 rolling_window: true（EKF 漂移后机器人出界）")
            ok = False

    # 1ab) controller_server goal_checker / progress_checker（缺失则 FollowPath 完成判定退化）
    try:
        cs = params["controller_server"]["ros__parameters"]
        plugins = cs.get("controller_plugins", [])
        gc_plugin = cs.get("goal_checker_plugin")
        pc_plugin = cs.get("progress_checker_plugin")
        gc_sec = cs.get("goal_checker", {})
        gc_ok = (gc_plugin == "goal_checker" and
                 gc_sec.get("plugin") == "nav2_controller::SimpleGoalChecker")
        pc_ok = pc_plugin == "progress_checker"
        lines.append("%s controller goal_checker=%s progress_checker=%s（controller_plugins=%s）" %
                     ("PASS" if gc_ok and pc_ok else "FAIL", gc_plugin, pc_plugin, plugins))
        if not gc_ok or not pc_ok:
            ok = False
    except KeyError:
        lines.append("FAIL 缺少 controller_server.ros__parameters 段")
        ok = False

    # 1b) bt_navigator 插件库存在性
    try:
        bt = params["bt_navigator"]["ros__parameters"]
        libs = bt.get("plugin_lib_names", [])
        missing = [n for n in libs if not os.path.exists(
            os.path.join("/opt/ros/humble/lib", "lib%s.so" % n))]
        lines.append("%s bt plugin_lib_names %d 项，缺失 %s" %
                     ("PASS" if not missing else "FAIL", len(libs), missing or "-"))
        if missing:
            ok = False
        # 1c) default_server_timeout（ms）
        to = bt.get("default_server_timeout")
        if to is None:
            lines.append("FAIL bt_navigator 未设 default_server_timeout（默认 20ms，WSL 必超时）")
            ok = False
        elif to < 5000:
            lines.append("FAIL bt_navigator default_server_timeout=%d < 5000ms" % to)
            ok = False
        else:
            lines.append("PASS bt_navigator default_server_timeout=%dms" % to)
    except KeyError:
        lines.append("FAIL 缺少 bt_navigator.ros__parameters 段")
        ok = False

    # 1d) nav.launch.py 六节点
    try:
        with open(os.path.join(share, LAUNCH_FILE)) as f:
            launch_text = f.read()
        expect = {
            "planner_server": "planner_server",
            "controller_server": "controller_server",
            "bt_navigator": "bt_navigator",
            "behavior_server": "behavior_server",
            "lifecycle_manager_navigation": "lifecycle_manager_navigation",
            "cmd_vel_bridge": "cmd_vel_bridge",
        }
        miss = [k for k, v in expect.items() if v not in launch_text]
        lines.append("%s nav.launch.py 六节点齐全，缺失 %s" %
                     ("PASS" if not miss else "FAIL", miss or "-"))
        if miss:
            ok = False
        # 不含 localization（定位由 bringup_plan_nav 提供）——剥离 docstring 与 # 注释后判断
        import re as _re
        code_only = _re.sub(r'""".*?"""', "", launch_text, flags=_re.S)
        code_only = _re.sub(r"#.*$", "", code_only, flags=_re.M)
        if "localization" in code_only:
            lines.append("FAIL nav.launch.py 代码中不应包含 localization（bringup_plan_nav 已 0s 起）")
            ok = False
        else:
            lines.append("PASS nav.launch.py 不含 localization（定位独立于 nav 栈）")
    except Exception as e:
        lines.append("FAIL 读取 nav.launch.py: %r" % e)
        ok = False

    # 1d2) bringup_plan_nav rviz 传参隔离（2026-08-16 踩坑回归防护）：
    # launch include 共享 context——若给 plant 传 ("rviz", "false")，会把 bringup_plan_nav
    # 自己的 rviz 参数（默认 true，控制 nav 规划 rviz）覆盖成 false，nav.launch.py 的
    # _add_rviz 收 false 不启动 rviz。plant 参数已改名 plant_rviz，这里校验防回归。
    try:
        from ament_index_python.packages import get_package_share_directory as _gpsd
        bp = os.path.join(_gpsd("ylr1d_bringup"), "launch", "bringup_plan_nav.launch.py")
        with open(bp) as f:
            bpt = f.read()
        import re as _re2
        code = _re2.sub(r"#.*$", "", bpt, flags=_re2.M)
        # plant include 行不得用 "rviz" 名传参
        plant_include_rviz = _re2.search(r"gazebo_position\.launch\.py[\s\S]{0,200}?\(\"rviz\"", code)
        if plant_include_rviz:
            lines.append("FAIL bringup_plan_nav 给 plant 传 (\"rviz\", ...)（应 plant_rviz，launch include 共享 context 会覆盖本 bringup rviz 参数）")
            ok = False
        else:
            lines.append("PASS bringup_plan_nav plant include 用 plant_rviz（rviz 参数名隔离，nav 规划 rviz 默认 true 生效）")
        # plant_rviz 必须存在
        if "plant_rviz" not in code:
            lines.append("FAIL bringup_plan_nav 未引用 plant_rviz（plant 参数改名后应显式传 plant_rviz:=false）")
            ok = False
    except Exception as e:
        lines.append("FAIL 读取 bringup_plan_nav.launch.py: %r" % e)
        ok = False

    # 1d3) localization.launch.py rviz 参数名隔离（同上坑：localization 的 rviz 参数
    # 若仍叫 rviz，会被 bringup_plan_nav 的 rviz=true 覆盖成 true，重复打开规划 rviz（旧 nav_test.rviz 已删，2026-08-19）。
    # 已改名 loc_rviz（默认 false）。校验防回归。
    try:
        from ament_index_python.packages import get_package_share_directory as _gpsd2
        loc_f = os.path.join(_gpsd2("ylr1d_perception"), "launch", "localization.launch.py")
        with open(loc_f) as f:
            loc_t = f.read()
        if "LaunchConfiguration(\"rviz\")" in loc_t or "DeclareLaunchArgument(\"rviz\"" in loc_t:
            lines.append("FAIL localization.launch.py rviz 参数未改名 loc_rviz（会被 bringup_plan_nav rviz=true 污染，重复开 rviz）")
            ok = False
        else:
            lines.append("PASS localization rviz 参数名 loc_rviz（不被父层 rviz 污染）")
    except Exception as e:
        lines.append("FAIL 读取 localization.launch.py: %r" % e)
        ok = False

    # 1d4) amcl transform_tolerance（2026-08-16 实测踩坑）：nav2 amcl 把发布的
    # map→odom TF 时间戳帖到 scan_stamp + transform_tolerance。设 1.0 会使 TF 链时间戳
    # 偏未来 1s，rviz 按 scan.stamp 查 map→base 失败（scan 错位）、local_costmap 丢帧
    # （"earlier than all the data in the transform cache"）。须 <= 0.5。
    try:
        amcl_y = os.path.join(_gpsd2("ylr1d_perception"), "config", "amcl.yaml")
        with open(amcl_y) as f:
            amcl_txt = f.read()
        import re as _re3
        m = _re3.search(r"transform_tolerance:\s*([\d.]+)", amcl_txt)
        if m:
            tol = float(m.group(1))
            if tol > 0.5:
                lines.append("FAIL amcl transform_tolerance=%s > 0.5（map→odom TF 帖未来，scan 错位/丢帧）" % tol)
                ok = False
            else:
                lines.append("PASS amcl transform_tolerance=%s（TF 时间戳对齐 scan，不丢帧）" % tol)
        else:
            lines.append("FAIL amcl.yaml 未设 transform_tolerance")
            ok = False
    except Exception as e:
        lines.append("FAIL 读取 amcl.yaml: %r" % e)
        ok = False

    # 1e) 规划 rviz2 视角（nav_display.rviz，nav.launch.py rviz:=true 时加载，2026-08-16 起）
    try:
        desc_share = _find_share("ylr1d_description")
        with open(os.path.join(desc_share, "rviz", "nav_display.rviz")) as f:
            rviz = yaml.safe_load(f)
        fixed = (rviz.get("Visualization Manager") or {}).get("Global Options", {}).get("Fixed Frame")
        lines.append("%s rviz Fixed Frame=%s" % ("PASS" if fixed == "map" else "FAIL", fixed))
        if fixed != "map":
            ok = False
        displays = (rviz.get("Visualization Manager") or {}).get("Displays", [])
        by_name = {d.get("Name"): (d.get("Class"), (d.get("Topic") or {}).get("Value"))
                   for d in displays if d.get("Name")}
        need = {
            "Map": "/map",
            "Global Costmap (map 系)": "/global_costmap/costmap",
            "Local Costmap (odom 系)": "/local_costmap/costmap",
            "Radar Scan (frame: Link_RadarSensor)": "/perception/sensors/radar/scan",
            "Odometry (EKF /odom: odom->Link_Base)": "/odom",
            "Global Plan (/plan)": "/plan",
            "Local Plan (/local_plan)": "/local_plan",
            "Amcl Particle Swarm (/particle_cloud)": "/particle_cloud",
        }
        miss = [n for n, tp in need.items()
                if n not in by_name or by_name[n][1] != tp]
        lines.append("%s rviz 监视显示项 %d/%d，缺失/话题不符 %s" %
                     ("PASS" if not miss else "FAIL",
                      len(need) - len(miss), len(need), miss or "-"))
        if miss:
            ok = False
        # 纯观测：不应含 Navigation 2 面板 / RobotModel（用户要求无按钮、省算力）
        panels = [p.get("Class") for p in rviz.get("Panels", [])]
        if any(isinstance(c, str) and "nav2_rviz_plugins" in c for c in panels):
            lines.append("FAIL rviz 不应含 Navigation 2 面板（用户要求纯观测无按钮）")
            ok = False
        else:
            lines.append("PASS rviz 纯观测（无 Navigation 2 按钮面板）")
        if "RobotModel" in by_name:
            lines.append("FAIL rviz 不应含 RobotModel（省算力，用 AMCL Pose/粒子云表示位姿）")
            ok = False
        else:
            lines.append("PASS rviz 无 RobotModel（省算力）")
        # Odometry 不拖尾（Keep<=1）
        odom_disp = by_name.get("Odometry (EKF /odom: odom->Link_Base)")
        if odom_disp:
            keep = None
            for d in displays:
                if d.get("Name") == "Odometry (EKF /odom: odom->Link_Base)":
                    keep = d.get("Keep")
                    break
            if keep is not None and keep > 1:
                lines.append("FAIL rviz Odometry Keep=%d（>1 会拖尾糊成一坨）" % keep)
                ok = False
            else:
                lines.append("PASS rviz Odometry 无拖尾（Keep=%s）" % keep)
        # Map（/map 静态地图）必须禁用（2026-08-19 用户实测：rviz2 软渲染闪退根因是
        # 地图渲染；已取消可视化规避。重新打开会回归闪退，故断言 Enabled=false。
        # 注意 Global/Local Costmap 显示项保持启用——那才是导航要看的）。
        map_enabled = None
        for d in displays:
            if d.get("Name") == "Map":
                map_enabled = d.get("Enabled")
                break
        if map_enabled is not False:
            lines.append("FAIL rviz Map 显示项 Enabled=%s（应为 false：2026-08-19 地图渲染致 rviz2 闪退，已禁用规避）" % map_enabled)
            ok = False
        else:
            lines.append("PASS rviz Map 显示项已禁用（地图渲染闪退规避）")
        if not os.path.isdir("/opt/ros/humble/share/nav2_rviz_plugins"):
            lines.append("FAIL nav2_rviz_plugins 未安装（粒子云不可用）")
            ok = False
    except Exception as e:
        lines.append("FAIL 读取 nav_display.rviz: %r" % e)
        ok = False
    return ok


# ---------------------------------------------------------------------------
# 2) cmd_vel_bridge 决策状态机自测（无 DDS）
# ---------------------------------------------------------------------------
def bridge_logic_test(lines):
    """运行 install 的 cmd_vel_bridge --logic-test（纯 C++ 逻辑自测，不建 ROS 图）。"""
    share = _find_share(PLAN_PKG)
    # 二进制在 install/<pkg>/lib/<pkg>/（share 目录上溯两级到 install/<pkg>）
    pkg_root = os.path.dirname(os.path.dirname(share))
    exe = os.path.join(pkg_root, "lib", PLAN_PKG, "cmd_vel_bridge")
    if not os.path.isfile(exe):
        lines.append("FAIL 找不到 %s（先重编 ylr1d_plan_nav）" % exe)
        return False
    try:
        r = subprocess.run([exe, "--logic-test"], capture_output=True, text=True, timeout=30)
    except Exception as e:
        lines.append("FAIL 运行 --logic-test: %r" % e)
        return False
    out = (r.stdout or "").strip()
    n_pass = out.count("PASS")
    n_fail = out.count("FAIL")
    lines.append("%s --logic-test: %d PASS / %d FAIL (exit=%d)" %
                 ("PASS" if r.returncode == 0 and n_fail == 0 else "FAIL",
                  n_pass, n_fail, r.returncode))
    for ln in out.splitlines():
        if ln.startswith("FAIL"):
            lines.append("    " + ln)
    if not out:
        lines.append("    (无输出，stderr: %s)" % (r.stderr or "").strip()[:200])
    return r.returncode == 0 and n_fail == 0


def run():
    """执行 plan 层测试，返回 (ok, detail_lines, missing_layer)。"""
    lines = []
    ok = True
    try:
        lines.append("[1] 静态配置校验（安装副本）")
        ok = static_checks(lines) and ok
        lines.append("")
        lines.append("[2] cmd_vel_bridge 决策状态机自测（--logic-test，无 DDS）")
        ok = bridge_logic_test(lines) and ok
    except Exception as e:
        lines.append("FAIL 测试异常: %r" % e)
        ok = False
    return ok, lines, None