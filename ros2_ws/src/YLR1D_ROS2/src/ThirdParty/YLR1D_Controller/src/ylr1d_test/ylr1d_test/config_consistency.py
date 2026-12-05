#!/usr/bin/env python3
"""跨层配置一致性校验（D3/D4，供 env 测试调用）。

背景：限位/关节名在 description joint_config.hpp、HMI joint_defs.hpp、转译层
joint_names.hpp/constants.hpp、物理层 controllers.yaml 各持一份（X4 多副本）。
本模块做"静态交叉核对"，先在 env 测试阶段抓出不一致，避免改一处漏一处静默失效。

校验项：
  1. 关节名：各层关节名 ⊆ URDF 关节名集合（拼错立即暴露，D4）；URDF 30 关节全部
     有控制器覆盖（无漏配）。
  2. 分组：steering/wheels/torso/left_arm/right_arm 五组在各层的有序关节表一致
     （description kJointGroups / 转译 joint_names / HMI joint_defs / 两份 controllers.yaml）。
  3. 限位：
     a. 算法工作限位 ⊆ 物理限位（limits.yaml）：工作范围不得超出硬限位；
     b. HMI 显示限位 == 算法工作限位（容差 0.002 rad/m——夹指 HMI ±0.015 显示包络
        比算法 ±0.014 工作限位略宽，属 joint_defs.hpp 注释声明的有意差异）；
     c. 转译夹爪常量 == 算法夹爪限位（LEFT_FINGER_OPEN/CLOSE 等逐项精确对照）。

返回 (name, ok, warn, note) 列表，与 env_test 的 check() 参数对齐。
缺任一源文件时整体 WARN 跳过（文件缺失已由 env_test 配置完整性检查兜底）。
"""
import os
import re

import yaml

# ── 源文件（相对工作空间根） ──────────────────────────────
JOINT_CONFIG_HPP = "src/ylr1d_description/include/ylr1d_description/config/joint_config.hpp"
HMI_JOINT_DEFS_HPP = "src/ylr1d_hmi/include/ylr1d_hmi/config/joint_defs.hpp"
TRANSLATE_JOINT_NAMES_HPP = "src/ylr1d_translate/include/ylr1d_translate/joint_names.hpp"
TRANSLATE_CONSTANTS_HPP = "src/ylr1d_translate/include/ylr1d_translate/constants.hpp"
LIMITS_YAML = "src/ylr1d_description/config/limits.yaml"
CONTROLLERS_YAML = "src/ylr1d_plant/config/controllers.yaml"
EFFORT_CONTROLLERS_YAML = "src/ylr1d_plant/config/effort_controllers.yaml"
URDF_XACRO = "src/ylr1d_description/urdf/ylr1d.xacro"

# 五组名称：算法组注册表组名（与 HMI / 转译 / 控制器分组对齐）
GROUPS = ["steering", "wheels", "torso", "left_arm", "right_arm"]

# HMI 显示包络相对算法工作限位的有意宽出容差（m，夹指 ±0.015 vs ±0.014）。
# 见 HMI joint_defs.hpp 头部注释：夹指为显示包络，转译层按 ±0.014 解析。
HMI_LIMIT_TOL = 0.002


# ── 解析器 ──────────────────────────────────────────────
def _read(ws, rel):
    with open(os.path.join(ws, rel), encoding="utf-8") as f:
        return f.read()


def parse_urdf_joints(text):
    """URDF 受控关节名集合。xacro 宏定义带 ${prefix} 前缀，只取实例化后的 Joint_*。"""
    return [n for n in re.findall(r'<joint\s+name="([^"]+)"', text)
            if n.startswith("Joint_")]


def parse_limits_yaml(text):
    """limits.yaml → {关节名: (lower, upper)}，连续旋转关节无 lower/upper 自动跳过。"""
    out = {}
    data = yaml.safe_load(text) or {}
    for name, cfg in data.items():
        if isinstance(cfg, dict) and "lower" in cfg and "upper" in cfg:
            out[name] = (float(cfg["lower"]), float(cfg["upper"]))
    return out


def parse_joint_config_hpp(text):
    """joint_config.hpp → (位置限位表, 全部关节名, 五组有序关节表)。

    限位条目形如 {"Name", {true, lower, upper, max_vel, max_accel}}；
    组表形如 {"steering", kSteeringJoints, count, is_position}，
    关节数组形如 kSteeringJoints[] = {"A", "B", ...}。
    """
    limits = {}
    all_names = set()
    lim_pat = re.compile(
        r'\{\s*"([^"]+)"\s*,\s*\{\s*(true|false)\s*,\s*(-?[\d.]+)\s*,\s*(-?[\d.]+)\s*,')
    for m in lim_pat.finditer(text):
        name, has_limit, lo, hi = m.group(1), m.group(2), m.group(3), m.group(4)
        all_names.add(name)
        if has_limit == "true":
            limits[name] = (float(lo), float(hi))

    arrays = {}
    arr_pat = re.compile(r'(k\w+Joints)\[\s*\]\s*=\s*\{(.*?)\};', re.S)
    for m in arr_pat.finditer(text):
        arrays[m.group(1)] = re.findall(r'"([^"]+)"', m.group(2))

    groups = {}
    grp_pat = re.compile(r'\{\s*"(\w+)"\s*,\s*(k\w+Joints)\s*,')
    for m in grp_pat.finditer(text):
        groups[m.group(1)] = arrays.get(m.group(2), [])
    return limits, all_names, groups


def parse_hmi_joint_defs(text):
    """joint_defs.hpp → (位置限位表, 全部关节名, 五组有序关节表)。

    JointDef 6 元组：{name, label, is_velocity, is_prismatic, lower, upper}；
    轮子为 3 元组 {name, label, is_velocity}（无显式限位，默认 -3.14/3.14）。
    左/右臂组 = 臂 7 关节 + 夹爪 2 指。
    """
    limits = {}
    all_names = set()
    j6 = re.compile(
        r'\{\s*"([^"]+)"\s*,\s*"[^"]*"\s*,\s*(?:true|false)\s*,\s*(?:true|false)\s*,\s*(-?[\d.]+)\s*,\s*(-?[\d.]+)\s*\}')
    for m in j6.finditer(text):
        limits[m.group(1)] = (float(m.group(2)), float(m.group(3)))
        all_names.add(m.group(1))
    j3 = re.compile(r'\{\s*"([^"]+)"\s*,\s*"[^"]*"\s*,\s*(?:true|false)\s*\}')
    for m in j3.finditer(text):
        all_names.add(m.group(1))

    # 逐个 def 函数取组（复用聚合视图，避免重复计数）
    defs = {}
    f_pat = re.compile(
        r'\b(steering|wheels|torso|leftArm|rightArm|leftFingers|rightFingers)Defs\(\)'
        r'\s*\{\s*static const std::vector<JointDef> d = \{(.*?)\};\s*return d;\s*\}',
        re.S)
    for m in f_pat.finditer(text):
        body = m.group(2)
        six = re.findall(
            r'\{\s*"([^"]+)"\s*,\s*"[^"]*"\s*,\s*(?:true|false)\s*,\s*(?:true|false)\s*,\s*-?[\d.]+\s*,\s*-?[\d.]+\s*\}',
            body)
        thr = re.findall(r'\{\s*"([^"]+)"\s*,\s*"[^"]*"\s*,\s*(?:true|false)\s*\}', body)
        defs[m.group(1)] = six + thr

    groups = {
        "steering": defs.get("steering", []),
        "wheels": defs.get("wheels", []),
        "torso": defs.get("torso", []),
        "left_arm": defs.get("leftArm", []) + defs.get("leftFingers", []),
        "right_arm": defs.get("rightArm", []) + defs.get("rightFingers", []),
    }
    return limits, all_names, groups


def parse_translate_joint_names(text):
    """joint_names.hpp → (全部关节名, 五组有序关节表)。左/右臂 = 臂 7 + 夹爪 2 指。"""
    arrays = {}
    arr_pat = re.compile(r'(k\w+)\s*=\s*\{(.*?)\};', re.S)
    for m in arr_pat.finditer(text):
        arrays[m.group(1)] = re.findall(r'"([^"]+)"', m.group(2))

    groups = {
        "steering": arrays.get("kSteering", []),
        "wheels": arrays.get("kWheels", []),
        "torso": arrays.get("kTorso", []),
        "left_arm": arrays.get("kLeftArm", []) + arrays.get("kLeftFingers", []),
        "right_arm": arrays.get("kRightArm", []) + arrays.get("kRightFingers", []),
    }
    all_names = {n for v in arrays.values() for n in v}
    return all_names, groups


def parse_translate_constants(text):
    """constants.hpp → {LEFT_FINGER_OPEN: -0.014, ...}。"""
    out = {}
    pat = re.compile(
        r'(LEFT_FINGER_OPEN|LEFT_FINGER_CLOSE|RIGHT_FINGER_OPEN|RIGHT_FINGER_CLOSE)\s*=\s*(-?[\d.]+)')
    for m in pat.finditer(text):
        out[m.group(1)] = float(m.group(2))
    return out


def parse_controllers_yaml(text):
    """controllers.yaml → (全部关节名, {控制器名: 关节表})。只取带 ros__parameters.joints 的段。"""
    groups = {}
    all_names = set()
    data = yaml.safe_load(text) or {}
    for name, cfg in data.items():
        if not isinstance(cfg, dict):
            continue
        params = cfg.get("ros__parameters")
        if isinstance(params, dict) and isinstance(params.get("joints"), list):
            groups[name] = list(params["joints"])
            all_names.update(groups[name])
    return all_names, groups


# 控制器名 → 组名（position 与 effort 两版控制器同构，仅名字不同）
CTRL_TO_GROUP = {
    "chassis_steering_controller": "steering",
    "chassis_wheels_controller": "wheels",
    "torso_controller": "torso",
    "left_arm_controller": "left_arm",
    "right_arm_controller": "right_arm",
    "chassis_steering_effort_controller": "steering",
    "chassis_wheels_effort_controller": "wheels",
    "torso_effort_controller": "torso",
    "left_arm_effort_controller": "left_arm",
    "right_arm_effort_controller": "right_arm",
}


# ── 主入口 ──────────────────────────────────────────────
def run_checks(ws):
    """执行跨层一致性校验，返回 (name, ok, warn, note) 列表。"""
    rels = [JOINT_CONFIG_HPP, HMI_JOINT_DEFS_HPP, TRANSLATE_JOINT_NAMES_HPP,
            TRANSLATE_CONSTANTS_HPP, LIMITS_YAML, CONTROLLERS_YAML,
            EFFORT_CONTROLLERS_YAML, URDF_XACRO]
    missing = [r for r in rels if not os.path.exists(os.path.join(ws, r))]
    if missing:
        return [("D3/D4 跨层一致性", False, True,
                 "跳过（缺源文件: %s）" % ",".join(missing))]

    urdf_joints = parse_urdf_joints(_read(ws, URDF_XACRO))
    phys_limits = parse_limits_yaml(_read(ws, LIMITS_YAML))
    alg_limits, alg_names, alg_groups = parse_joint_config_hpp(_read(ws, JOINT_CONFIG_HPP))
    hmi_limits, hmi_names, hmi_groups = parse_hmi_joint_defs(_read(ws, HMI_JOINT_DEFS_HPP))
    tr_names, tr_groups = parse_translate_joint_names(_read(ws, TRANSLATE_JOINT_NAMES_HPP))
    tr_constants = parse_translate_constants(_read(ws, TRANSLATE_CONSTANTS_HPP))
    ctrl_names, ctrl_groups = parse_controllers_yaml(_read(ws, CONTROLLERS_YAML))
    ctrl_eff_names, ctrl_eff_groups = parse_controllers_yaml(_read(ws, EFFORT_CONTROLLERS_YAML))

    checks = []

    def add(name, ok, note, warn=False):
        checks.append((name, ok, warn, note))

    urdf_set = set(urdf_joints)
    add("D3 URDF 受控关节数", len(urdf_joints) == 30,
        "共 %d 个（期望 30）" % len(urdf_joints))

    # ── 1. 关节名 ⊆ URDF（D4） ──
    for src, names in (("算法层", alg_names), ("HMI", hmi_names),
                       ("转译层", tr_names), ("控制器 yaml", ctrl_names),
                       ("力控控制器 yaml", ctrl_eff_names)):
        bad = sorted(names - urdf_set)
        add("D4 关节名 %s ⊆ URDF" % src, not bad,
            "齐全" if not bad else "非 URDF 关节: " + ",".join(bad))

    # ── 2. URDF 全覆盖（无漏配控制器） ──
    for src, names in (("controllers.yaml", ctrl_names),
                       ("effort_controllers.yaml", ctrl_eff_names)):
        miss = sorted(urdf_set - names)
        add("D4 %s 覆盖 URDF" % src, not miss,
            "30 关节全覆盖" if not miss else "未配控制器: " + ",".join(miss))

    # ── 3. 五组跨层有序一致 ──
    for g in GROUPS:
        ref = alg_groups.get(g, [])
        diffs = []

        def _cmp(src, got):
            if list(got) != ref:
                diffs.append("%s%s" % (
                    src, "" if len(got) == len(ref)
                    else "(个数%d≠%d)" % (len(got), len(ref))))

        _cmp("转译层", tr_groups.get(g, []))
        _cmp("HMI", hmi_groups.get(g, []))
        # 控制器 yaml：position / effort 两版各对应一个控制器（CTRL_TO_GROUP 控制器名→组）
        for yname, ygroups in (("controllers.yaml", ctrl_groups),
                               ("effort yaml", ctrl_eff_groups)):
            ctrls = [c for c, cg in ygroups.items() if CTRL_TO_GROUP.get(c) == g]
            if not ctrls:
                diffs.append("%s(缺控制器)" % yname)
            else:
                _cmp("%s/%s" % (yname, ",".join(ctrls)), ygroups[ctrls[0]])
        add("D3 组 %s 跨层一致" % g, not diffs,
            "%d 关节 ×6 源一致" % len(ref) if not diffs else "不一致: " + "; ".join(diffs))

    # ── 4a. 算法工作限位 ⊆ 物理限位 ──
    viol = []
    for name, (lo, hi) in sorted(alg_limits.items()):
        phys = phys_limits.get(name)
        if phys and (lo < phys[0] - 1e-6 or hi > phys[1] + 1e-6):
            viol.append("%s[%g,%g]∉物理[%g,%g]" % (name, lo, hi, phys[0], phys[1]))
    add("D3 算法限位 ⊆ 物理限位", not viol,
        "%d 关节均不超物理限位" % len(alg_limits) if not viol
        else "超出: " + "; ".join(viol))

    # ── 4b. HMI 显示限位 == 算法工作限位（容差 0.002） ──
    hmi_bad = []
    for name, (lo, hi) in sorted(hmi_limits.items()):
        alg = alg_limits.get(name)
        if alg is None:
            hmi_bad.append("%s(HMI 有算法无)" % name)
        elif abs(lo - alg[0]) > HMI_LIMIT_TOL or abs(hi - alg[1]) > HMI_LIMIT_TOL:
            hmi_bad.append("%s HMI[%g,%g]≠算法[%g,%g]" % (name, lo, hi, alg[0], alg[1]))
    alg_only = sorted(set(alg_limits) - set(hmi_limits))
    add("D3 HMI 限位==算法限位", not hmi_bad and not alg_only,
        "26 关节一致（夹指容差 %g）" % HMI_LIMIT_TOL if not hmi_bad and not alg_only
        else ("; ".join(hmi_bad) + ("; 算法有 HMI 无: " + ",".join(alg_only)
                                    if alg_only else "")))

    # ── 4c. 转译夹爪常量 == 算法夹爪限位 ──
    finger_pairs = [
        ("LEFT_FINGER_OPEN", "Joint_LeftArm7_to_LeftFinger1", "lower"),
        ("LEFT_FINGER_CLOSE", "Joint_LeftArm7_to_LeftFinger1", "upper"),
        ("RIGHT_FINGER_OPEN", "Joint_RightArm7_to_RightFinger1", "lower"),
        ("RIGHT_FINGER_CLOSE", "Joint_RightArm7_to_RightFinger1", "upper"),
    ]
    f_bad = []
    for const_name, jname, bound in finger_pairs:
        const_val = tr_constants.get(const_name)
        jlimit = alg_limits.get(jname)
        if const_val is None or jlimit is None:
            f_bad.append("%s 缺失" % const_name)
        else:
            idx = 0 if bound == "lower" else 1
            if abs(const_val - jlimit[idx]) > 1e-6:
                f_bad.append("%s=%g≠%s %s=%g" % (const_name, const_val, jname, bound, jlimit[idx]))
    add("D3 夹爪常量==算法限位", not f_bad,
        "开合目标均对齐夹指限位" if not f_bad else "; ".join(f_bad))

    return checks
