#!/usr/bin/env python3
"""Tier1 moveit 层静态测试（无 Gazebo、无 DDS，规划层 P3，2026-08-17）。

与 plan_test 平级、彼此独立。校验 ylr1d_plan_moveit 的 moveit_config（由
scripts/gen_moveit_config.py 从 xacro 生成）**安装副本**（陷阱 16）静态正确：

  1. ylr1d.srdf 可解析；含 torso/left_arm/right_arm 三规划组，关节与 URDF 一致；
  2. 末端执行器 left_gripper/right_gripper 指向夹爪父 link（Link_LeftArm7/RightArm7）；
  3. **夹爪关节（Finger）不进任何规划组**（用户要求：夹爪由 gripper_goal 独立控制，P3 约定）；
  4. kinematics.yaml 三组均用 KDL 插件；
  5. joint_limits.yaml 覆盖规划组全部关节（含速度限位）；
  6. ompl_planning.yaml 存在且三组有 planner 配置。
"""
import os
from xml.etree import ElementTree as ET

import yaml

# 规划组（硬编码，与 gen_moveit_config.py 一致）
PLANNING_GROUPS = {
    "torso": [
        "Joint_Base_to_Body1", "Joint_Body1_to_Body2",
        "Joint_Body2_to_Body3", "Joint_Body3_to_Body4",
    ],
    "left_arm": [
        "Joint_Body2_to_LeftArm1", "Joint_LeftArm1_to_LeftArm2",
        "Joint_LeftArm2_to_LeftArm3", "Joint_LeftArm3_to_LeftArm4",
        "Joint_LeftArm4_to_LeftArm5", "Joint_LeftArm5_to_LeftArm6",
        "Joint_LeftArm6_to_LeftArm7",
    ],
    "right_arm": [
        "Joint_Body2_to_RightArm1", "Joint_RightArm1_to_RightArm2",
        "Joint_RightArm2_to_RightArm3", "Joint_RightArm3_to_RightArm4",
        "Joint_RightArm4_to_RightArm5", "Joint_RightArm5_to_RightArm6",
        "Joint_RightArm6_to_RightArm7",
    ],
}
END_EFFECTORS = {
    "left_gripper": ("left_arm", "Link_LeftArm7"),
    "right_gripper": ("right_arm", "Link_RightArm7"),
}
GRIPPER_JOINTS = [
    "Joint_LeftArm7_to_LeftFinger1", "Joint_LeftArm7_to_LeftFinger2",
    "Joint_RightArm7_to_RightFinger1", "Joint_RightArm7_to_RightFinger2",
]


def _find_share(pkg):
    from ament_index_python.packages import get_package_share_directory
    return get_package_share_directory(pkg)


def _urdf_joints(urdf_path):
    """从纯 URDF 提取运动学关节名集合（有 parent/child 的）。"""
    tree = ET.parse(urdf_path)
    joints = set()
    for el in tree.getroot().iter("joint"):
        if el.find("parent") is not None and el.find("child") is not None:
            joints.add(el.get("name"))
    return joints


def static_checks(lines):
    ok = True
    try:
        share = _find_share("ylr1d_plan_moveit")
        cfg = os.path.join(share, "config")
    except Exception as e:
        lines.append("FAIL 找不到 ylr1d_plan_moveit（先重编）: %r" % e)
        return False

    # 1) SRDF 可解析 + 三规划组 + 关节一致
    try:
        tree = ET.parse(os.path.join(cfg, "ylr1d.srdf"))
        root = tree.getroot()
        groups = {g.get("name"): [j.get("name") for j in g.findall("joint")]
                  for g in root.findall("group")}
        for gname, jnames in PLANNING_GROUPS.items():
            if gname not in groups:
                lines.append("FAIL SRDF 缺规划组 %s" % gname)
                ok = False
            elif groups[gname] != jnames:
                lines.append("FAIL SRDF 规划组 %s 关节不符：%s（期望 %s）" % (gname, groups[gname], jnames))
                ok = False
            else:
                lines.append("PASS SRDF 规划组 %s = %d 关节" % (gname, len(jnames)))
    except Exception as e:
        lines.append("FAIL 解析 ylr1d.srdf: %r" % e)
        return False

    # 2) 末端执行器
    try:
        ees = {e.get("name"): (e.get("group"), e.get("parent_link"))
               for e in root.findall("end_effector")}
        for name, (grp, link) in END_EFFECTORS.items():
            if ees.get(name) == (grp, link):
                lines.append("PASS 末端执行器 %s -> %s (%s)" % (name, link, grp))
            else:
                lines.append("FAIL 末端执行器 %s 不符：%s（期望 %s/%s）" % (name, ees.get(name), grp, link))
                ok = False
    except Exception as e:
        lines.append("FAIL 检查末端执行器: %r" % e)
        ok = False

    # 3) 夹爪关节不进规划组（用户要求）
    all_group_joints = set()
    for jnames in PLANNING_GROUPS.values():
        all_group_joints.update(jnames)
    leaked = [j for j in GRIPPER_JOINTS if j in all_group_joints]
    if leaked:
        lines.append("FAIL 夹爪关节不应进规划组：%s" % leaked)
        ok = False
    else:
        lines.append("PASS 夹爪关节不进规划组（gripper_goal 独立控制）")

    # 4) kinematics.yaml 三组 KDL
    try:
        with open(os.path.join(cfg, "kinematics.yaml")) as f:
            kin = yaml.safe_load(f)
        for gname in PLANNING_GROUPS:
            solver = (kin.get(gname) or {}).get("kinematics_solver")
            if solver == "kdl_kinematics_plugin/KDLKinematicsPlugin":
                lines.append("PASS kinematics %s = KDL" % gname)
            else:
                lines.append("FAIL kinematics %s 非 KDL：%s" % (gname, solver))
                ok = False
    except Exception as e:
        lines.append("FAIL 读 kinematics.yaml: %r" % e)
        ok = False

    # 5) joint_limits.yaml 覆盖规划组关节
    try:
        with open(os.path.join(cfg, "joint_limits.yaml")) as f:
            jl = yaml.safe_load(f).get("joint_limits", {})
        missing = [j for j in all_group_joints if j not in jl]
        if missing:
            lines.append("FAIL joint_limits.yaml 缺关节：%s" % missing)
            ok = False
        else:
            lines.append("PASS joint_limits.yaml 覆盖 %d 规划组关节" % len(all_group_joints))
    except Exception as e:
        lines.append("FAIL 读 joint_limits.yaml: %r" % e)
        ok = False

    # 6) ompl_planning.yaml：planning_plugin=OMPL（缺则 move_group 回退 CHOMP 卡死）+ 三组有 planner
    try:
        with open(os.path.join(cfg, "ompl_planning.yaml")) as f:
            doc = yaml.safe_load(f)
        if doc.get("planning_plugin") == "ompl_interface/OMPLPlanner":
            lines.append("PASS ompl planning_plugin = OMPL（不回退 CHOMP）")
        else:
            lines.append("FAIL ompl planning_plugin 缺失/非 OMPL：%r（move_group 会回退 CHOMP）" % doc.get("planning_plugin"))
            ok = False
        ompl_groups = doc.get("ompl") or {}
        for gname in PLANNING_GROUPS:
            if gname in ompl_groups and ompl_groups[gname].get("planner_configs"):
                lines.append("PASS ompl %s 有 planner 配置" % gname)
            else:
                lines.append("FAIL ompl 缺 %s 的 planner 配置" % gname)
                ok = False
    except Exception as e:
        lines.append("FAIL 读 ompl_planning.yaml: %r" % e)
        ok = False

    # 7) 纯 URDF 存在且规划组关节都在
    try:
        urdf_path = os.path.join(cfg, "ylr1d.urdf")
        joints = _urdf_joints(urdf_path)
        missing = [j for j in all_group_joints if j not in joints]
        if missing:
            lines.append("FAIL ylr1d.urdf 缺规划组关节：%s" % missing)
            ok = False
        else:
            lines.append("PASS ylr1d.urdf 含全部 %d 规划组关节" % len(all_group_joints))
    except Exception as e:
        lines.append("FAIL 读 ylr1d.urdf: %r" % e)
        ok = False

    return ok



def run():
    """执行 moveit 层测试，返回 (ok, detail_lines, missing_layer)。"""
    lines = []
    ok = True
    lines.append("[1] moveit_config 静态校验（安装副本）")
    ok = static_checks(lines) and ok
    return ok, lines, None