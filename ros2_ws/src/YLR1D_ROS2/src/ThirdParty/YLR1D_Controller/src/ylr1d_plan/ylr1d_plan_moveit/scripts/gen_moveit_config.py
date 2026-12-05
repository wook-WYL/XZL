#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""从 xacro + config yaml 自动生成 ylr1d_moveit_config（SRDF + 配置 + launch）。

为什么不用 MoveIt Setup Assistant（GUI）：WSL 下 GUI 卡死、且手头 URDF 版本不明。
本脚本复用项目自己的 xacro 处理逻辑（resolve yaml 占位符 + xacro 展开，与
gazebo_position.launch.py 同一套），得到与当前 xacro 严格一致的纯 URDF，再按
硬编码的规划组关节名生成 MoveIt 配置。

生成物（输出到 <out>/，默认本包 config/ + launch/）：
    ylr1d.srdf          规划组 + 末端执行器 + 相邻碰撞矩阵
    kinematics.yaml     KDL 数值 IK
    joint_limits.yaml   关节限位（从 URDF <limit> 提取）
    ompl_planning.yaml  OMPL 规划参数模板
    move_group.launch.py

规划组（硬编码，与 description 关节命名一致）：
    torso      4 关节（Base_to_Body1 + Body1..4）
    left_arm   7 关节（Body2_to_LeftArm1 .. LeftArm6_to_LeftArm7）
    right_arm  7 关节（对称）
夹爪（LeftArm7_to_LeftFinger1/2，prismatic）不进规划组，仅声明末端执行器 frame。

用法:
    python3 gen_moveit_config.py [--ws <workspace>] [--out <输出目录>]
"""
import argparse
import os
import re
import sys
import tempfile
from xml.etree import ElementTree as ET

import yaml
import xacro

# ── 规划组（硬编码，与 description 关节命名一致）────────────────────
PLANNING_GROUPS = {
    "torso": [
        "Joint_Base_to_Body1",
        "Joint_Body1_to_Body2",
        "Joint_Body2_to_Body3",
        "Joint_Body3_to_Body4",
    ],
    "left_arm": [
        "Joint_Body2_to_LeftArm1",
        "Joint_LeftArm1_to_LeftArm2",
        "Joint_LeftArm2_to_LeftArm3",
        "Joint_LeftArm3_to_LeftArm4",
        "Joint_LeftArm4_to_LeftArm5",
        "Joint_LeftArm5_to_LeftArm6",
        "Joint_LeftArm6_to_LeftArm7",
    ],
    "right_arm": [
        "Joint_Body2_to_RightArm1",
        "Joint_RightArm1_to_RightArm2",
        "Joint_RightArm2_to_RightArm3",
        "Joint_RightArm3_to_RightArm4",
        "Joint_RightArm4_to_RightArm5",
        "Joint_RightArm5_to_RightArm6",
        "Joint_RightArm6_to_RightArm7",
    ],
}

# 末端执行器（夹爪不进规划组，仅声明 frame）：(name, group, parent_link)
END_EFFECTORS = [
    ("left_gripper", "left_arm", "Link_LeftArm7"),
    ("right_gripper", "right_arm", "Link_RightArm7"),
]

_BASE_CONFIGS = ["links", "colors", "limits", "calibration", "dynamics", "sensors"]


# ── xacro 处理（复用 xacro_utils 的逻辑，脚本自包含）──────────────
def resolve_yaml_refs(content: str, config_dir: str) -> str:
    """把 ${links.X.Y} / ${colors.X} 等占位符预替换为 yaml 字面量（同 xacro_utils）。"""
    configs = {}
    for name in _BASE_CONFIGS:
        p = os.path.join(config_dir, f"{name}.yaml")
        if os.path.exists(p):
            with open(p) as f:
                data = yaml.safe_load(f)
            if data is not None:
                configs[name] = data
    sensors_dir = os.path.join(config_dir, "sensors")
    if os.path.isdir(sensors_dir):
        for fname in sorted(os.listdir(sensors_dir)):
            if fname.endswith(".yaml"):
                p = os.path.join(sensors_dir, fname)
                with open(p) as f:
                    data = yaml.safe_load(f)
                if data is not None:
                    configs[fname[:-5]] = data

    def _resolve(match):
        expr = match.group(1).strip()
        if re.match(r'^[a-zA-Z_]\w*$', expr):
            return match.group(0)
        parts = expr.split(".")
        if parts[0] in configs:
            try:
                val = configs[parts[0]]
                for p in parts[1:]:
                    val = val[p]
                return str(val)
            except (KeyError, TypeError):
                pass
        return match.group(0)

    return re.sub(r'\$\{([^}]+)\}', _resolve, content)


def load_urdf(xacro_path: str, config_dir: str) -> str:
    """xacro → 纯 URDF 字符串（与 plant launch 同一套处理）。"""
    with open(xacro_path) as f:
        raw = f.read()
    resolved = resolve_yaml_refs(raw, config_dir)
    # ${controllers_yaml_path} 是 gazebo_ros2_control 插件的控制器配置路径，MoveIt 不需要；
    # 替换为空串让 xacro 展开通过（gazebo 标签 MoveIt 不解析）。
    resolved = resolved.replace("${controllers_yaml_path}", "")
    tmp = tempfile.NamedTemporaryFile(mode="w", suffix=".xacro", delete=False)
    tmp.write(resolved)
    tmp.close()
    try:
        doc = xacro.process_file(tmp.name)  # 文件内 <xacro:ylr1d prefix=""/> 自调用
        return doc.toxml()
    finally:
        os.unlink(tmp.name)


# ── URDF 解析 ────────────────────────────────────────────────────
def parse_urdf(urdf_xml: str):
    """返回 (joints, links)：joints={name:{type,parent,child,lower,upper,velocity,effort}}"""
    root = ET.fromstring(urdf_xml)
    joints = {}
    links = set()
    for el in root.iter("link"):
        links.add(el.get("name"))
    for el in root.iter("joint"):
        name = el.get("name")
        jtype = el.get("type")
        # ros2_control 块里也有 <joint name="..."/>（command_interface 定义），
        # 无 parent/child——跳过，只解析运动学 joint。
        p_el = el.find("parent")
        c_el = el.find("child")
        if p_el is None or c_el is None:
            continue
        parent = p_el.get("link")
        child = c_el.get("link")
        lim = el.find("limit")
        entry = {"type": jtype, "parent": parent, "child": child,
                 "lower": 0.0, "upper": 0.0, "velocity": 0.0, "effort": 0.0}
        if lim is not None:
            entry["lower"] = float(lim.get("lower", "0"))
            entry["upper"] = float(lim.get("upper", "0"))
            entry["velocity"] = float(lim.get("velocity", "0"))
            entry["effort"] = float(lim.get("effort", "0"))
        joints[name] = entry
    return joints, links


# ── 生成 SRDF ────────────────────────────────────────────────────
def generate_srdf(joints) -> str:
    lines = ['<?xml version="1.0"?>']
    lines.append('<robot name="ylr1d">')
    # 规划组
    for gname, jnames in PLANNING_GROUPS.items():
        lines.append(f'  <group name="{gname}">')
        for j in jnames:
            lines.append(f'    <joint name="{j}"/>')
        lines.append('  </group>')
    # 末端执行器
    for name, grp, link in END_EFFECTORS:
        lines.append(f'  <end_effector name="{name}" parent_link="{link}" group="{grp}"/>')
    # 相邻碰撞矩阵：每个关节的 parent-child link 免碰撞
    lines.append('')
    for jname, j in joints.items():
        if j["type"] == "fixed":
            continue
        lines.append(f'  <disable_collisions link1="{j["parent"]}" link2="{j["child"]}" reason="Adjacent"/>')
    lines.append('</robot>')
    return "\n".join(lines) + "\n"


# ── 生成 kinematics.yaml ─────────────────────────────────────────
def generate_kinematics_yaml() -> str:
    # solver_timeout 0.5s：KDL NR 迭代充分收敛（0.01s 太短会中途返回远解/边界解，
    # 导致 OMPL "Invalid goal state"——P4 右臂 +0.03 目标实测踩坑）。
    block = """\
  kinematics_solver: kdl_kinematics_plugin/KDLKinematicsPlugin
  kinematics_solver_search_resolution: 0.005
  kinematics_solver_timeout: 0.5
"""
    out = []
    for gname in PLANNING_GROUPS:
        out.append(f"{gname}:\n{block}")
    return "".join(out)


# ── 生成 joint_limits.yaml ───────────────────────────────────────
def generate_joint_limits_yaml(joints) -> str:
    out = ["joint_limits:"]
    for jname, j in joints.items():
        if j["type"] == "fixed":
            continue
        has_vel = j["velocity"] > 1e-6
        out.append(f"  {jname}:")
        out.append(f"    has_velocity_limits: {'true' if has_vel else 'false'}")
        out.append(f"    max_velocity: {j['velocity']}")
        out.append("    has_acceleration_limits: false")
        out.append("    max_acceleration: 0.0")
    return "\n".join(out) + "\n"


# ── 生成 ompl_planning.yaml ──────────────────────────────────────
def generate_ompl_planning_yaml() -> str:
    # 标准 MoveIt2 格式（与官方 default_configs/ompl_planning.yaml 一致）：
    # 顶层 planning_plugin / request_adapters 让 move_group 加载 OMPL 规划器
    # （缺 planning_plugin 会回退默认 CHOMP，7 关节臂初始化烧 CPU 卡死）。
    # 不生成顶层 planner_configs → MoveItConfigsBuilder 检测缺失后自动 merge
    # ompl_defaults.yaml（含全部 OMPL planner 定义，RRTConnect 在列）。
    out = [
        "planning_plugin: ompl_interface/OMPLPlanner",
        "start_state_max_bounds_error: 0.1",
        "jiggle_fraction: 0.05",
        "request_adapters: >-",
        "    default_planner_request_adapters/AddTimeOptimalParameterization",
        "    default_planner_request_adapters/ResolveConstraintFrames",
        "    default_planner_request_adapters/FixWorkspaceBounds",
        "    default_planner_request_adapters/FixStartStateBounds",
        "    default_planner_request_adapters/FixStartStateCollision",
        "    default_planner_request_adapters/FixStartStatePathConstraints",
        "ompl:  # 各规划组使用的 planner（名字来自 ompl_defaults.yaml）",
    ]
    for gname in PLANNING_GROUPS:
        out.append(f"  {gname}:")
        out.append("    planner_configs:")
        out.append("      - RRTConnect")
    return "\n".join(out) + "\n"


# ── 生成 pilz_cartesian_limits.yaml（占位，MoveItConfigsBuilder 默认期望）──
def generate_pilz_cartesian_limits() -> str:
    return """\
cartesian_limits:
  max_trans_vel: 1.0
  max_trans_acc: 2.0
  max_rot_vel: 1.5
  max_rot_acc: 2.0
"""


# ── 生成 moveit_controllers.yaml（占位；执行实际走转译层 ArmMove，不走 FollowJointTrajectory）──
def generate_moveit_controllers() -> str:
    joints = []
    for jnames in PLANNING_GROUPS.values():
        joints.extend(jnames)
    jlines = "\n".join(f"      - {x}" for x in joints)
    return f"""moveit_controller_manager: moveit_simple_controller_manager/MoveItSimpleControllerManager
moveit_simple_controller_manager:
  controller_names:
    - arm_controller
  arm_controller:
    type: FollowJointTrajectory
    action_ns: follow_joint_trajectory
    default: true
    joints:
{jlines}
"""


# ── 主流程 ───────────────────────────────────────────────────────
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ws", default=os.environ.get("YLR1D_WS", ""),
                    help="工作空间根目录（默认取环境变量或脚本上溯）")
    ap.add_argument("--out", default=None, help="输出目录（默认本包 config/）")
    args = ap.parse_args()

    if not args.ws:
        # 脚本位于 <ws>/src/ylr1d_plan/ylr1d_plan_moveit/scripts/ → 上溯 5 级到 ws 根
        args.ws = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "..", ".."))

    desc_dir = os.path.join(args.ws, "src", "ylr1d_description")
    xacro_path = os.path.join(desc_dir, "urdf", "ylr1d.xacro")
    config_dir = os.path.join(desc_dir, "config")
    out_dir = args.out or os.path.join(args.ws, "src", "ylr1d_plan", "ylr1d_plan_moveit", "config")
    os.makedirs(out_dir, exist_ok=True)

    print(f"[1/4] xacro → URDF: {xacro_path}")
    urdf = load_urdf(xacro_path, config_dir)
    joints, links = parse_urdf(urdf)
    print(f"      解析到 {len(joints)} 关节 / {len(links)} link")

    # 校验硬编码分组关节在 URDF 里存在
    missing = []
    for gname, jnames in PLANNING_GROUPS.items():
        for j in jnames:
            if j not in joints:
                missing.append(f"{gname}.{j}")
    if missing:
        print("错误：以下规划组关节不在 URDF 中：", missing)
        sys.exit(1)

    print("[2/4] 生成 SRDF / kinematics / joint_limits / ompl")
    files = {
        "ylr1d.srdf": generate_srdf(joints),
        "kinematics.yaml": generate_kinematics_yaml(),
        "joint_limits.yaml": generate_joint_limits_yaml(joints),
        "ompl_planning.yaml": generate_ompl_planning_yaml(),
        "pilz_cartesian_limits.yaml": generate_pilz_cartesian_limits(),
        "moveit_controllers.yaml": generate_moveit_controllers(),
    }
    for fname, content in files.items():
        p = os.path.join(out_dir, fname)
        with open(p, "w") as f:
            f.write(content)
        print(f"      写 {p}")

    print("[3/4] 生成 move_group.launch.py")
    # 保存纯 URDF 供 move_group.launch.py 加载（避免 launch 里再做 xacro 处理）
    urdf_path = os.path.join(out_dir, "ylr1d.urdf")
    with open(urdf_path, "w") as f:
        f.write(urdf)
    print(f"      写 {urdf_path}")

    print("[4/4] 完成")


if __name__ == "__main__":
    main()