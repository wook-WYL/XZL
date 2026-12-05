#ifndef YLR1D_TRANSLATE__CONSTANTS_HPP_
#define YLR1D_TRANSLATE__CONSTANTS_HPP_

#include "ylr1d_description/config/chassis_kinematics.hpp"

#include <array>

namespace ylr1d_translate {
namespace constants {

// ── ChassisMove.mode ────────────────────────────────
constexpr int8_t MODE_TRANSLATE = 0;  // 平移：四轮同向、同速
constexpr int8_t MODE_ROTATE = 1;     // 原地旋转：固定转向角
constexpr int8_t MODE_STOP = 2;       // 停车：固定转向角、轮速 0

// ── ArmMove.part / GripperMove.part ─────────────────
// part 语义见 action/*.action 注释与 joint_names.hpp kPartJoints（0=躯干 1=左臂 2=右臂；
// GripperMove 0=左 1=右）。节点侧校验 part 合法性（见 translate_node.cpp goal 回调）。
constexpr int8_t GRIPPER_LEFT = 0;  // 左夹爪

// 夹指开合目标位置（棱柱关节，单位 m）
constexpr double LEFT_FINGER_OPEN = -0.014;   // 左夹爪开
constexpr double LEFT_FINGER_CLOSE = 0.0;     // 左夹爪关
constexpr double RIGHT_FINGER_OPEN = 0.0;     // 右夹爪开
constexpr double RIGHT_FINGER_CLOSE = 0.014;  // 右夹爪关

// ── 底座运动学参数（单一来源 ylr1d_description chassis_kinematics.hpp）─────────
// 此处经 constexpr 别名引用（转译层与感知层 C1 轮式里程计共用同一来源）。
inline constexpr const auto & ROTATE_STEERING = ylr1d_description::kChassisRotateSteering;   // [RF, LF, RB, LB] 原地旋转固定转向角
inline constexpr const auto & STOP_STEERING  = ylr1d_description::kChassisStopSteering;      // [RF, LF, RB, LB] 停车固定转向角
inline constexpr double ROTATE_RATIO   = ylr1d_description::kChassisRotateRatio;             // 车体角速度 ω = ROTATE_RATIO × 轮速
inline constexpr double TRANSLATE_RATIO = ylr1d_description::kChassisTranslateRatio;         // 车轮角速度 ω = TRANSLATE_RATIO × 车速

// ── 到位容差 / 超时 ────────────────────────────────
constexpr double TURN_TOL = 0.03;    // 转向到位容差 (rad)
constexpr double ARM_TOL = 0.02;     // 机械臂到位容差 (rad)
constexpr double GRIPPER_TOL = 0.002;// 夹爪到位容差 (m)；夹指行程仅 0.014，须远小于行程
constexpr double ARM_TIMEOUT = 30.0; // 机械臂 / 夹爪到位超时 (s)
constexpr double LOOP_DT = 0.05;     // 控制 / 检查循环周期 (s)

// ── 鲁棒性超时（防 action 挂死）────────────────────
// 底盘"先转向"阶段超时：转向依赖 /perception/sensors/joint_states 判定到位，若数据缺失则永不满足，
// 故设硬超时避免 goal 永久挂起（T1）。
constexpr double STEER_TIMEOUT = 30.0;    // 转向到位总超时 (s)——2026-08-16 从 10 放宽：
//    nav2 连续 cmd_vel 经 bridge 分段时 ROTATE/TRANSLATE 交替会重置转向阶段（T1 超时 22 次/导航），
//    转向本身很快（~1.3s sim 转 4.4 rad），10s 在 goal 交替下不够；30s 覆盖交替期间的转向完成。
// /perception/sensors/joint_states 断流判定：超过该时长未收到新帧视为下层数据流中断（T2）。
constexpr double JOINT_STALE_TIMEOUT = 2.0;

}  // namespace constants
}  // namespace ylr1d_translate

#endif  // YLR1D_TRANSLATE__CONSTANTS_HPP_
