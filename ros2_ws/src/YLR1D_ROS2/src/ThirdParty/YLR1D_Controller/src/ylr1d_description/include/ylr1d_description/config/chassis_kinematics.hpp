#ifndef YLR1D_DESCRIPTION__CONFIG__CHASSIS_KINEMATICS_HPP_
#define YLR1D_DESCRIPTION__CONFIG__CHASSIS_KINEMATICS_HPP_

#include <array>

namespace ylr1d_description {

// ── 底座运动学参数单一来源（自 translate constants.hpp 收敛）────────────
// 转译层 translate 与感知层高级感知 C1 轮式里程计共用。数值基准：docs/architecture.md 2.3；
// C1 落地时用 URDF 四轮布局推导自洽校验（纯平移 → Vx=车速、ω=0；纯旋转 →
// 车体 ω 与轮速满足 kChassisRotateRatio 关系）。
//
// 数值来源：
// - kChassisWheelPositions：URDF Joint_Base_to_<WheelF> origin.xyz（Link_Base 系）。
// - kChassisWheelDistance R = √(0.213²+0.16²) = 0.2664，且 1/R = 3.7538 = |kChassisRotateRatio|。
// - kChassisTranslateRatio = 0.0775 = 轮半径（wheel 网格半径实证 ±0.0775）。
//
// 实证边界：公式/参数已通过 Tier1 假数据冒烟（wheel_odometry）与
// translate 三模式自洽校验；Gazebo 实测底盘几乎不移动（URDF 无接触摩擦 → 严重打滑，
// 效率 <5%），LF 轮 offset 与设计模型 α=s 有偏差（docs/architecture.md:39 已记"左侧轮反转需调整"）
// ——数值层面的实跑验证被物理层/URDF 遗留问题阻塞，C1 里程计公式本身不受影响。

/// 四轮车体坐标 (x, y)，顺序 [RF, LF, RB, LB]（与 kJointGroups steering / wheels 一致）。
inline constexpr std::array<std::array<double, 2>, 4> kChassisWheelPositions = {{
    {-0.213, 0.160},   // RF
    {-0.213, -0.160},  // LF
    { 0.213, 0.160},   // RB
    { 0.213, -0.160},  // LB
}};

/// 轮到车体中心距离 R = √(0.213²+0.16²) = 0.2664 m = 1/|kChassisRotateRatio|。
inline constexpr double kChassisWheelDistance = 0.2664;

/// 原地旋转模式固定转向角 [RF, LF, RB, LB]。
/// 校验：在 C1 模型（α=转向角）下每轮 x·sinα − y·cosα = R（四轮一致）→ 纯旋转自洽；
/// 且 α = 轮位置极角 + π/2（四轮切向）。
inline constexpr std::array<double, 4> kChassisRotateSteering = {-2.2150, -0.9265, 2.2150, 0.9265};
/// 停车模式固定转向角 [RF, LF, RB, LB]（对角轮平行）。
inline constexpr std::array<double, 4> kChassisStopSteering = {-0.6443, 0.6443, -2.4973, 2.4973};
/// 旋转换算（translate）：轮角速度 = speed / (kChassisTranslateRatio × kChassisRotateRatio)。
/// 数值 = -1/R = -3.7538，负号使速度正时绕车体中心逆时针（C1 模型输出 ω = -speed）。
inline constexpr double kChassisRotateRatio = -3.7538;
/// 轮速换算（translate 平移）：轮角速度 = speed / kChassisTranslateRatio；= 轮半径 0.0775 m。
inline constexpr double kChassisTranslateRatio = 0.0775;

}  // namespace ylr1d_description

#endif  // YLR1D_DESCRIPTION__CONFIG__CHASSIS_KINEMATICS_HPP_
