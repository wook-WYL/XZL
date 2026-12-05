#ifndef YLR1D_PLAN_MOVEIT__TORSO_AIM_HPP_
#define YLR1D_PLAN_MOVEIT__TORSO_AIM_HPP_

// 躯干视觉瞄准解算器（纯 C++ 头，无 ROS 依赖；2026-08-20，P4 topic→action 改造）。
//
// 目标：给定目标点 P（Link_Base 系），求躯干 4 关节角 (d, yaw, tilt1, tilt2)，
// 使相机 Link_GlobalCameraSensor 的 +X 光轴射线穿过 P（3 方向 DOF：yaw + 两个
// 非共面 tilt 关节），相机-目标距离尽量贴近 aim_distance（软约束，升降 d 负责）。
// 若方向盲区（目标不可达）→ feasible=false，调用方拒绝目标。
//
// 链常量硬编码自 src/ylr1d_description/urdf/ylr1d.xacro（2026-08-20 与源码核对）：
//   Joint_Base_to_Body1            prismatic  axis(0,0,1) origin(-0.113,0,0.2)   rpy(0,0,-π)
//   Joint_Body1_to_Body2           revolute   axis(0,0,1) origin(0,0,0.326)     rpy(0,0,0)
//   Joint_Body2_to_Body3           revolute   axis(0,0,1) origin(0.01,0,0.2373) rpy(0,0,π)
//   Joint_Body3_to_Body4           revolute   axis(0,0,1) origin(0,0,0.05)      rpy(-π/2,0,-π)
//   Joint_Body4_to_GlobalCameraSensor fixed            origin(0.0567,-0.0675,0) rpy(1.569,0,0.0001)
// 限位单一来源：ylr1d_description/config/joint_config.hpp（jointLimitFor）。
//
// URDF 约定：T_parent_child = T_origin * T_joint(q)：
//   T_origin = Trans(xyz) * Rz(yaw_rpy)*Ry(pitch_rpy)*Rx(roll_rpy)（rpy 固定 Z-Y-X）；
//   旋转轴/平移轴表达在 joint 系（= 子系在 joint 原点处），母系表达 = R_origin * axis。
// 因此 Joint_Base_to_Body1 的轴在母系仍是 (0,0,1)（Rz(-π) 不改 z 轴）→ 升降沿 Link_Base +z。
// 与 move_group 的 /compute_fk（KDL）一致性由 --fk-self-test 模式对拍保证（兜底）。

#include <Eigen/Dense>

#include <array>
#include <cmath>
#include <cstddef>

#include <ylr1d_description/config/joint_config.hpp>

namespace ylr1d_plan_moveit {

/// 躯干 4 关节状态（顺序与 kTorsoJoints / SRDF torso 组一致）。
struct TorsoJoints {
  double lift{0.0};   // Joint_Base_to_Body1（棱柱，m）
  double yaw{0.0};    // Joint_Body1_to_Body2（rad）
  double tilt1{0.0};  // Joint_Body2_to_Body3（rad）
  double tilt2{0.0};  // Joint_Body3_to_Body4（rad）

  std::array<double, 4> asArray() const { return {lift, yaw, tilt1, tilt2}; }
  static TorsoJoints fromArray(const std::array<double, 4> & a) {
    return {a[0], a[1], a[2], a[3]};
  }
};

/// 相机位姿（Link_Base 系）。
struct TorsoPose {
  Eigen::Vector3d pos;   // 相机原点
  Eigen::Matrix3d rot;   // 相机姿态（列 = 相机 +X/+Y/+Z 在 Link_Base 系表达）
  Eigen::Vector3d ray() const { return rot.col(0); }  // 光轴单位方向（相机 +X）
};

inline Eigen::Matrix3d rotZ(double a) {
  const double c = std::cos(a), s = std::sin(a);
  Eigen::Matrix3d m;
  m << c, -s, 0.0, s, c, 0.0, 0.0, 0.0, 1.0;
  return m;
}

inline Eigen::Matrix3d rotX(double a) {
  const double c = std::cos(a), s = std::sin(a);
  Eigen::Matrix3d m;
  m << 1.0, 0.0, 0.0, 0.0, c, -s, 0.0, s, c;
  return m;
}

/// 躯干正运动学：4 关节 → 相机位姿（Link_Base 系）。纯数学，供解算器与 FK 自检用。
inline Eigen::Matrix4d frameFromRT(const Eigen::Matrix3d & R, const Eigen::Vector3d & p) {
  Eigen::Matrix4d M = Eigen::Matrix4d::Identity();
  M.block<3, 3>(0, 0) = R;
  M.block<3, 1>(0, 3) = p;
  return M;
}

/// Joint_Body4_to_GlobalCameraSensor 固定变换（Link_Body4 → 相机）。
inline Eigen::Matrix4d torsoCameraJoint() {
  return frameFromRT(rotZ(0.0001) * rotX(1.569), Eigen::Vector3d(0.0567, -0.0675, 0.0));
}

inline TorsoPose torsoFk(double lift, double yaw, double tilt1, double tilt2) {
  Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
  auto mul = [&T](const Eigen::Matrix4d & M) { T = T * M; };

  // T1 = Trans(-0.113,0,0.2) * Rz(-π) * Trans(0,0,lift)：轴在 joint 系 (0,0,1)，
  // 母系平移 = xyz + Rz(-π)*(0,0,lift) = xyz + (0,0,lift)。
  mul(frameFromRT(rotZ(-M_PI), Eigen::Vector3d(-0.113, 0.0, 0.2) + Eigen::Vector3d(0.0, 0.0, lift)));
  // T2 = Trans(0,0,0.326) * Rz(yaw)
  mul(frameFromRT(rotZ(yaw), Eigen::Vector3d(0.0, 0.0, 0.326)));
  // T3 = Trans(0.01,0,0.2373) * Rz(π) * Rz(tilt1)
  mul(frameFromRT(rotZ(M_PI) * rotZ(tilt1), Eigen::Vector3d(0.01, 0.0, 0.2373)));
  // T4 = Trans(0,0,0.05) * Rz(-π)*Rx(-π/2) * Rz(tilt2)
  mul(frameFromRT(rotZ(-M_PI) * rotX(-M_PI / 2.0) * rotZ(tilt2), Eigen::Vector3d(0.0, 0.0, 0.05)));
  // T5 = Trans(0.0567,-0.0675,0) * Rz(0.0001)*Rx(1.569)
  mul(torsoCameraJoint());

  TorsoPose p;
  p.pos = T.block<3, 1>(0, 3);
  p.rot = T.block<3, 3>(0, 0);
  return p;
}

/// 关节限位（单一来源 ylr1d_description/joint_config.hpp）。
inline TorsoJoints torsoLimitsLo() {
  return {ylr1d_description::jointLimitFor("Joint_Base_to_Body1").lower,
          ylr1d_description::jointLimitFor("Joint_Body1_to_Body2").lower,
          ylr1d_description::jointLimitFor("Joint_Body2_to_Body3").lower,
          ylr1d_description::jointLimitFor("Joint_Body3_to_Body4").lower};
}
inline TorsoJoints torsoLimitsHi() {
  return {ylr1d_description::jointLimitFor("Joint_Base_to_Body1").upper,
          ylr1d_description::jointLimitFor("Joint_Body1_to_Body2").upper,
          ylr1d_description::jointLimitFor("Joint_Body2_to_Body3").upper,
          ylr1d_description::jointLimitFor("Joint_Body3_to_Body4").upper};
}


/// 求解结果。
struct AimResult {
  bool feasible{false};       // 光轴射线能穿过目标（方向盲区判定）
  TorsoJoints q;              // 解（已钳位到限位内）
  double distance{0.0};       // 相机-目标沿光轴距离 t=(P-O)·u（m）
  double ray_error{0.0};      // 光轴到目标的最小垂直距离（m），<kRayTol 判可行
};

/// 单起点 LM 求解（Levenberg-Marquardt + 数值 Jacobian）。
/// 返回该起点的最优解（best-effort，不判可行）。
inline AimResult solveTorsoAimFrom(const Eigen::Vector3d & target, double aim_distance,
                                   const TorsoJoints & q_init) {
  AimResult out;
  const TorsoJoints lo = torsoLimitsLo();
  const TorsoJoints hi = torsoLimitsHi();

  auto clamp = [&](TorsoJoints & q) {
    q.lift  = std::min(std::max(q.lift,  lo.lift),  hi.lift);
    q.yaw   = std::min(std::max(q.yaw,   lo.yaw),   hi.yaw);
    q.tilt1 = std::min(std::max(q.tilt1, lo.tilt1), hi.tilt1);
    q.tilt2 = std::min(std::max(q.tilt2, lo.tilt2), hi.tilt2);
  };

  const double w_dist = 1.0;    // 距离软约束权重
  const double w_reg = 0.02;    // 正则（就近位形，破零空间）

  // 残差：8 行 = [ray 3] + [dist 1] + [reg 4]
  auto residual = [&](const TorsoJoints & q, Eigen::VectorXd & r) {
    const TorsoPose pose = torsoFk(q.lift, q.yaw, q.tilt1, q.tilt2);
    const Eigen::Vector3d u = pose.ray();
    const Eigen::Vector3d w = target - pose.pos;
    const double t = w.dot(u);
    r.resize(8);
    r.head<3>() = w - t * u;                          // 光轴到目标垂直残差
    r[3] = w_dist * (t - aim_distance);               // 距离软约束
    r[4] = w_reg * (q.lift  - q_init.lift);
    r[5] = w_reg * (q.yaw   - q_init.yaw);
    r[6] = w_reg * (q.tilt1 - q_init.tilt1);
    r[7] = w_reg * (q.tilt2 - q_init.tilt2);
  };

  TorsoJoints q = q_init;
  clamp(q);
  Eigen::VectorXd r;
  residual(q, r);
  double lambda = 1e-3;
  constexpr int kMaxIter = 120;
  constexpr double kStepTol = 1e-7;

  for (int iter = 0; iter < kMaxIter; ++iter) {
    // 数值 Jacobian（8x4）；asArray() 返回临时副本，扰动须逐字段写回
    Eigen::MatrixXd J(8, 4);
    const double eps = 1e-6;
    for (size_t j = 0; j < 4; ++j) {
      TorsoJoints qp = q;
      switch (j) {
        case 0: qp.lift  += eps; break;
        case 1: qp.yaw   += eps; break;
        case 2: qp.tilt1 += eps; break;
        default: qp.tilt2 += eps; break;
      }
      Eigen::VectorXd rp;
      residual(qp, rp);
      J.col(static_cast<Eigen::Index>(j)) = (rp - r) / eps;
    }
    // LM： (JᵀJ + λ·diag(JᵀJ)) Δq = -Jᵀ r
    Eigen::MatrixXd A = J.transpose() * J;
    A.diagonal().array() += lambda * A.diagonal().array().max(1e-12);
    Eigen::VectorXd g = -J.transpose() * r;
    Eigen::VectorXd dq = A.ldlt().solve(g);
    if (!dq.allFinite()) break;

    TorsoJoints qn = q;
    qn.lift  += dq[0];
    qn.yaw   += dq[1];
    qn.tilt1 += dq[2];
    qn.tilt2 += dq[3];
    clamp(qn);
    Eigen::VectorXd rn;
    residual(qn, rn);
    if (rn.norm() < r.norm()) {
      q = qn;
      r = rn;
      lambda = std::max(lambda * 0.4, 1e-8);
      if (dq.norm() < kStepTol) break;
    } else {
      lambda = std::min(lambda * 6.0, 1e3);
      if (lambda > 1e2 && iter > 30) break;  // 停滞：接受当前 best-effort
    }
    if (r.norm() < 1e-6) break;
  }

  // 结果评定
  const TorsoPose pose = torsoFk(q.lift, q.yaw, q.tilt1, q.tilt2);
  const Eigen::Vector3d u = pose.ray();
  const Eigen::Vector3d w = target - pose.pos;
  const double t = w.dot(u);
  out.q = q;
  out.distance = t;
  out.ray_error = (w - t * u).norm();
  return out;
}

/// 躯干瞄准求解（多起点 LM + 数值 Jacobian）。
/// 目标点（Link_Base 系，m）；aim_distance：期望观测距离（软约束，m，>0）；
/// q_init：起始位形（一般用当前关节角）。多起点：方位角引导 yaw（相机 +X 静止朝 -X，
/// 需 yaw≈bearing+π 才朝目标）+ 若干备选，取 ray_error 最小者；可行判定：
/// ray_error<3cm 且 0.05m<距离<8m（方向盲区 → feasible=false）。
inline AimResult solveTorsoAim(const Eigen::Vector3d & target, double aim_distance,
                               const TorsoJoints & q_init) {
  const TorsoJoints lo = torsoLimitsLo();
  const TorsoJoints hi = torsoLimitsHi();
  auto clampYaw = [&](double y) { return std::min(std::max(y, lo.yaw), hi.yaw); };

  // 起点集合：原初始位形 + 方位角引导 ± 0.6 + ±π
  const Eigen::Vector3d O = torsoFk(q_init.lift, q_init.yaw, q_init.tilt1, q_init.tilt2).pos;
  const double bearing = std::atan2(target.y() - O.y(), target.x() - O.x());
  std::vector<TorsoJoints> starts;
  starts.push_back(q_init);
  for (const double dy : {0.0, 0.6, -0.6}) {
    TorsoJoints s = q_init;
    s.yaw = clampYaw(bearing + M_PI + dy);
    starts.push_back(s);
  }
  {
    TorsoJoints s = q_init;
    s.yaw = clampYaw(M_PI);
    starts.push_back(s);
    s.yaw = clampYaw(-M_PI);
    starts.push_back(s);
  }

  AimResult best;
  best.ray_error = 1e9;
  for (const auto & s : starts) {
    const AimResult r = solveTorsoAimFrom(target, aim_distance, s);
    if (r.ray_error < best.ray_error) best = r;
  }

  const double t = best.distance;
  best.feasible = best.ray_error < 0.03 && t > 0.05 && t < 8.0;
  return best;
}
}  // namespace ylr1d_plan_moveit

#endif  // YLR1D_PLAN_MOVEIT__TORSO_AIM_HPP_