// 算法层纯单元测试（零 ROS，脱离 ROS2 可直接运行）。
// 覆盖 5 组纯控制器节点（无 plant）的核心行为：
//   1) compute 行为：期望==反馈 → u≈0；期望>反馈 → u>0
//   2) 参数路由（controller.* 命名）：whole / joints_list（切片广播）/ joints_<j> / gripper_list / output_limit
//   3) 异常：未知 key、维度错 → invalid_argument；空反馈合法
// 移植自 tmp/verify_left_arm.cpp 并通用化为 5 组；由 ylr1d_test 的 algorithm
// 测试调度（ros2 run ylr1d_algorithm algorithm_unit_test，检查退出码）。
// plant 限幅测试已随 plant 迁移至 ylr1d_plant 仿真组件（物理层）。
#include "ylr1d_algorithm/steering_node.hpp"
#include "ylr1d_algorithm/wheel_node.hpp"
#include "ylr1d_algorithm/torso_node.hpp"
#include "ylr1d_algorithm/left_arm_node.hpp"
#include "ylr1d_algorithm/right_arm_node.hpp"

#include <Eigen/Dense>

#include <cmath>
#include <cstddef>
#include <cstdio>
#include <stdexcept>

using namespace ylr1d_algorithm;

namespace {

// 无夹爪组的 gripper_start 标记
constexpr std::size_t kNoGripper = static_cast<std::size_t>(-1);

int g_fail = 0;

void check(bool cond, const char * msg) {
  std::printf("  [%s] %s\n", cond ? "OK" : "FAIL", msg);
  if (!cond) ++g_fail;
}

// 通用组测试：位置/速度型统一入口。
//   n                 组内关节数
//   is_position       位置型（1/s²，有 whole P=1 前馈）还是速度型（1/s，无 whole）
//   joint_broadcast_n joints_list.kp 广播切片的单元数（臂=臂关节数 7，其余=全组 n）
//   gripper_start     夹爪起始下标（无夹爪组传 SIZE_MAX）
template <typename CtrlT>
void test_group(const char * name, std::size_t n, bool is_position,
                std::size_t joint_broadcast_n, std::size_t gripper_start) {
  CtrlT c;
  c.configure();
  c.initialize();
  const double dt = 0.01;

  std::printf("== %s ==\n", name);
  Eigen::VectorXd desired = Eigen::VectorXd::Constant(n, 0.1);

  // 1) compute 行为
  Eigen::VectorXd fb = Eigen::VectorXd::Constant(n, 0.1);
  Eigen::VectorXd u = c.compute(desired, fb, dt);
  check(u.size() == static_cast<Eigen::Index>(n), "u dimension == n");
  check(u.cwiseAbs().maxCoeff() < 1e-9, "desired==feedback -> u≈0");
  fb = Eigen::VectorXd::Zero(n);
  u = c.compute(desired, fb, dt);
  check(u[0] > 0.0, "desired>feedback -> u>0");

  // 2) 参数路由（controller.<控制器>.<参数>）
  if (is_position) {
    c.set_param("controller.whole.kp", Eigen::VectorXd::Constant(1, 2.0));
    check(std::abs(c.get_param("controller.whole.kp")[0] - 2.0) < 1e-9,
          "whole.kp scalar set/get");
  } else {
    bool threw = false;
    try {
      c.set_param("controller.whole.kp", Eigen::VectorXd::Constant(1, 1.0));
    } catch (const std::invalid_argument &) {
      threw = true;
    }
    check(threw, "velocity-type: whole.kp rejected (no whole unit)");
  }
  // joints_list：m 维按切片广播到 m 个单元
  Eigen::VectorXd jkp = Eigen::VectorXd::Constant(joint_broadcast_n, 200.0);
  c.set_param("controller.joints_list.kp", jkp);
  check(std::abs(c.get_param("controller.joints_0.kp")[0] - 200.0) < 1e-9,
        "joints_list slice -> joints_0");
  check(std::abs(c.get_param("controller.joints_1.kp")[0] - 200.0) < 1e-9,
        "joints_list slice -> joints_1");
  // joints_<j>：单关节覆盖
  c.set_param("controller.joints_1.kp", Eigen::VectorXd::Constant(1, 5.0));
  check(std::abs(c.get_param("controller.joints_1.kp")[0] - 5.0) < 1e-9,
        "joints_<j> override");
  // 标量广播恢复
  c.set_param("controller.joints_list.kp", Eigen::VectorXd::Constant(1, 150.0));
  check(std::abs(c.get_param("controller.joints_2.kp")[0] - 150.0) < 1e-9,
        "joints_list scalar broadcast");
  // 裸 output_limit（组合自身参数）→ 广播到关节
  c.set_param("controller.output_limit", Eigen::VectorXd::Constant(1, 9.0));
  check(std::abs(c.get_param("controller.joints_0.output_limit")[0] - 9.0) < 1e-9,
        "output_limit broadcast");
  if (gripper_start < n) {
    // 夹爪专用参数：gripper_list 2 维按切片；裸 output_limit 广播只到臂关节（7/8 保持默认 0.5）
    Eigen::VectorXd gkp(2);
    gkp << 30.0, 40.0;
    c.set_param("controller.gripper_list.kp", gkp);
    check(std::abs(c.get_param("controller.joints_7.kp")[0] - 30.0) < 1e-9,
          "gripper_list slice -> gripper_0");
    check(std::abs(c.get_param("controller.joints_8.kp")[0] - 40.0) < 1e-9,
          "gripper_list slice -> gripper_1");
    check(std::abs(c.get_param("controller.joints_8.output_limit")[0] - 0.5) < 1e-9,
          "gripper output_limit untouched by broadcast");
  }

  // 3) 异常
  bool threw = false;
  try {
    c.set_param("bad.param", Eigen::VectorXd::Constant(1, 1.0));
  } catch (const std::invalid_argument &) {
    threw = true;
  }
  check(threw, "unknown key throws invalid_argument");
  threw = false;
  try {
    c.set_param("controller.joints_list.kp", Eigen::VectorXd::Constant(n - 1, 1.0));
  } catch (const std::invalid_argument &) {
    threw = true;
  }
  check(threw, "wrong dim throws invalid_argument");
  c.compute(desired, Eigen::VectorXd(), dt);  // 空反馈合法（按零向量处理）
  check(true, "empty feedback legal");
}

// 4) D 项用反馈速度（compute_with_velocity，速度阻尼 -kd·v，A-lite 模型速度）。
void test_velocity_damping() {
  std::printf("== velocity damping ==\n");
  const double dt = 0.01;

  // 单元层（ControllerT<PidLaw>）：P/I 失效（kp=ki=0）、kd=5、不限幅
  // → 非空速度时输出 = -kd·v；空速度回落误差差分（error=0 → D=0 → u=0）。
  {
    ControllerT<PidLaw> pid;
    pid.configure(PidLaw::Params{0.0, 0.0, 5.0, 0.0});
    pid.initialize();
    const Eigen::VectorXd zero = Eigen::VectorXd::Constant(1, 0.0);
    Eigen::VectorXd u = pid.compute_with_velocity(zero, zero, Eigen::VectorXd::Constant(1, 2.0), dt);
    check(std::abs(u[0] - (-10.0)) < 1e-9, "PidLaw: u == -kd*v == -10 (velocity damping)");
    u = pid.compute_with_velocity(zero, zero, Eigen::VectorXd(), dt);
    check(std::abs(u[0]) < 1e-9, "PidLaw: empty velocity falls back to error-diff (u==0)");
  }

  // 组合层（SteeringController，位置组 P=1 前馈 → 逐关节 PID）：
  // desired == fb_pos == 0、仅关节 0 有速度 2 → 关节 0 输出 -kd*v，其余关节 0。
  {
    SteeringController c;
    c.initialize();
    c.set_param("controller.joints_list.kp", Eigen::VectorXd::Constant(1, 0.0));
    c.set_param("controller.joints_list.ki", Eigen::VectorXd::Constant(1, 0.0));
    c.set_param("controller.joints_list.kd", Eigen::VectorXd::Constant(1, 5.0));
    c.set_param("controller.output_limit", Eigen::VectorXd::Constant(1, 0.0));
    const Eigen::VectorXd desired = Eigen::VectorXd::Zero(4);
    const Eigen::VectorXd fb = Eigen::VectorXd::Zero(4);
    Eigen::VectorXd vel = Eigen::VectorXd::Zero(4);
    vel[0] = 2.0;
    const Eigen::VectorXd u = c.compute_with_velocity(desired, fb, vel, dt);
    check(u.size() == 4, "compute_with_velocity dimension == n");
    check(std::abs(u[0] - (-10.0)) < 1e-9, "Steering: u[0] == -kd*vel[0] == -10");
    check(std::abs(u[1]) < 1e-9 && std::abs(u[2]) < 1e-9 && std::abs(u[3]) < 1e-9,
          "Steering: u[1..3] == 0 (no velocity, no P/I)");
  }
}

}  // namespace

int main() {
  test_velocity_damping();

  test_group<SteeringController>("steering", ylr1d_description::kSteeringJointCount, true, 4,
                                 kNoGripper);
  test_group<WheelController>("wheels", ylr1d_description::kWheelJointCount, false, 4, kNoGripper);
  test_group<TorsoController>("torso", ylr1d_description::kTorsoJointCount, true, 4, kNoGripper);
  test_group<LeftArmController>("left_arm", ylr1d_description::kLeftArmJointCount, true, 7, 7);
  test_group<RightArmController>("right_arm", ylr1d_description::kRightArmJointCount, true, 7, 7);

  if (g_fail == 0) {
    std::printf("ALL OK\n");
    return 0;
  }
  std::printf("FAIL: %d assertions failed\n", g_fail);
  return 1;
}
