#ifndef YLR1D_ALGORITHM__STEERING_NODE_HPP_
#define YLR1D_ALGORITHM__STEERING_NODE_HPP_

// 转向组仿真节点 —— 组合控制器 + 节点声明（含 main 见 .cpp），纯控制器无 plant。
// 位置型（1/s²）：desired=位置、feedback=位置，整体前馈(P=1) → 逐关节 PID → 输出加速度。

#include "ylr1d_description/config/joint_config.hpp"
#include "ylr1d_algorithm/controller/composite_controller.hpp"
#include "ylr1d_algorithm/controller/control_law/pid.hpp"
#include "ylr1d_algorithm/controller/controller_impl.hpp"
#include "ylr1d_algorithm/msg/steering_params.hpp"
#include "ylr1d_algorithm/msg/steering_state.hpp"
#include "ylr1d_algorithm/sim_node_base.hpp"
#include "ylr1d_algorithm/utils/dimension.hpp"

#include <Eigen/Dense>

#include <array>
#include <cstddef>
#include <string>
#include <vector>

namespace ylr1d_algorithm {

// ────────────────────────────────────────────────────────────────────────────
// 转向组装配配置：默认参数单一来源（编译期常量，运行期可经 set_param 覆盖）
// ────────────────────────────────────────────────────────────────────────────
namespace steering {

// ── 组信息（语义/约定，归节点头文件命名空间，非控制器职责） ──
inline constexpr std::size_t kJointCount = 4;

// ── 默认参数（逐关节独立；本组 4 关节一致，由表表达与其它组代码同构） ──
// 输出限幅基准 = joint_config.hpp 限位表 max_accel（转向 5.0），实际取低于物理限幅的值
// （2.0）：避免大误差时输出饱和进入 bang-bang 极限环（剧烈震荡）。
inline constexpr std::array<double, 4> kKp = {50, 50, 50, 50};
inline constexpr std::array<double, 4> kKi = {0, 0, 0, 0};
inline constexpr std::array<double, 4> kKd = {12, 12, 12, 12};
inline constexpr std::array<double, 4> kOutputLimit = {2.0, 2.0, 2.0, 2.0};

// ── 整体前馈 PID（标量，P=1 直通） ──
inline constexpr double kWholeKp = 1.0, kWholeKi = 0.0, kWholeKd = 0.0;

// ── 路由 id（set_param key 的 id 部分；joints_<j> 由前缀+下标拼接） ──
// 多控制器聚合组（joints）以 `_list` 后缀强调"多个控制器的参数"。
inline constexpr const char * kIdWhole = "whole";
inline constexpr const char * kIdJoints = "joints_list";
inline constexpr const char * kIdJointsPrefix = "joints_";

// ── 控制器参数名（统一 `controller.<控制器>.<参数>`，key::split 剥离前缀） ──
// 多控制器聚合组 joints 以 `_list` 标注，与路由 id 一致；常量与组合控制器共用，防字符串漂移。
inline constexpr const char * kParamWholeKp = "controller.whole.kp";
inline constexpr const char * kParamWholeKi = "controller.whole.ki";
inline constexpr const char * kParamWholeKd = "controller.whole.kd";
inline constexpr const char * kParamJointsKp = "controller.joints_list.kp";
inline constexpr const char * kParamJointsKi = "controller.joints_list.ki";
inline constexpr const char * kParamJointsKd = "controller.joints_list.kd";
inline constexpr const char * kParamJointsOutputLimit = "controller.joints_list.output_limit";
inline constexpr const char * kParamOutputLimit = "controller.output_limit";  // 组合控制器自身（广播全部 joints）
inline constexpr const char * kParamOutputLimitKey = "output_limit";  // key::split 剥离前缀后 apply_self 收到的裸 key

}  // namespace steering

// ────────────────────────────────────────────────────────────────────────────
// 组合控制器：转向组唯一（一个节点有且仅有一个）
// ────────────────────────────────────────────────────────────────────────────

/// 转向组组合控制器：整体前馈（whole_，P=1）→ 逐关节反馈 PID（joints_，4 单元）。
/// 公共机制（路由表/广播分发/四路由/遍历）由 `CompositeController` 基类提供，
/// 本类只写"单元声明 + 装配 + compute"。
/// compute 流程：
///   mid   = whole_.compute(desired, 空, dt)     // whole_ P=1（直通，可换其他律）
///   error = mid - feedback
///   循环   joints_[j].compute(error 切片, 空, dt)  → 组合输出 u
class SteeringController final : public CompositeController {
public:
  /// 构造即装配：默认参数为上方常量表。
  SteeringController() { configure(); }

  void configure();

  /// 核心计算置顶（D2）：见类注释 compute 流程（实现见 src/controller/steering_controller.cpp）。
  Eigen::VectorXd compute(const Eigen::VectorXd & desired,
                          const Eigen::VectorXd & feedback, double dt) override;

  /// 带反馈速度的 compute（D 项用反馈速度做速度阻尼 `-kd·v`，A-lite 模型速度）：
  /// mid = whole_.compute(desired, 空)（P=1 直通）→ error = mid - feedback →
  /// 逐关节 joints_[j].compute_with_velocity(error 切片, 空, velocity 切片, dt)。
  /// velocity 非空须与 desired 同尺寸；实现见 src/controller/steering_controller.cpp。
  Eigen::VectorXd compute_with_velocity(const Eigen::VectorXd & desired,
                                        const Eigen::VectorXd & feedback,
                                        const Eigen::VectorXd & velocity,
                                        double dt) override;

  std::size_t dim() const override { return steering::kJointCount; }

protected:
  /// 组合控制器自身参数：裸 `output_limit` → 广播到全部 joints。
  void apply_self(const std::string & param, const Eigen::VectorXd & value) override;

private:
  void build_targets();

  ControllerT<PidLaw> whole_;                  // 整体前馈单元（P=1）
  std::vector<ControllerT<PidLaw>> joints_;    // 逐关节反馈单元
  Eigen::VectorXd u_;                          // 输出缓存
};

// ────────────────────────────────────────────────────────────────────────────
// 节点类
// ────────────────────────────────────────────────────────────────────────────

/// 转向组仿真控制器节点（纯控制器）：订阅 /ctrl/steering/{input,feedback} →
/// SteeringController → 发布 /ctrl/steering/output（控制量）+ /ctrl/steering/{param,state}。
/// 只等首帧输入即初始化（feedback 同步 = 首帧期望 → 无瞬态；plant 积分由物理层
/// 仿真组件承担，初始状态取自 Gazebo 位置）。ROS 绑定壳在 `SimNodeBase`，
/// 本类只做装配 + 类型化参数/状态发布。
class SteeringSimNode final : public SimNodeBase {
public:
  explicit SteeringSimNode(const rclcpp::NodeOptions & options);

private:
  /// 部位参数/状态发布（/ctrl/steering/{param,state}，SteeringParams/SteeringState）。
  void publish_params() override;
  void publish_state() override;

  SteeringController controller_;  // 组合控制器（唯一）
  rclcpp::Publisher<ylr1d_algorithm::msg::SteeringParams>::SharedPtr param_pub_;
  rclcpp::Publisher<ylr1d_algorithm::msg::SteeringState>::SharedPtr state_pub_;
};

}  // namespace ylr1d_algorithm

#endif  // YLR1D_ALGORITHM__STEERING_NODE_HPP_
