#ifndef YLR1D_PLANT__SIM__PLANT_SIM_COMPONENT_HPP_
#define YLR1D_PLANT__SIM__PLANT_SIM_COMPONENT_HPP_

#include "ylr1d_description/config/joint_config.hpp"
#include "ylr1d_plant/sim/sim_plant.hpp"

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>

#include <array>
#include <chrono>
#include <string>
#include <vector>

namespace ylr1d_plant {

/// 物理层仿真组件（plant_sim，composition 容器内）：把控制层下发的加速度积分成位置，发给模型。
///
/// 内部持 5 组 `SimPlant`（steering/wheels/torso/left_arm/right_arm，组定义来自
/// ylr1d_description/config/joint_config.hpp，全局单一来源）。数据流：
///   控制层 /plant/<组>/cmd（加速度）→ 采样保持 → 100Hz 逐组 plant.simulate(u, dt)
///     → *_controller/commands（位置组 position 值 / wheels velocity 值）→ Gazebo
///
/// 初始化：首帧 `/perception/sensors/joint_states`（感知层 joint_state_receiver 清洗后的
/// Gazebo 真实位置）初始化各组 plant 状态，避免从 0 起步的命令跳变。
///
/// 断流急停：任一组的加速度 cmd 断流 >500ms（或从未收到）→ 位置组保持当前位置、
/// wheels 组速度归零（直接下发安全命令，不再积分）。
class PlantSim : public rclcpp::Node {
public:
  explicit PlantSim(const rclcpp::NodeOptions & options);

private:
  struct Group {
    const ylr1d_description::JointGroupDef * def{nullptr};
    std::string cmd_topic;             // *_controller/commands
    SimPlant plant;                    // 仿真被控对象
    std::vector<double> accel;         // 加速度缓冲（采样保持）
    bool have_accel{false};
    bool prev_estop{false};            // 上一周期是否处于急停（状态沿日志用）
    std::chrono::steady_clock::time_point last_accel_ts{};
  };

  void on_accel(std::size_t g, const std_msgs::msg::Float64MultiArray & msg);
  /// 初始化源：/perception/sensors/joint_states（感知层 joint_state_receiver 清洗后数据）。
  void on_joint_states(const sensor_msgs::msg::JointState & msg);
  /// 100Hz 主循环：逐组积分推进 + 命令下发（含断流急停）。
  void timer_cb();
  /// 周期发布 /health/plant_sim（各组初始化/断流状态，供 monitor 展示）。
  void publish_health();

  /// 该组 *_controller/commands 是否已有订阅者（无订阅时命令不应下发）。
  bool cmd_has_subscribers(std::size_t g) const {
    return cmd_pubs_[g] && cmd_pubs_[g]->get_subscription_count() > 0;
  }

  std::array<Group, 5> groups_;
  std::array<rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr, 5> accel_subs_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_states_sub_;
  std::array<rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr, 5> cmd_pubs_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr health_pub_;
  rclcpp::TimerBase::SharedPtr health_timer_;
};

}  // namespace ylr1d_plant

#endif  // YLR1D_PLANT__SIM__PLANT_SIM_COMPONENT_HPP_
