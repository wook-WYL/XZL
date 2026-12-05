#ifndef YLR1D_ALGORITHM__SIM_NODE_BASE_HPP_
#define YLR1D_ALGORITHM__SIM_NODE_BASE_HPP_

#include "ylr1d_description/config/joint_config.hpp"
#include "ylr1d_algorithm/interface/controller.hpp"
#include "ylr1d_algorithm/srv/controller_command.hpp"
#include "ylr1d_algorithm/utils/estimate.hpp"
#include "ylr1d_perception/msg/joint_group_estimate.hpp"

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include <Eigen/Dense>

#include <chrono>
#include <memory>
#include <mutex>
#include <string>

namespace ylr1d_algorithm {

/// 仿真节点公共基类：ROS 绑定壳，统一 6 接口（/ctrl/<组>/*）：
/// input（期望）/ feedback（A-lite 模型状态）/ output（控制量 u）/ param/state（只读展示）/
/// command（srv 调参，运行期仅走 service）。节点为纯控制器：update 用 compute_with_velocity
/// （位置组 D 项 = 反馈速度阻尼 -kd·v，速度组回退 compute），只等首帧输入即初始化。
/// 派生只做装配 + 类型化 param/state 发布。composition 多线程容器下回调并发，
/// 共享状态（controller_/desired_/feedback_）由 mtx_ 保护。
class SimNodeBase : public rclcpp::Node {
public:
  SimNodeBase(const std::string & node_name, const std::string & group_name,
              double loop_hz, const rclcpp::NodeOptions & options);

protected:
  /// 派生节点构造里绑定组合控制器（先装配再 bind）。
  void bind(Controller * controller) { controller_ = controller; }

  const ylr1d_description::JointGroupDef & group() const { return *group_def_; }
  bool is_position() const { return is_position_; }
  double dt() const { return dt_; }

  /// 参数/状态发布钩子（展示定时器 10Hz 周期调用；调用方持 mtx_）。
  virtual void publish_params() {}
  virtual void publish_state() {}

private:
  void input_callback(const std_msgs::msg::Float64MultiArray::SharedPtr msg);
  void feedback_callback(
      const ylr1d_perception::msg::JointGroupEstimate::SharedPtr msg);
  void update();
  void on_display_timer();
  void handle_command(
      const std::shared_ptr<ylr1d_algorithm::srv::ControllerCommand::Request> req,
      std::shared_ptr<ylr1d_algorithm::srv::ControllerCommand::Response> res);

  const ylr1d_description::JointGroupDef * group_def_{nullptr};
  bool is_position_{true};
  double dt_{0.01};

  Controller * controller_{nullptr};

  Eigen::VectorXd desired_;
  Eigen::VectorXd feedback_;
  Eigen::VectorXd feedback_velocity_;  // A-lite 模型速度（D 项速度阻尼用）
  bool have_desired_{false};
  bool initialized_{false};

  std::mutex mtx_;  // 保护上述共享状态（服务回调 / 控制定时器 / 订阅回调并发）
  std::chrono::steady_clock::time_point start_time_{std::chrono::steady_clock::now()};
  std::chrono::steady_clock::time_point last_input_ts_{};
  std::chrono::steady_clock::time_point last_feedback_ts_{};

  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr input_sub_;
  rclcpp::Subscription<ylr1d_perception::msg::JointGroupEstimate>::SharedPtr
      feedback_sub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr output_pub_;
  rclcpp::Service<ylr1d_algorithm::srv::ControllerCommand>::SharedPtr command_srv_;
  rclcpp::TimerBase::SharedPtr timer_;          // 控制计算（loop_hz）
  rclcpp::TimerBase::SharedPtr display_timer_;  // 参数/状态展示（10Hz）
};

}  // namespace ylr1d_algorithm

#endif  // YLR1D_ALGORITHM__SIM_NODE_BASE_HPP_