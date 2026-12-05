#ifndef YLR1D_CONTROL__NODES__CHASSIS_CONTROL_NODE_HPP_
#define YLR1D_CONTROL__NODES__CHASSIS_CONTROL_NODE_HPP_

#include "ylr1d_algorithm/srv/controller_command.hpp"
#include "ylr1d_control/groups/group_forwarder.hpp"

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <ylr1d_perception/msg/joint_state_estimate.hpp>

#include <array>
#include <string>

namespace ylr1d_control {

/// 底盘控制节点（采样保持器 + 通信节点）：转向(位置接口) + 轮子(速度接口)两组。
/// 控制层退化为"期望/输出采样保持 + 感知反馈转发 + 命令路由"，不做任何算法计算；
/// 算法计算在算法层仿真控制器节点（ylr1d_algorithm，composition）。
/// 闭环反馈 = 感知层估计经 A-lite 模型封装（模型状态，/perception/joint_state 按组提取），
/// 输出转发至物理层仿真组件（/plant/<组>/cmd）。
/// 运行期调参经聚合入口 service /control/chassis_control/command 路由到各组的
/// /ctrl/<组>/command 算法层 service 客户端（仅 service 通道，无 ros2 param set）。
class ChassisControlNode : public rclcpp::Node {
public:
  // NodeOptions 默认参数：独立可执行（main_chassis.cpp 无参构造）与 composition 组件（容器注入）两用。
  ChassisControlNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void desired_callback(const sensor_msgs::msg::JointState::SharedPtr msg);
  void update();
  /// 聚合入口 service 回调：把 {group,command,key,values} 路由到对应组 service 客户端。
  void handle_command(const std::shared_ptr<ylr1d_algorithm::srv::ControllerCommand::Request> req,
                      std::shared_ptr<ylr1d_algorithm::srv::ControllerCommand::Response> res);
  /// 汇总本节点健康状态字符串（供 /health/<节点名> 话题，见 health_state 注释）。
  std::string health_state();
  /// 周期发布健康状态到 /health/chassis_control（X1：供 monitor 结构化展示）。
  void publish_health();

  double dt_{0.01};
  std::array<GroupForwarder, 2> groups_;
  std::array<rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr, 2> output_subs_;

  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr desired_sub_;
  rclcpp::Subscription<ylr1d_perception::msg::JointStateEstimate>::SharedPtr perception_sub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr sim_state_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr health_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::TimerBase::SharedPtr health_timer_;

  // R3（B2）：聚合调参客户端挂在独立 cmd_node_ + 专用 executor 上，handle_command 内
  // 可安全 spin_until_future_complete（不占用主 executor 回调线程，避免嵌套 spin 死锁），
  // 从而返回真实聚合结果（不再"立即回 success 假成功"）。
  std::shared_ptr<rclcpp::Node> cmd_node_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> cmd_exec_;
  std::array<rclcpp::Client<ylr1d_algorithm::srv::ControllerCommand>::SharedPtr, 2> cmd_clients_;
  rclcpp::Service<ylr1d_algorithm::srv::ControllerCommand>::SharedPtr cmd_srv_;
  bool degraded_prev_{false};  // 上一周期是否处于降级（STALE/NO_CMD_SUB），用于恢复日志
};

}  // namespace ylr1d_control

#endif  // YLR1D_CONTROL__NODES__CHASSIS_CONTROL_NODE_HPP_
