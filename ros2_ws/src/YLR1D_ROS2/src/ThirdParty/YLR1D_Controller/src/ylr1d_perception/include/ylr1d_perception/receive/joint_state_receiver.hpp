#ifndef YLR1D_PERCEPTION__RECEIVE__JOINT_STATE_RECEIVER_HPP_
#define YLR1D_PERCEPTION__RECEIVE__JOINT_STATE_RECEIVER_HPP_

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include <chrono>
#include <cmath>

namespace ylr1d_perception {

/// 感知层接收层节点：订阅 /joint_states（ros2_control joint_state_broadcaster 输出，
/// 非 Gazebo 传感器插件），做等长校验 + NaN→0 清洗 + 上游断流告警，发布全量干净
/// 关节状态到 /perception_self/sensors/joint_states（对外 /perception/sensors/joint_states
/// 由分发层 sensor_dispatch 发布）。
/// 归入接收层（receive/），与其他 5 类传感器接收节点并列。
/// 框架取舍：与其他 5 类传感器接收节点同属"一节点一种消息类型、接收+预处理捆绑"
/// 的统一接收层，但 JointState 清洗（NaN→0）O(n) 极轻量，无需拆接收/预处理两线程，
/// 订阅回调内同步清洗透传即满足（100Hz 全帧透传，不做槽位降频，下游 estimator /
/// plant_sim / translate 依赖全帧）。
class JointStateReceiver : public rclcpp::Node
{
public:
  /// options 默认参数兼容独立可执行（main 直接构造）。
  explicit JointStateReceiver(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void callback(const sensor_msgs::msg::JointState::SharedPtr msg);
  /// 周期检查上游 /joint_states 是否停发，停发即告警。
  void check_stale();

  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::chrono::steady_clock::time_point last_ts_{};
  bool have_first_{false};
};

}  // namespace ylr1d_perception

#endif  // YLR1D_PERCEPTION__RECEIVE__JOINT_STATE_RECEIVER_HPP_
