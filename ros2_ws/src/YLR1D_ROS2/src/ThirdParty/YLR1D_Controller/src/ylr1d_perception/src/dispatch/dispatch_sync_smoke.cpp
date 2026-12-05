// dispatch_sync_smoke —— 分发层 D1 同步路径框架级自测（批次 4）。
//
// 构造两路带时间戳的同步输入，用 LatestTimeSync（message_filters::Synchronizer +
// LatestTime 策略）验证同步回调触发。D1 多源同步的真实实例化留批次 5 C1 里程计
// （steering + wheel），本自测保证框架层面同步路径可编译可运行。
#include "ylr1d_perception/dispatch/dispatch_node.hpp"

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include <atomic>
#include <chrono>
#include <thread>

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("dispatch_sync_smoke");
  std::atomic<std::size_t> hits{0};

  ylr1d_perception::LatestTimeSync<sensor_msgs::msg::JointState, sensor_msgs::msg::JointState> sync(
    *node, "/test/dispatch_sync_a", "/test/dispatch_sync_b",
    [&hits](const std::shared_ptr<const sensor_msgs::msg::JointState> & a,
            const std::shared_ptr<const sensor_msgs::msg::JointState> & b) {
      if (a->header.stamp == b->header.stamp) ++hits;   // 仅对齐对计数
    });

  auto pa = node->create_publisher<sensor_msgs::msg::JointState>("/test/dispatch_sync_a", 10);
  auto pb = node->create_publisher<sensor_msgs::msg::JointState>("/test/dispatch_sync_b", 10);
  auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor->add_node(node);

  for (int i = 1; i <= 20; ++i) {
    auto a = sensor_msgs::msg::JointState();
    auto b = sensor_msgs::msg::JointState();
    a.header.stamp.sec = i;
    b.header.stamp = a.header.stamp;   // 同一时间戳 → LatestTime 对齐
    pa->publish(a);
    pb->publish(b);
    executor->spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }

  rclcpp::shutdown();
  RCLCPP_INFO(node->get_logger(), "dispatch_sync_smoke: aligned sync hits = %zu (expect >= 10)",
              hits.load());
  return hits.load() >= 10 ? 0 : 1;
}
