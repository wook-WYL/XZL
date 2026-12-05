// health_aggregator —— 感知层健康聚合节点。
//
// 各传感器接收节点统计断流并发布健康片段到 /perception_self/health/<节点名>；
// 本节点订阅全部片段，500ms 合并发布对外 /perception/health
// （OK / STALE:<标签>(秒),...）。
#include "ylr1d_perception/receive/health_aggregator.hpp"
#include "ylr1d_perception/receive/sensor_receiver.hpp"

#include <chrono>
#include <map>
#include <string>

namespace ylr1d_perception {

HealthAggregator::HealthAggregator(const rclcpp::NodeOptions & options)
  : Node("health_aggregator", options)
{
  health_pub_ = create_publisher<std_msgs::msg::String>("/perception/health", 10);

  for (const char * name : kHealthReceiverNames) {
    const std::string key(name);
    fragments_[key] = "";   // 空 = 尚未收到该节点片段
    subs_.push_back(create_subscription<std_msgs::msg::String>(
      std::string(kHealthSelfPrefix) + key, 10,
      [this, key](const std_msgs::msg::String::SharedPtr m) { fragments_[key] = m->data; }));
  }

  timer_ = create_wall_timer(std::chrono::milliseconds(500), [this]() { publishHealth(); });
  RCLCPP_INFO(get_logger(), "health_aggregator ready: %zu receivers", fragments_.size());
}

void HealthAggregator::publishHealth()
{
  std::string stale;
  bool all_ok = true;
  for (const auto & [name, frag] : fragments_) {
    if (frag.empty()) {
      all_ok = false;                       // 节点未起 / 片段未到 → 不可用
      if (!stale.empty()) stale += ",";
      stale += name + "(unavailable)";
    } else if (frag.rfind("STALE:", 0) == 0) {
      all_ok = false;                       // STALE:<标签>(秒),... 去前缀合并
      if (!stale.empty()) stale += ",";
      stale += frag.substr(6);              // 6 = "STALE:" 前缀长度
    } else {
      // 未知片段格式：不截断原样合入（防静默截断），节流告警。
      all_ok = false;
      if (!stale.empty()) stale += ",";
      stale += frag;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "unknown health fragment '%s' from %s", frag.c_str(),
                           name.c_str());
    }
  }
  auto msg = std_msgs::msg::String();
  msg.data = all_ok ? "OK" : "STALE:" + stale;
  health_pub_->publish(msg);
}

}  // namespace ylr1d_perception

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ylr1d_perception::HealthAggregator>());
  rclcpp::shutdown();
  return 0;
}
