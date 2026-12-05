#ifndef YLR1D_PERCEPTION__RECEIVE__SENSOR_RECEIVER_HPP_
#define YLR1D_PERCEPTION__RECEIVE__SENSOR_RECEIVER_HPP_

#include "ylr1d_perception/config/sensor_topics.hpp"

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/string.hpp>

#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace ylr1d_perception {

/// 健康片段话题前缀（感知层内部，E1 约定 /perception_self/）。各接收节点发布
/// `/perception_self/health/<节点名>`，health_aggregator 聚合后发布对外 /perception/health。
inline constexpr const char * kHealthSelfPrefix = "/perception_self/health/";

/// 统一接收节点模板：一节点一种消息类型（Image / CameraInfo / PointCloud2 /
/// LaserScan / Imu），Gazebo 原始话题 → 恒等转发到内部 /perception_self/sensors/*
/// （批次 4 起接收层输出全部走内部前缀，对外 /perception/sensors/* 由分发层发布）。
///
/// 节点内两线程（T2 决策）：
///   - 接收线程：executor 驱动的订阅回调（高频低开销），只把最新帧写入每 topic
///     独立的 mutex 槽位，不阻塞、不做任何处理；
///   - 预处理线程：节点内 std::thread，200Hz 周期扫描各槽位，检测到新帧即恒等
///     转发（PassThrough，B2/T5 决策暂不滤波降频），并每 500ms 聚合本节点各 topic
///     的断流状态发布健康片段到 /perception_self/health/<节点名>。
/// 两线程共用槽位，中间态不跨节点经 topic 转发。
///
/// 注意：槽位只保留最新帧（last_rx 标记去重），预处理扫描频率 >= 最高输入
/// （IMU 116Hz < 200Hz）保证不丢帧、转发频率等于输入频率。
template <typename MsgT>
class SensorReceiverNode : public rclcpp::Node
{
public:
  explicit SensorReceiverNode(const std::string & node_name, SensorKind kind,
                              double stale_timeout = 2.0)
    : Node(node_name), kind_(kind), stale_timeout_(stale_timeout)
  {
    const auto specs = specsForKind(kind);
    slots_.reserve(specs.size());
    // Slot 含 std::mutex 不可搬移，用堆分配（unique_ptr）保证地址稳定——
    // 订阅回调 lambda 捕获 Slot*，vector 重分配不影响已捕获指针。
    for (const auto * spec : specs) {
      slots_.emplace_back(std::make_unique<Slot>(*this, *spec));
    }
    health_pub_ = create_publisher<std_msgs::msg::String>(
        std::string(kHealthSelfPrefix) + node_name, 10);
    worker_ = std::thread([this]() { workLoop(); });
    RCLCPP_INFO(get_logger(), "%s ready: %zu %s streams -> /perception_self/sensors/* (dispatch -> /perception/sensors/*)",
                node_name.c_str(), slots_.size(), kindName(kind));
  }

  ~SensorReceiverNode() override
  {
    stop_ = true;
    if (worker_.joinable()) worker_.join();
  }

private:
  /// 每 topic 一个槽位：订阅回调写最新帧，预处理线程读并转发。
  struct Slot {
    Slot(Node & node, const SensorTopicSpec & spec)
      : spec(&spec)
    {
      const auto qos = rclcpp::QoS(1);   // depth=1，与 HMI sensor_panel 一致，Gazebo 互通
      pub = node.create_publisher<MsgT>(internalSensorTopic(spec.topic), qos);  // 批次 4：内部输出
      last_rx = std::make_shared<std::chrono::steady_clock::time_point>(
          std::chrono::steady_clock::now());  // 构造时刻：首帧前 STALE 秒数从 0 起（原 epoch 会显示系统运行时长）
      Slot * self = this;
      sub = node.create_subscription<MsgT>(
        spec.topic, qos,
        [self](const typename MsgT::SharedPtr msg) {
          std::lock_guard<std::mutex> lk(self->mtx);
          self->latest = msg;
          *self->last_rx = std::chrono::steady_clock::now();
        });
    }
    const SensorTopicSpec * spec;
    typename rclcpp::Publisher<MsgT>::SharedPtr pub;       // 嵌套类内 MsgT 依赖作用域，须 typename
    typename rclcpp::Subscription<MsgT>::SharedPtr sub;
    std::mutex mtx;
    typename MsgT::SharedPtr latest;                            // 最新帧（接收线程写 / 预处理线程读）
    std::shared_ptr<std::chrono::steady_clock::time_point> last_rx;
    std::chrono::steady_clock::time_point last_processed{};     // 上次已转发帧时刻（去重）
  };

  /// 预处理线程主循环：周期扫描 + 恒等转发 + 健康片段聚合。
  void workLoop()
  {
    const auto period = std::chrono::milliseconds(5);   // 200Hz，>= 最高输入频率（IMU 116Hz）
    auto last_health = std::chrono::steady_clock::now();
    while (rclcpp::ok() && !stop_.load()) {
      std::this_thread::sleep_for(period);
      const auto now = std::chrono::steady_clock::now();
      for (auto & sp : slots_) {
        Slot & slot = *sp;
        typename MsgT::SharedPtr latest;
        {
          std::lock_guard<std::mutex> lk(slot.mtx);
          latest = slot.latest;
        }
        if (latest && *slot.last_rx != slot.last_processed) {
          // 2026-08-16：gazebo_ros 插件 frame_name 未生效（输出父链 Link_Base），
          // 按规格表修正为传感器真实 TF 静态帧（Link_RadarSensor 等，见 /tf_static）。
          latest->header.frame_id = slot.spec->frame;
          slot.pub->publish(*latest);     // PassThrough（frame 已修正）
          slot.last_processed = *slot.last_rx;
        }
      }
      if (now - last_health >= std::chrono::milliseconds(500)) {
        publishHealth(now);
        last_health = now;
      }
    }
  }

  /// 聚合本节点各 topic 断流状态（STALE:label(秒),... 或 OK），发布健康片段。
  void publishHealth(const std::chrono::steady_clock::time_point & now)
  {
    std::string stale;
    int n_stale = 0;
    for (const auto & sp : slots_) {
      const Slot & slot = *sp;
      const double elapsed = std::chrono::duration<double>(now - *slot.last_rx).count();
      if (elapsed > stale_timeout_) {
        if (n_stale > 0) stale += ",";
        stale += std::string(slot.spec->label) + "(" + std::to_string(static_cast<int>(elapsed)) + "s)";
        ++n_stale;
      }
    }
    auto msg = std_msgs::msg::String();
    msg.data = n_stale == 0 ? "OK" : "STALE:" + stale;
    health_pub_->publish(msg);
  }

  static const char * kindName(SensorKind k)
  {
    switch (k) {
      case SensorKind::Image: return "image";
      case SensorKind::CameraInfo: return "camera_info";
      case SensorKind::PointCloud2: return "point_cloud";
      case SensorKind::LaserScan: return "laser_scan";
      case SensorKind::Imu: return "imu";
    }
    return "?";
  }

  SensorKind kind_;
  double stale_timeout_{2.0};
  std::vector<std::unique_ptr<Slot>> slots_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr health_pub_;
  std::thread worker_;
  std::atomic<bool> stop_{false};
};

}  // namespace ylr1d_perception

#endif  // YLR1D_PERCEPTION__RECEIVE__SENSOR_RECEIVER_HPP_
