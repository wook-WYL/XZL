#ifndef YLR1D_PERCEPTION__DISPATCH__DISPATCH_NODE_HPP_
#define YLR1D_PERCEPTION__DISPATCH__DISPATCH_NODE_HPP_

#include "ylr1d_perception/config/sensor_topics.hpp"
#include "ylr1d_description/config/joint_config.hpp"

#include <rclcpp/rclcpp.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/latest_time.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace ylr1d_perception {

// ── D3 核查工具（free functions，各分发节点共享） ────────────────────────────
//
// 分发层是下游驱动的适配层：每个下游需求实例化一个节点（只建有用例的节点），
// 发布前对数据进行核查，确保输出干净、合理（呼应 A5 清洗收敛到感知层）。

/// NaN/Inf → 0.0（数值核查：保证输出无脏数据）。
inline double finiteOrZero(double v) { return std::isfinite(v) ? v : 0.0; }

/// 区间钳制。
inline double clampValue(double v, double lo, double hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

/// 是否为 TD 估计组（torso / left_arm / right_arm）。steering / wheels 透传组
/// 的 velocity/acceleration 不钳——保真（不干扰底盘正常高速），位置仍查物理限位。
inline bool isTdGroup(const std::string & group) {
  return group != "steering" && group != "wheels";
}

/// 位置物理限位钳制（对照 ylr1d_description joint_config.hpp jointLimitFor；
/// 无位置限位关节原样返回）。
inline double jointPositionClamp(const std::string & name, double p) {
  const auto lim = ylr1d_description::jointLimitFor(name);
  if (lim.has_position_limit) return clampValue(p, lim.lower, lim.upper);
  return p;
}

/// 速度限幅钳制（TD 组用；对照 max_vel）。
inline double jointVelocityClamp(const std::string & name, double v) {
  const auto lim = ylr1d_description::jointLimitFor(name);
  return clampValue(v, -lim.max_vel, lim.max_vel);
}

/// 加速度限幅钳制（TD 组用；对照 max_accel）。
inline double jointAccelClamp(const std::string & name, double a) {
  const auto lim = ylr1d_description::jointLimitFor(name);
  return clampValue(a, -lim.max_accel, lim.max_accel);
}

// ── D2 限频 helper ───────────────────────────────────────────────────────────
/// 基于 steady_clock 的最小发布间隔控制：满足间隔才返回 true（允许发布一次）。
/// 需要降频的下游（如 HMI 显示）按需实例化；当前分发节点不限频——对外保持恒等
/// 转发（批次 3 已验证 27 路恒等），显示降频由 HMI 面板 2Hz 刷新承担。
class Throttler {
public:
  explicit Throttler(double min_interval_s) : min_interval_s_(min_interval_s) {}
  bool ready() {
    const auto now = std::chrono::steady_clock::now();
    if (std::chrono::duration<double>(now - last_).count() >= min_interval_s_) {
      last_ = now;
      return true;
    }
    return false;
  }

private:
  double min_interval_s_{0.0};
  std::chrono::steady_clock::time_point last_{std::chrono::steady_clock::now()};
};

// ── D1 同步 helper（框架级验证；批次 5 C1 里程计实例化前确认单路即可） ────────
/// 两路消息按头时间戳同步（LatestTime 默认策略，与 T4 决策一致）。
/// 模板实参为消息类型（须含 header.stamp）。同步触发时回调收到两路最新对齐对。
template <typename MsgA, typename MsgB>
class LatestTimeSync {
public:
  using Policy = message_filters::sync_policies::LatestTime<MsgA, MsgB>;
  using Sync = message_filters::Synchronizer<Policy>;
  using Callback = std::function<void(
      const std::shared_ptr<const MsgA> &, const std::shared_ptr<const MsgB> &)>;

  LatestTimeSync(rclcpp::Node & node, const std::string & topic_a,
                 const std::string & topic_b, Callback cb)
    : cb_(std::move(cb))
  {
    const auto qos = rclcpp::QoS(10).get_rmw_qos_profile();   // message_filters 4.x 用 rmw_qos_profile_t
    sub_a_.subscribe(&node, topic_a, qos);
    sub_b_.subscribe(&node, topic_b, qos);
    sync_ = std::make_shared<Sync>(Policy(), sub_a_, sub_b_);   // LatestTime 无 queue，默认构造
    // message_filters 4.3 对 std::function 走 Signal9 模板重载会 std::bind 9 占位符失败，
    // 须注册成员函数指针（signal9.h 有专用重载）。
    sync_->registerCallback(&LatestTimeSync::onSync, this);
  }

private:
  void onSync(const std::shared_ptr<const MsgA> & a,
              const std::shared_ptr<const MsgB> & b)
  {
    cb_(a, b);
  }

  message_filters::Subscriber<MsgA> sub_a_;
  message_filters::Subscriber<MsgB> sub_b_;
  std::shared_ptr<Sync> sync_;
  Callback cb_;
};

// ── 分发层骨架：DispatchNodeBase（多线程）+ SyncUnit（同步器单元，每线程一个） ──
//
// 架构约定（2026-08-13 重构）：分发层 = 多路输入的同步分发管线。
//   - 骨架（DispatchNodeBase，继承 rclcpp::Node）：与下游**层级**对齐，负责多线程——
//     每个 SyncUnit 一个独立 std::thread（每 topic 独立线程，互不阻塞）。
//   - 同步器（SyncUnit<MsgT>，成员组合）：与下游具体**模块**对齐，负责"订阅 → 同步
//     → 处理 → 输出"。D1 同步（LatestTimeSync）是第一公民；当前分发节点均为"独立
//     直通"退化实例（HMI 不需要同步、关节分发给互不干扰的下游），故 SyncUnit 当前
//     单路订阅 + 多输出，多路同步留待真实汇聚需求时在 SyncUnit 内组合 LatestTimeSync。
//   - 例：ControlFeedbackGuard 对齐控制层，当前 1 个 SyncUnit（估计核查）；未来按
//     控制器拆 5 个 SyncUnit（各提取一组、各一线程）只需 addUnit，骨架零改动。

/// 同步器单元非模板基类：供 DispatchNodeBase 以统一指针管理并分配线程。
class SyncUnitBase {
public:
  virtual ~SyncUnitBase() = default;
  /// 单次处理：检测新帧 → 调 handler → 发布。由骨架分配的独立线程周期调用。
  virtual void spinOnce() = 0;
};

/// 同步器单元（模板）：对齐下游一个模块。
///
/// 订阅 1 路输入（槽位，executor 驱动的订阅回调只写最新帧，与 SensorReceiverNode::Slot
/// 同模式），由 DispatchNodeBase 分配的独立线程周期驱动 spinOnce()：检测到未处理新帧
/// → 调 handler（内部经 hasNew()/latest()/publish() 组装；未设 handler 且单输出时默认
/// 直通转发）→ 发布到注册的输出话题。支持"一进多出"（关节单元：全量 + 5 组分话题）。
template <typename MsgT>
class SyncUnit : public SyncUnitBase {
public:
  using Msg = MsgT;

  /// 订阅 in_topic 作为输入槽位。qos 与输入发布方匹配（内部话题 depth=10，
  /// 传感器转发 depth=1）。
  SyncUnit(rclcpp::Node & node, const std::string & in_topic, const rclcpp::QoS & qos)
    : node_(&node)
  {
    sub_ = node.create_subscription<Msg>(
      in_topic, qos,
      [this](const typename Msg::SharedPtr m) {
        std::lock_guard<std::mutex> lk(mtx_);
        latest_ = m;
        last_rx_ = std::chrono::steady_clock::now();
        have_first_ = true;
      });
  }

  /// 注册一个输出话题（可多个：关节单元一进多出）。
  void addOutput(const std::string & topic, const rclcpp::QoS & qos) {
    pubs_.push_back(node_->create_publisher<Msg>(topic, qos));
  }

  using Handler = std::function<void(SyncUnit &)>;
  /// 处理回调：入参 self，内部经 hasNew()/latest()/publish() 组装输出。
  /// 未设 handler 且恰有一个输出时，spinOnce 默认直通转发（传感器单元零样板）。
  void setHandler(Handler h) { handler_ = std::move(h); }

  /// 是否有未处理的新帧（last_rx 去重，锁内判断）。
  bool hasNew() const {
    std::lock_guard<std::mutex> lk(mtx_);
    return latest_ != nullptr && last_rx_ != last_processed_;
  }

  /// 最新帧（handler 内读；无帧返回 nullptr）。
  typename Msg::SharedPtr latest() const {
    std::lock_guard<std::mutex> lk(mtx_);
    return latest_;
  }

  /// 发布到第 idx 个输出（handler 内调用）。
  void publish(std::size_t idx, const Msg & msg) { pubs_.at(idx)->publish(msg); }

  /// 输出话题数（关节单元 = 1 + 5）。
  std::size_t outputCount() const { return pubs_.size(); }

  /// 可选新鲜度告警：超过 timeout 无新帧 → WARN THROTTLE（替代旧 guard checkStale）。
  void setStaleTimeout(double seconds) { stale_timeout_s_ = seconds; }

  /// 节点引用（handler 内用于日志）。
  rclcpp::Node & node() { return *node_; }

  /// 单次处理：检测新帧 → 调 handler（或默认直通）→ 发布。
  void spinOnce() override {
    bool has_new = false;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      has_new = (latest_ != nullptr && last_rx_ != last_processed_);
    }
    if (!has_new) {
      warnStale();
      return;
    }
    {
      std::lock_guard<std::mutex> lk(mtx_);
      last_processed_ = last_rx_;
    }
    if (handler_) {
      handler_(*this);
    } else if (!pubs_.empty()) {
      const auto m = latest();
      if (m) pubs_[0]->publish(*m);     // 默认直通转发
    }
  }

private:
  /// 新鲜度告警：首帧后超过 stale_timeout_s_ 无新帧（回调驱动自然停发，下游经
  /// /perception/health 判 STALE）。
  void warnStale() {
    if (stale_timeout_s_ <= 0.0) return;
    std::lock_guard<std::mutex> lk(mtx_);
    if (!have_first_) return;
    const double elapsed = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - last_rx_).count();
    if (elapsed > stale_timeout_s_) {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                           "upstream input stale (>%.1fs), not publishing", elapsed);
    }
  }

  rclcpp::Node * node_;
  typename rclcpp::Subscription<Msg>::SharedPtr sub_;
  std::vector<typename rclcpp::Publisher<Msg>::SharedPtr> pubs_;
  mutable std::mutex mtx_;
  typename Msg::SharedPtr latest_;                       // 最新帧（回调写 / 线程读）
  std::chrono::steady_clock::time_point last_rx_{};      // 最后收帧时刻
  std::chrono::steady_clock::time_point last_processed_{};  // 上次已处理帧时刻（去重）
  bool have_first_{false};
  double stale_timeout_s_{0.0};                          // <=0 关闭新鲜度告警
  Handler handler_{};
};

/// 分发层骨架基类：对齐下游一个层级。持有多个 SyncUnit，**每个单元一个独立
/// std::thread**（每 topic 独立线程，5ms 周期 spinOnce，>= 最高输入 IMU 116Hz）。
/// 子类构造里 addUnit 注册单元，基类统一启动线程；析构统一 stop + join。
/// 与 T3 决策的关系：T3 约定 Synchronizer 回调单线程串行，指多路**同步**路径；
/// 本骨架的每-topic 独立线程用于**独立直通**路径（HMI 不需同步、关节分发给互不
/// 干扰下游），两者不冲突——同步路径仍由 LatestTimeSync 单线程回调驱动。
class DispatchNodeBase : public rclcpp::Node {
public:
  explicit DispatchNodeBase(const std::string & node_name)
    : Node(node_name) {}

  ~DispatchNodeBase() override
  {
    stop_ = true;
    for (auto & t : threads_) {
      if (t.joinable()) t.join();
    }
  }

protected:
  /// 注册一个同步器单元，并立即为它起一个独立线程。
  void addUnit(std::unique_ptr<SyncUnitBase> unit)
  {
    SyncUnitBase * u = unit.get();
    units_.push_back(std::move(unit));
    threads_.emplace_back([this, u]() {
      const auto period = std::chrono::milliseconds(5);   // 200Hz，>= 最高输入（IMU 116Hz）
      while (rclcpp::ok() && !stop_.load()) {
        std::this_thread::sleep_for(period);
        u->spinOnce();
      }
    });
  }

private:
  std::vector<std::unique_ptr<SyncUnitBase>> units_;
  std::vector<std::thread> threads_;
  std::atomic<bool> stop_{false};
};

}  // namespace ylr1d_perception

#endif  // YLR1D_PERCEPTION__DISPATCH__DISPATCH_NODE_HPP_
