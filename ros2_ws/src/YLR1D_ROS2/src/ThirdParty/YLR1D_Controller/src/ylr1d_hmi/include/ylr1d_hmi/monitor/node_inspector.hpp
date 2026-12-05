#ifndef YLR1D_HMI__MONITOR__NODE_INSPECTOR_HPP_
#define YLR1D_HMI__MONITOR__NODE_INSPECTOR_HPP_

// 动态节点探查（monitor 重构方案 §二）：全部运行时 graph 查询——
//   - 节点列表 / 话题+类型：rclcpp graph API（2s 轮询）；
//   - 发布/订阅端点归属：get_publishers_info_by_topic / get_subscriptions_info_by_topic
//     （每话题）→ 按节点名聚合出"该节点发布哪些话题、订阅哪些话题、对端计数"；
//   - 服务：get_service_names_and_types（Humble 尽力而为，按节点名前缀过滤，**含类型**）；
//   - action：rcl_action_get_names_and_types（C API，Humble 无 C++ 包装）；
//   - 参数：~/list_parameters + ~/get_parameters（service，算法层无参数 → 失败显示"无"）。
// 话题 rate/age 由 MonitorWidget 侧用 TopicStatus 统计（频率/时间间隔优先，见 monitor_panel）。
// 线程约定：与 MonitorWidget 一致——所有调用在 GUI 线程（QTimer 驱动），无锁。

#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/parameter.hpp>
#include <rcl_interfaces/msg/parameter_value.hpp>
#include <rcl_interfaces/srv/get_parameters.hpp>
#include <rcl_interfaces/srv/list_parameters.hpp>
#include <rcl_action/rcl_action.h>

#include <algorithm>
#include <chrono>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace ylr1d_hmi {

/// 一个发布/订阅端点（话题 + 类型 + 对端计数）。
struct EndpointInfo {
  std::string topic;    // 话题名
  std::string type;     // 消息类型（如 "std_msgs/msg/String"）
  std::string peer;     // 对端信息（发布侧 = "订阅 N"；订阅侧 = "发布 N"）
};

/// 选中节点动态详情（全部来自 graph 查询）。
struct NodeView {
  std::string name;                    // graph 节点名（含命名空间）
  std::vector<EndpointInfo> pubs;      // 本节点发布的话题
  std::vector<EndpointInfo> subs;      // 本节点订阅的话题
  std::vector<std::pair<std::string, std::string>> services;  // 服务名 → 类型
  std::vector<std::pair<std::string, std::string>> actions;   // action 名 → 类型
  std::vector<std::pair<std::string, std::string>> params;    // 参数名 → 值（选中时查询）
  bool params_ok{false};               // 参数查询成功（算法层无参数 = 失败 + 正常）
};

/// 动态图探查器。
class NodeInspector {
public:
  explicit NodeInspector(rclcpp::Node::SharedPtr node) : node_(std::move(node)) {}

  /// 刷新全图节点/话题缓存（2s 一次）。返回节点名列表（含命名空间全名）。
  std::vector<std::string> refreshGraph() {
    nodes_.clear();
    for (const auto & n : node_->get_node_names()) nodes_.push_back(n);
    topic_types_.clear();
    for (const auto & [t, types] : node_->get_topic_names_and_types()) {
      topic_types_[t] = types.empty() ? "" : types[0];
    }
    return nodes_;
  }

  /// 当前 graph 节点（全名，refreshGraph 后有效）。
  const std::vector<std::string> & nodes() const { return nodes_; }

  /// 短名匹配：graph 节点名（可能带命名空间）→ 末段。
  static std::string shortName(const std::string & graph_name) {
    const auto pos = graph_name.rfind('/');
    return pos == std::string::npos ? graph_name : graph_name.substr(pos + 1);
  }

  /// 探查指定节点（graph 全名）的发布/订阅/服务/action 详情。
  NodeView inspectNode(const std::string & graph_name) {
    NodeView v;
    v.name = graph_name;
    const std::string short_n = shortName(graph_name);

    // 服务：Humble 无"某节点的服务"查询，用 get_service_names_and_types 的
    // 名字前缀尽力而为（服务名通常为 /<节点>/xxx），**保留类型**。
    for (const auto & [svc, types] : node_->get_service_names_and_types()) {
      const std::string s = svc;
      const auto p1 = s.find('/', 1);
      if (p1 == std::string::npos) continue;
      const std::string svc_node = s.substr(1, p1 - 1);
      if (svc_node == short_n) {
        v.services.emplace_back(s, types.empty() ? "(?)" : types[0]);
      }
    }

    // action：rcl_action C API（Humble 无 C++ graph 包装）。action 名形如
    // /<节点>/<action>，按节点段匹配。
    {
      auto * handle = node_->get_node_base_interface()->get_rcl_node_handle();
      rcl_allocator_t alloc = rcl_get_default_allocator();
      rcl_names_and_types_t nat = rcl_get_zero_initialized_names_and_types();
      if (rcl_action_get_names_and_types(handle, &alloc, &nat) == RCL_RET_OK) {
        for (size_t i = 0; i < nat.names.size; ++i) {
          const std::string name(nat.names.data[i]);
          const auto p1 = name.find('/', 1);
          if (p1 == std::string::npos) continue;
          const std::string act_node = name.substr(1, p1 - 1);
          if (act_node == short_n) {
            const std::string type = nat.types[i].size > 0
              ? std::string(nat.types[i].data[0]) : "(?)";
            v.actions.emplace_back(name, type);
          }
        }
        const rcl_ret_t fini_ret = rcl_names_and_types_fini(&nat);
        if (fini_ret != RCL_RET_OK) {
          RCLCPP_WARN(node_->get_logger(), "rcl_names_and_types_fini failed: %d", fini_ret);
        }
      }
    }

    // 发布/订阅：对每个话题查端点归属。每话题一次 graph 查询（本地缓存，开销小）。
    for (const auto & [topic, type] : topic_types_) {
      const auto pubs = node_->get_publishers_info_by_topic(topic);
      const auto subs = node_->get_subscriptions_info_by_topic(topic);
      bool pub_here = false;
      for (const auto & ep : pubs) {
        if (shortName(ep.node_name()) == short_n) { pub_here = true; break; }
      }
      if (pub_here) {
        EndpointInfo e;
        e.topic = topic; e.type = type;
        e.peer = "subs " + std::to_string(subs.size());
        v.pubs.push_back(std::move(e));
      }
      bool sub_here = false;
      for (const auto & ep : subs) {
        if (shortName(ep.node_name()) == short_n) { sub_here = true; break; }
      }
      if (sub_here) {
        EndpointInfo e;
        e.topic = topic; e.type = type;
        e.peer = "pubs " + std::to_string(pubs.size());
        v.subs.push_back(std::move(e));
      }
    }
    return v;
  }

  /// 异步查询节点参数（~/list_parameters + ~/get_parameters）。
  /// 返回 true 表示已发起；结果写入 out->params / out->params_ok（回调内）。
  bool fetchParamsAsync(const std::string & graph_name, NodeView * out) {
    if (shortName(graph_name) == node_->get_name()) return false;  // 自身不可自服务
    auto cli = node_->create_client<rcl_interfaces::srv::ListParameters>(
      graph_name + "/list_parameters");
    if (!cli->wait_for_service(std::chrono::milliseconds(300))) {
      out->params_ok = false;   // 算法层等无参数服务 → 正常
      return false;
    }
    auto req = std::make_shared<rcl_interfaces::srv::ListParameters::Request>();
    req->depth = 1u;
    auto fut = cli->async_send_request(req).future.share();
    pending_params_.push_back({std::move(fut), graph_name, out});
    return true;
  }

  /// 结算参数查询（轮询 future 是否就绪；GUI 线程每 refresh 调一次）。
  void pumpParams() {
    for (auto & p : pending_params_) {
      if (p.fut.wait_for(std::chrono::milliseconds(0)) != std::future_status::ready) continue;
      try {
        auto resp = p.fut.get();
        if (!resp->result.names.empty()) {
          fetchParamValues(p.node_name, p.out, resp->result.names);
        } else {
          p.out->params_ok = true;   // 有服务但无参数
        }
      } catch (const std::exception &) {
        p.out->params_ok = false;
      }
      p.done = true;
    }
    pending_params_.erase(
      std::remove_if(pending_params_.begin(), pending_params_.end(),
                     [](const PendingParams & p) { return p.done; }),
      pending_params_.end());

    for (auto & v : pending_values_) {
      if (v.fut.wait_for(std::chrono::milliseconds(0)) != std::future_status::ready) continue;
      try {
        auto resp = v.fut.get();
        v.out->params.clear();
        for (std::size_t i = 0; i < v.names.size() && i < resp->values.size(); ++i) {
          v.out->params.emplace_back(v.names[i], paramValueToString(resp->values[i]));
        }
        v.out->params_ok = true;
      } catch (const std::exception &) {
        v.out->params_ok = false;
      }
      v.done = true;
    }
    pending_values_.erase(
      std::remove_if(pending_values_.begin(), pending_values_.end(),
                     [](const PendingValues & v) { return v.done; }),
      pending_values_.end());
  }

  /// rcl_interfaces ParameterValue → 显示字符串。
  static std::string paramValueToString(const rcl_interfaces::msg::ParameterValue & pv) {
    switch (pv.type) {
      case rcl_interfaces::msg::ParameterType::PARAMETER_BOOL:
        return pv.bool_value ? "true" : "false";
      case rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER:
        return std::to_string(pv.integer_value);
      case rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE:
        return std::to_string(pv.double_value);
      case rcl_interfaces::msg::ParameterType::PARAMETER_STRING:
        return pv.string_value;
      case rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER_ARRAY: {
        std::string s;
        for (const auto & x : pv.integer_array_value) { if (!s.empty()) s += ","; s += std::to_string(x); }
        return "[" + s + "]";
      }
      case rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE_ARRAY: {
        std::string s;
        for (const auto & x : pv.double_array_value) { if (!s.empty()) s += ","; s += std::to_string(x); }
        return "[" + s + "]";
      }
      case rcl_interfaces::msg::ParameterType::PARAMETER_STRING_ARRAY: {
        std::string s;
        for (const auto & x : pv.string_array_value) { if (!s.empty()) s += ","; s += x; }
        return "[" + s + "]";
      }
      default: return "(?)";
    }
  }

private:
  void fetchParamValues(const std::string & graph_name, NodeView * out,
                        const std::vector<std::string> & names) {
    const std::string svc = graph_name + "/get_parameters";
    auto cli = node_->create_client<rcl_interfaces::srv::GetParameters>(svc);
    if (!cli->wait_for_service(std::chrono::milliseconds(200))) {
      out->params_ok = false;
      return;
    }
    auto req = std::make_shared<rcl_interfaces::srv::GetParameters::Request>();
    req->names = names;
    auto fut = cli->async_send_request(req).future.share();
    pending_values_.push_back({std::move(fut), names, out});
  }

  struct PendingParams {
    rclcpp::Client<rcl_interfaces::srv::ListParameters>::SharedFuture fut;
    std::string node_name;
    NodeView * out{nullptr};
    bool done{false};
  };
  struct PendingValues {
    rclcpp::Client<rcl_interfaces::srv::GetParameters>::SharedFuture fut;
    std::vector<std::string> names;
    NodeView * out{nullptr};
    bool done{false};
  };

  rclcpp::Node::SharedPtr node_;
  std::vector<std::string> nodes_;
  std::map<std::string, std::string> topic_types_;

  std::vector<PendingParams> pending_params_;
  std::vector<PendingValues> pending_values_;
};

}  // namespace ylr1d_hmi

#endif  // YLR1D_HMI__MONITOR__NODE_INSPECTOR_HPP_