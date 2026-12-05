// CompositeController 基类实现（参数/状态路由与分发，声明见 composite_controller.hpp）。
#include "ylr1d_algorithm/controller/composite_controller.hpp"

#include <exception>
#include <stdexcept>
#include <utility>

namespace ylr1d_algorithm {

void CompositeController::set_param(const std::string & key,
                                       const Eigen::VectorXd & value) {
  const key::Part part = key::split(key);
  if (part.id.empty()) {
    apply_self(part.param, value);  // 组合控制器自身参数
    return;
  }
  distribute(route(part.id), part.param, value);
}

Eigen::VectorXd CompositeController::get_param(const std::string & key) const {
  const key::Part part = key::split(key);
  if (part.id.empty()) return {};  // 自身参数未持久化，无可查
  const Units & us = route(part.id);
  if (us.empty()) return {};
  return us[0]->get_param(part.param);
}

void CompositeController::set_state(const std::string & key,
                                    const Eigen::VectorXd & value) {
  const key::Part part = key::split(key);
  if (part.id.empty()) {
    // 无单元前缀 → 广播到全部单元（与参数分发同一规则：标量广播/等长切片）
    distribute(all_, part.param, value);
    return;
  }
  distribute(route(part.id), part.param, value);
}

Eigen::VectorXd CompositeController::get_state(const std::string & key) const {
  const key::Part part = key::split(key);
  if (!part.id.empty()) {
    const Units & us = route(part.id);
    if (us.empty()) return {};
    return us[0]->get_state(part.param);
  }
  // 无单元前缀 → 聚合全部子单元同 key 状态（拼接，顺序 = all_ 装配序）；
  // 全部子单元无此状态 → 抛（调用方如状态话题据此转 plant 取数）。
  Eigen::VectorXd out;
  bool any = false;
  for (auto * u : all_) {
    try {
      const Eigen::VectorXd v = u->get_state(part.param);
      const Eigen::Index old = out.size();
      out.conservativeResize(old + v.size());
      out.segment(old, v.size()) = v;
      any = true;
    } catch (const std::exception &) {}
  }
  if (!any) {
    throw std::invalid_argument("CompositeController: no unit has state '" + key + "'");
  }
  return out;
}

void CompositeController::reset_state() {
  for (auto * u : all_) u->reset_state();
}

void CompositeController::initialize() {
  for (auto * u : all_) u->initialize();
}

const CompositeController::Units & CompositeController::route(
    const std::string & id) const {
  auto it = targets_.find(id);
  if (it == targets_.end()) {
    throw std::invalid_argument("CompositeController: unknown unit id '" + id + "'");
  }
  return it->second;
}

void CompositeController::distribute(const Units & units, const std::string & param,
                                     const Eigen::VectorXd & value) const {
  if (units.empty()) return;  // 空目标集合（如无夹爪组）静默跳过
  if (value.size() == 1) {
    // 标量 → 广播（每单元收到 1 维标量）
    const Eigen::VectorXd scalar = Eigen::VectorXd::Constant(1, value[0]);
    for (auto * u : units) u->set_param(param, scalar);
  } else if (value.size() == static_cast<Eigen::Index>(units.size())) {
    // 组维度数组 → 按切片（单元 k 收到 {value[k]}）
    for (std::size_t k = 0; k < units.size(); ++k) {
      units[k]->set_param(param,
                             value.segment(static_cast<Eigen::Index>(k), 1));
    }
  } else {
    throw std::invalid_argument("CompositeController: size " +
                                std::to_string(value.size()) + " for " +
                                std::to_string(units.size()) + " units");
  }
}

void CompositeController::apply_self(const std::string & param,
                                     const Eigen::VectorXd &) {
  throw std::invalid_argument("CompositeController: unknown composite param '" +
                              param + "'");
}

}  // namespace ylr1d_algorithm
