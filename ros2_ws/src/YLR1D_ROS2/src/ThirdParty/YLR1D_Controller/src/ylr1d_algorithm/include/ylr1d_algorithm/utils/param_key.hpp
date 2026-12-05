#ifndef YLR1D_ALGORITHM__UTILS__PARAM_KEY_HPP_
#define YLR1D_ALGORITHM__UTILS__PARAM_KEY_HPP_

#include <cstddef>
#include <string>

namespace ylr1d_algorithm::key {

/// 控制器参数名前缀（与 plant.* 区分）。组合控制器直接消费节点完整参数名，
/// split 时剥离此前缀；plant 参数以 plant. 前缀进入被控对象（仅展示，set 拒绝）。
inline constexpr const char * kControllerPrefix = "controller.";
inline constexpr std::size_t kControllerPrefixLen = sizeof("controller.") - 1;

/// 参数/状态 key 拆分（A1，原 `split_key` 各组合控制器重复实现）：`"<单元标识>.<参数名>"`。
/// 可选 `controller.` 前缀（节点参数名）在拆解前剥离；无点分隔时 id 为空、param 为整串
/// （组合控制器自身参数/状态）。
struct Part {
  std::string id;     // 单元标识（"whole"/"joints_list"/"gripper_list"/"joints_<j>"），空 = 自身
  std::string param;  // 单元内参数名（"kp"/"ki"/"kd"/"output_limit"/...）
};

inline Part split(const std::string & key) {
  const std::string k = (key.rfind(kControllerPrefix, 0) == 0)
                            ? key.substr(kControllerPrefixLen)
                            : key;
  const std::size_t dot = k.find('.');
  if (dot == std::string::npos) return Part{"", k};
  return Part{k.substr(0, dot), k.substr(dot + 1)};
}

}  // namespace ylr1d_algorithm::key

#endif  // YLR1D_ALGORITHM__UTILS__PARAM_KEY_HPP_
