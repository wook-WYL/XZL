#ifndef YLR1D_HMI__COMMON__HEALTH_PARSE_HPP_
#define YLR1D_HMI__COMMON__HEALTH_PARSE_HPP_

// 健康状态串统一解析（A 档：三套发布端的格式约定 + 单点解析，消费方不再各自硬编码前缀）。
//
// 约定（std_msgs/String，各发布端 500ms 周期）：
//   OK                    —— 全部正常
//   STALE:<明细>           —— 数据断流（控制层：STALE:<组>(<秒>),...；感知层：STALE:<标签>(<秒>),...）
//   NO_CMD_SUB:<组>,...    —— 控制层：输出新鲜但 /plant/<组>/cmd 无人订阅
//   E_STOP:<组>            —— 物理层：加速度命令断流急停（位置组保持 / wheels 归零）
//   AWAITING_ACCEL         —— 控制层：尚未收到算法层输出（算法层未起，非异常）
//   AWAITING_FEEDBACK      —— 物理层：尚未收到初始化测量（感知层未并入，非异常）
//   <节点名>(unavailable)  —— 感知层：某接收节点健康片段缺失（节点未起/片段未到）
//
// 变更健康状态语义时须同步：各发布端（控制层两节点 / plant_sim / health_aggregator）、
// 本解析器、CLAUDE.md 陷阱 18、对应测试断言——四处一致（CLAUDE.md 陷阱 18 有清单）。

#include <string>

namespace ylr1d_hmi {

enum class HealthState {
  Ok,          // OK
  Stale,       // STALE:...
  NoCmdSub,    // NO_CMD_SUB:...
  EStop,       // E_STOP:...
  Awaiting,    // AWAITING_ACCEL / AWAITING_FEEDBACK（未就绪，非异常）
  Unavailable, // <节点名>(unavailable)
  Unknown,     // 其它 / 无法识别
};

/// 解析健康状态串 → 枚举（前缀匹配，只判状态类别）。
inline HealthState parseHealthState(const std::string & s) {
  if (s == "OK") return HealthState::Ok;
  if (s.rfind("STALE:", 0) == 0) return HealthState::Stale;
  if (s.rfind("NO_CMD_SUB:", 0) == 0) return HealthState::NoCmdSub;
  if (s.rfind("E_STOP:", 0) == 0) return HealthState::EStop;
  if (s.rfind("AWAITING", 0) == 0) return HealthState::Awaiting;
  if (s.find("(unavailable)") != std::string::npos) return HealthState::Unavailable;
  return HealthState::Unknown;
}

/// 提取状态明细（冒号后内容；无冒号返回空串）。消费方展示用。
inline std::string healthStateDetail(const std::string & s) {
  const auto pos = s.find(':');
  return pos == std::string::npos ? std::string() : s.substr(pos + 1);
}

}  // namespace ylr1d_hmi

#endif  // YLR1D_HMI__COMMON__HEALTH_PARSE_HPP_
