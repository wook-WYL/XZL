// command_converter.hpp —— nav2 指令 → 转译层动作指令 的转换模块（规划层 P2，2026-08-16 重构）
//
// 职责单一：把 nav2 的连续速度指令（NavVelCommand）转换为适合转译层 ChassisMove 的
// 离散动作指令（MotionCommand）。**纯 C++ 无 ROS**，与 nav2 节点、ROS 通信彻底解耦——
// 后续要改"复杂指令转换"（边转边平移分解、多段路径、自定义避障分段等）只改本模块，
// 不动 cmd_vel_bridge 的 ROS 通信骨架（订阅 /cmd_vel、发 action、goal 生命周期都在
// bridge 里，与转换逻辑无关）。
//
// 分层：
//   NavVelCommand              输入（nav2 /cmd_vel 语义：车体系 vx/vy/wz）
//   MotionCommand              输出（转译层 ChassisMove 语义：mode/direction/speed/duration）
//   CommandConverter           抽象接口（未来可换实现）
//   SegmentedMotionConverter   当前实现：三态分段状态机（STOP/ROTATE/TRANSLATE + 防抢占去重）
//
// 语义（与转译层 ChassisMove 对齐，SDK 不支持边平移边旋转）：
//   kTranslate  : 平移（direction=atan2(vy,vx)，speed=|v|）
//   kRotate     : |ω| 大（原地旋转，speed=ω，direction 忽略）
//   kStop       : 彻底停止（转向复位 + goal 结束）——**仅由 request_stop() 显式触发**，
//                 不在 decide() 对 cmd_vel≈0 自动产生。
//   cmd_vel≈0（|v|≈0 且 |ω|≈0）：**暂停**——输出 TRANSLATE+direction=0+speed=0（保持
//     姿态、转向角不复位、goal 不结束，可随时恢复移动），而非 STOP（2026-08-16 修正：
//     nav2 中间减速/重规划会输出 0，若映射 STOP 会频繁转向复位、打断导航）。
// 防抢占风暴：转译层"新 goal 抢占旧 goal"，同目标重复发会 abort 正在执行的 goal
// （转向永远不到位）。三条去重规则：在途不叠加 / 执行中不重发 / 同目标 500ms 节流。
#ifndef YLR1D_PLAN_NAV__COMMAND_CONVERTER_HPP_
#define YLR1D_PLAN_NAV__COMMAND_CONVERTER_HPP_

#include <chrono>
#include <cmath>
#include <optional>

namespace ylr1d_plan_nav {

/// 动作模式（数值与 ylr1d_translate/action/ChassisMove 的 mode 字段一致，便于直接映射）
enum class MotionMode : int8_t {
  kTranslate = 0,   // 平移：direction=运动方向(rad)，speed=线速度
  kRotate = 1,      // 原地旋转：speed=角速度(rad/s)
  kStop = 2,        // 停止
};

/// 输入：nav2 速度指令（车体系，与 geometry_msgs/Twist 语义对应但无 ROS 依赖）
struct NavVelCommand {
  double vx{0.0};   // 前进速度 (m/s)
  double vy{0.0};   // 侧向速度 (m/s)
  double wz{0.0};   // 角速度 (rad/s)，正=逆时针（ROS 约定）
};

/// 输出：转译层动作指令
struct MotionCommand {
  MotionMode mode{MotionMode::kStop};
  double direction{0.0};  // 平移方向(rad)；rotate/stop 忽略
  double speed{0.0};      // 平移=线速度；rotate=角速度；stop=0
  double duration{0.0};   // 0 = 持续执行直到新指令（对齐 ChassisMove duration=0）
};

/// 抽象接口：nav2 指令 → 转译层动作指令 的转换器。
/// 未来换复杂转换逻辑时，实现本接口替换 SegmentedMotionConverter 即可，bridge 零改动。
class CommandConverter {
public:
  virtual ~CommandConverter() = default;

  /// 记录最新 nav2 指令（节点收到 /cmd_vel 时调用）
  virtual void update(const NavVelCommand & cmd) = 0;

  /// 决策：返回要发送的转译层动作指令（nullopt = 不发送）。
  /// @param goal_active  有已接受且未完成的 goal（active_goal_ && !goal_done_）
  /// @param goal_pending 有在途 goal（已发送未收到响应）
  /// @param now          当前时刻（steady）
  virtual std::optional<MotionCommand> decide(
      bool goal_active, bool goal_pending,
      std::chrono::steady_clock::time_point now) = 0;

  /// 记录"已发送"（发送 goal 后调用，供去重状态更新）
  virtual void note_sent(const MotionCommand & cmd,
                         std::chrono::steady_clock::time_point now) = 0;

  /// 显式请求"彻底停止"（发 STOP goal，转向复位并结束）。中间暂停**不用**本方法——
  /// 由 decide() 对 cmd_vel≈0 自动输出 TRANSLATE+speed=0 表达。仅导航结束（上层停止
  /// 信号 / hmi 停止按钮 / nav2 goal 完成）时调用一次。
  virtual void request_stop() = 0;

  /// 清空"已发送"状态（R2：转译层重启 / goal 异常终止后，允许按当前意图重新发送）。
  virtual void reset_sent() = 0;

  /// 是否已收到过指令（断流检测等外部逻辑用）。
  virtual bool has_command() const = 0;
};

/// 三态分段状态机：nav2 连续速度流 → STOP/ROTATE/TRANSLATE 分段动作（当前实现）。
/// 关键难点是防抢占风暴（见头注释），已沉淀为三条去重规则 + mode 切换滞回。
class SegmentedMotionConverter : public CommandConverter {
public:
  static constexpr double kVelEps = 0.02;      // |v| 判定阈值 (m/s)
  static constexpr double kOmegaEps = 0.02;    // |ω| 判定阈值 (rad/s)
  // 0.15 → 0.35（2026-08-18 用户实测）：nav2 全向输出 v/wz 混合，0.15 阈值太敏感——
  // wz 稍大就切 ROTATE、转完又切回 TRANSLATE，大部分时间在转向调轮子而非移动。
  // 调大后仅明显角速度才进 ROTATE 段，小角度修正并入 TRANSLATE（方向=合速度方向）。
  static constexpr double kTurnThresh = 0.35;  // |Δheading| 超此值 → ROTATE 段
  static constexpr double kSpeedSwitchTol = 0.2;  // 意图级速度变化阈值：ROTATE 反号/大幅变化、
                                                  // TRANSLATE 暂停恢复/大幅变化视为新目标重发
  // 0.3 → 0.5（2026-08-18 用户实测）：方向变化更晚才切 steering，减少"轮子频繁重定位"。
  static constexpr double kDirSwitchTol = 0.5;    // TRANSLATE 方向变化阈值（意图级，~29°）
  static constexpr int kModeSwitchVotes = 20;     // mode 切换滞回：连续 20 tick（50ms×20=1s real）同意图

  void update(const NavVelCommand & cmd) override {
    last_vx_ = cmd.vx; last_vy_ = cmd.vy; last_wz_ = cmd.wz;
    last_v_ = std::hypot(cmd.vx, cmd.vy);
    have_cmd_ = true;
  }

  void request_stop() override { stop_requested_ = true; }

  void reset_sent() override {
    sent_any_ = false;
    last_mode_ = MotionMode::kStop;
    last_direction_ = 0.0;
    last_speed_ = 0.0;
    mode_votes_ = 0;
  }

  bool has_command() const override { return have_cmd_; }

  std::optional<MotionCommand> decide(
      bool goal_active, bool goal_pending,
      std::chrono::steady_clock::time_point now) override {
    if (!have_cmd_) return std::nullopt;
    // goal_active / now 为接口预留（执行中同目标不重发 / 节流未来可改由这两者判定，
    // 当前去重用 sent_any_+same+last_send_ 成员实现），显式标注避免 unused 警告。
    (void)goal_active;
    (void)now;

    // 0) 显式彻底停止优先（request_stop）：发一次 STOP，之后回到 decide 的正常映射
    if (stop_requested_) {
      stop_requested_ = false;
      return MotionCommand{MotionMode::kStop, 0.0, 0.0, 0.0};
    }

    // 1) 计算目标（mode/direction/speed）
    MotionMode mode; double dir; double speed;
    if (last_v_ <= kVelEps && std::abs(last_wz_) <= kOmegaEps) {
      // 暂停（2026-08-16 修正）：TRANSLATE + speed=0，保持姿态、goal 不结束、可恢复。
      // 不用 STOP——nav2 中间减速/重规划输出 0 时，STOP 会转向复位并结束 goal，
      // 下次运动要重新转向（打断导航）。仅 request_stop() 才发 STOP。
      mode = MotionMode::kTranslate; dir = 0.0; speed = 0.0;
    } else if (std::abs(last_wz_) > kOmegaEps &&
               (last_v_ <= kVelEps || std::abs(last_wz_) > kTurnThresh)) {
      mode = MotionMode::kRotate; dir = 0.0; speed = last_wz_;
    } else {
      mode = MotionMode::kTranslate; dir = std::atan2(last_vy_, last_vx_); speed = last_v_;
    }

    // 2) 防抢占风暴去重（2026-08-16 实跑迭代）：
    //    - same 含 speed（nav2 旋转速度变化若只看 mode+dir 会误判同目标）；
    //    - **同目标永不重发**（关键）：转译层 ROTATE duration=0 持续执行，重复发相同
    //      goal 会不断抢占（translate "superseded by new goal"）→ 转向永远被打断、
    //      机器人不动。仅当目标（mode/dir/speed）变化才发新 goal（转译层抢占语义）。
    if (goal_pending) return std::nullopt;
    // 意图级同目标判定 + mode 切换滞回（2026-08-16 实跑迭代）：
    //   nav2 输出连续平滑 cmd_vel（DWB 混合 vx/vy/wz），translate 是离散"转向→移动"
    //   goal。若逐帧对比（小变化即新目标）→ 每帧发新 goal → 抢占风暴 → 转向反复被打断。
    //   仅当**意图**变化才发新 goal：
    //   - ROTATE：speed 变化不重发（转向目标固定，速率偏差可接受）；
    //   - TRANSLATE：dir 变化 > kDirSwitchTol（运动方向目标变化）→ 发（speed 微调不切）；
    //   - **mode 切换（ROTATE↔TRANSLATE↔STOP）需连续 kModeSwitchVotes 个 tick 同意图**
    //     才执行（滞回防抖）——nav2 的混合 cmd_vel 会让逐帧 mode 判定在阈值附近抖动。
    bool same = (mode == last_mode_);
    if (same && mode == MotionMode::kRotate) {
      // ROTATE：speed 微调不重发（转向目标固定，wz 连续变化若触发重发 → 转向反复重置
      // 超时）；但 **wz 反号**或变化超 kSpeedSwitchTol 重发（R1：否则 nav2 反方向修正时
      // 机器人持续原方向旋转，只能等过零切 TRANSLATE 再切回，延迟 ~2s+）。
      const double dv = std::abs(speed - last_speed_);
      const bool sign_flip = (speed > 0.0) != (last_speed_ > 0.0);
      same = !sign_flip && dv < kSpeedSwitchTol;
    } else if (same && mode == MotionMode::kTranslate) {
      // TRANSLATE：dir 变化 > kDirSwitchTol 重发；speed 从 0 恢复（暂停后同向重启，R0）
      // 或变化超 kSpeedSwitchTol 也重发——否则暂停后同向低速重启被判同目标永不重发、
      // 机器人永不起步。
      const double dv = std::abs(speed - last_speed_);
      const bool resume = last_speed_ == 0.0 && speed > 0.0;
      same = (std::abs(dir - last_direction_) < kDirSwitchTol) &&
             !resume && dv < kSpeedSwitchTol;
    }
    if (sent_any_ && same) { mode_votes_ = 0; return std::nullopt; }
    if (sent_any_ && !same && mode == last_mode_) {
      // 同 mode（TRANSLATE）的方向变化：立即发
      mode_votes_ = 0;
    } else if (sent_any_ && mode != last_mode_) {
      // mode 切换：滞回防抖（连续 N tick 同意图才切）
      if (++mode_votes_ < kModeSwitchVotes) return std::nullopt;
    }
    // 从未发过则首条总是发

    return MotionCommand{mode, dir, speed, 0.0};
  }

  void note_sent(const MotionCommand & cmd,
                 std::chrono::steady_clock::time_point now) override {
    sent_any_ = true;
    last_mode_ = cmd.mode;
    last_direction_ = cmd.direction;
    last_speed_ = cmd.speed;
    last_send_ = now;
  }

private:
  bool stop_requested_{false};                 // request_stop() 置位，decide 发一次 STOP 后清除
  bool have_cmd_{false};
  bool sent_any_{false};                       // 是否已发送过（首条总是发）
  int mode_votes_{0};                          // mode 切换滞回计数
  double last_vx_{0.0}, last_vy_{0.0}, last_wz_{0.0}, last_v_{0.0};
  MotionMode last_mode_{MotionMode::kStop};
  double last_direction_{0.0};
  double last_speed_{0.0};
  std::chrono::steady_clock::time_point last_send_{};
};

/// 转换器自测（--logic-test）：映射 + 去重断言，返回 true=全过（无 ROS 依赖）
bool command_converter_selftest();

}  // namespace ylr1d_plan_nav

#endif  // YLR1D_PLAN_NAV__COMMAND_CONVERTER_HPP_