// cmd_vel_bridge —— nav2 连续 cmd_vel → 转译层 ChassisMove action（规划层 P2，2026-08-16 重构）。
//
// 定位：nav2 输出连续 geometry_msgs/Twist（vx, vy, ω），转译层 ChassisMove 是离散
// "先转向后移动"模式（SDK 对齐，规划层设计 §一.2）。本节点是唯一适配层：
//   订阅 /cmd_vel → 指令转换模块（CommandConverter）→ 发 /chassis_move action（同时只活跃一个 goal）。
//
// 指令转换逻辑（cmd_vel → MotionCommand + 防抢占风暴去重）已提取到
// command_converter.{hpp,cpp} 的**纯逻辑模块**（无 ROS 依赖），本节点只做 ROS 通信骨架：
//   订阅 cmd_vel → converter->update() → converter->decide() → 发 action + goal 生命周期。
// 未来改"复杂指令转换"（边转边平移分解、多段路径等）只改 converter 实现，本节点零改动。
//
// 抢占风暴背景（2026-08-16 实跑发现）：bridge 每 50ms tick 重复发相同 goal →
// 转译层"新 goal 抢占旧 goal"不断 abort 正在执行的 goal → 转向永远不到位、机器人不动。
// 修复：在途标志 + 同目标永不重发 + 意图级判定（见 command_converter.hpp 三条去重规则）。
//
// 线程：单线程（回调即处理），与转译层同风格；action feedback 异步回调。
#include "ylr1d_plan_nav/cmd_vel_bridge.hpp"
#include "ylr1d_plan_nav/command_converter.hpp"

#include <rclcpp_action/rclcpp_action.hpp>

#include <chrono>
#include <string>

namespace ylr1d_plan_nav {

namespace {
/// 规划速度放大倍数（2026-08-18 用户实测调参）：nav2 DWB 规划输出速度偏小，
/// 直接下发车几乎不动；平移 ×5、旋转 ×2.5 补偿（放大放在发送层，converter
/// 去重/自测不受影响；限速实测远未达到，无需放宽）。
constexpr double kTranslateScale = 1.0;   // 真机：命令即真实速度（仿真 DWB 偏小补偿已不需要）
constexpr double kRotateScale = 1.0;
}  // namespace

CmdVelBridge::CmdVelBridge(const rclcpp::NodeOptions & options)
  : Node("cmd_vel_bridge", options)
{
  // 默认用三态分段转换器；未来复杂转换在此替换实现即可（不改通信骨架）
  converter_ = std::make_unique<SegmentedMotionConverter>();

  // 订阅 nav2 cmd_vel（可 remap）
  cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
    "cmd_vel", 10,
    [this](const geometry_msgs::msg::Twist::SharedPtr m) { onCmdVel(*m); });

  // action client：调转译层 /chassis_move
  chassis_client_ = rclcpp_action::create_client<ChassisMove>(this, "chassis_move");

  // 定时推进转换器（检查 feedback phase / 超时）
  timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() { tick(); });

  RCLCPP_INFO(get_logger(), "cmd_vel_bridge ready: /cmd_vel -> /chassis_move");
}

void CmdVelBridge::onCmdVel(const geometry_msgs::msg::Twist & tw) {
  std::lock_guard<std::mutex> lk(mtx_);
  // 角速度直通（真机：SDK +wz=逆时针，与 nav2 ROS 约定一致；仿真标定取反已移除，
  // 若实测 +wz 为顺时针在此改回 -tw.angular.z）。不影响 TRANSLATE。
  converter_->update(NavVelCommand{tw.linear.x, tw.linear.y, tw.angular.z});
  last_cmd_vel_ts_ = std::chrono::steady_clock::now();
}

void CmdVelBridge::tick() {
  if (!chassis_client_->wait_for_action_server(std::chrono::milliseconds(100))) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                         "chassis_move action server not available");
    return;
  }
  std::lock_guard<std::mutex> lk(mtx_);
  const auto now = std::chrono::steady_clock::now();
  // R4：在途标志看门狗——2s 未收到 goal_response（action server 挂起/DDS 异常）→
  // 清标志 + 重置转换器已发状态，允许按当前意图重发（否则永久静默）。
  if (goal_pending_ && now - pending_since_ > std::chrono::seconds(2)) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                         "goal response timeout (>2s), clearing pending to retry");
    goal_pending_ = false;
    converter_->reset_sent();
  }
  // R3：cmd_vel 断流检测——nav2 停发/崩溃后按最后指令持续运动；>1s 无新消息发一次
  // request_stop（转向回正停车），并节流告警。
  if (converter_->has_command() && !last_cmd_vel_ts_.time_since_epoch().count() == 0) {
    const bool stale = now - last_cmd_vel_ts_ > std::chrono::seconds(1);
    if (stale && !cmd_stale_prev_) {
      RCLCPP_WARN(get_logger(), "cmd_vel stale (>1s), requesting stop");
      converter_->request_stop();
    }
    cmd_stale_prev_ = stale;
  }
  auto cmd = converter_->decide(active_goal_ && !goal_done_, goal_pending_, now);
  if (cmd) {
    converter_->note_sent(*cmd, now);
    sendGoal(*cmd);
  }
}

void CmdVelBridge::sendGoal(const MotionCommand & cmd) {
  // 记录本次发送的 goal（ClientGoalHandle 无 get_goal；反馈在回调里读 phase）
  goal_pending_ = true;
  pending_since_ = std::chrono::steady_clock::now();

  auto goal = ChassisMove::Goal();
  goal.mode = static_cast<int8_t>(cmd.mode);
  goal.direction = cmd.direction;
  // 规划速度放大（2026-08-18 用户实测）：nav2 DWB 规划输出速度偏小，直接下发
  // 车几乎不动——平移 speed×kTranslateScale、旋转 ×kRotateScale 补偿。
  // 放大放在发送层：converter 的去重/自测仍基于原始意图，不受影响。
  goal.speed = cmd.speed;
  if (cmd.mode == MotionMode::kTranslate) {
    goal.speed *= kTranslateScale;
  } else if (cmd.mode == MotionMode::kRotate) {
    goal.speed *= kRotateScale;
  }
  goal.duration = cmd.duration;

  RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
                       "cmd_vel_bridge -> chassis_move mode=%d dir=%.2f speed=%.2f",
                       static_cast<int>(cmd.mode), cmd.direction, cmd.speed);

  auto send_opt = rclcpp_action::Client<ChassisMove>::SendGoalOptions();
  send_opt.goal_response_callback =
    [this](const GoalHandle::SharedPtr & gh) {
      std::lock_guard<std::mutex> lk(mtx_);
      goal_pending_ = false;
      if (gh) {
        active_goal_ = gh;
        goal_done_ = false;
        RCLCPP_DEBUG(get_logger(), "goal accepted");
      } else {
        // 被拒（translate goal_cb 校验拒绝 / 瞬态）→ 重置已发状态，下次 tick 重发；
        // 否则 sent_any_ 保持、无活跃 goal 也不重发 → 机器人永久不动。
        RCLCPP_WARN(get_logger(), "goal rejected by translate, reset to resend");
        converter_->reset_sent();
      }
    };
  send_opt.feedback_callback =
    [this](GoalHandle::SharedPtr, const std::shared_ptr<const ChassisMove::Feedback> fb) {
      std::lock_guard<std::mutex> lk(mtx_);
      last_phase_ = fb->phase;
    };
  send_opt.result_callback =
    [this](const GoalHandle::WrappedResult & res) {
      std::lock_guard<std::mutex> lk(mtx_);
      // 只处理"当前活跃 goal"的结果：被新 goal 抢占的旧 goal 结果晚到（goal_id 不匹配
      // 当前 active_goal_）时不误清新 goal——否则 A 被 B 抢占后 A 的 result 会把 B 的
      // active_goal_ 清掉，decide 误判"无活跃 goal"→ 每 tick 重发 → 抢占风暴（2026-08-18 实跑）。
      if (!active_goal_ || res.goal_id != active_goal_->get_goal_id()) {
        return;
      }
      const bool ok = (res.code == rclcpp_action::ResultCode::SUCCEEDED);
      goal_done_ = true;
      active_goal_.reset();
      if (!ok) {
        if (goal_pending_) {
          // 我们已发出替代 goal（意图变化触发的正常抢占）→ 不重置，等新 goal 推进。
          RCLCPP_WARN(get_logger(), "chassis_move %s (superseded by new goal)",
                      res.result ? res.result->message.c_str() : "no message");
        } else {
          // 无替代 goal 的异常终止（转译层重启 / action 服务端异常）→ 重置已发状态，
          // 下次 tick 按当前意图重发（R2），避免链路永久静默。
          RCLCPP_WARN(get_logger(), "chassis_move %s (reset converter to resend)",
                      res.result ? res.result->message.c_str() : "no message");
          converter_->reset_sent();
        }
      } else {
        RCLCPP_INFO(get_logger(), "chassis_move succeeded: %s",
                    res.result ? res.result->message.c_str() : "no message");
      }
    };
  chassis_client_->async_send_goal(goal, send_opt);
}

}  // namespace ylr1d_plan_nav

int main(int argc, char ** argv) {
  // 静态自测模式：不建 ROS 图、不依赖 DDS/网络（ylr1d_test plan 测试调用）
  if (argc > 1 && std::string(argv[1]) == "--logic-test") {
    return ylr1d_plan_nav::command_converter_selftest() ? 0 : 1;
  }
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ylr1d_plan_nav::CmdVelBridge>());
  rclcpp::shutdown();
  return 0;
}