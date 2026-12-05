// command_converter.cpp —— 转换器自测实现（规划层 P2，2026-08-16 重构）。
// 与 ROS 无关，随 cmd_vel_bridge 编译进同一二进制；`--logic-test` 入口在 cmd_vel_bridge.cpp main。
#include "ylr1d_plan_nav/command_converter.hpp"

#include <cstdio>

namespace ylr1d_plan_nav {

bool command_converter_selftest() {
  using namespace std::chrono;
  bool ok = true;
  auto check = [&ok](bool cond, const char * name) {
    std::printf("%s %s\n", cond ? "PASS" : "FAIL", name);
    ok = ok && cond;
  };
  auto now = steady_clock::now();
  auto t = now;

  SegmentedMotionConverter sm;

  // 1) 暂停：cmd_vel≈0 → TRANSLATE speed=0（不是 STOP；占位发送初始化 last_send_）
  sm.update(NavVelCommand{0.0, 0.0, 0.0});
  auto d = sm.decide(false, false, t);
  check(d && d->mode == MotionMode::kTranslate && d->speed == 0.0 && d->direction == 0.0,
        "map: (0,0,0) -> TRANSLATE speed=0 (pause, not STOP)");
  if (d) sm.note_sent(*d, t);

  // 2) 旋转（STOP -> ROTATE 是 mode 切换，需滞回 kModeSwitchVotes tick）
  t += milliseconds(600);
  sm.update(NavVelCommand{0.0, 0.0, 0.5});
  bool s2 = false;
  for (int v = 1; v <= SegmentedMotionConverter::kModeSwitchVotes; ++v) {
    d = sm.decide(false, false, t);
    if (d) { s2 = true; break; }
    t += milliseconds(50);
  }
  check(s2 && d && d->mode == MotionMode::kRotate &&
        std::abs(d->speed - 0.5) < 1e-9, "map: (0,0,0.5) -> ROTATE speed=0.5");
  if (d) sm.note_sent(*d, t);

  // 3) 平移 + 方向（ROTATE -> TRANSLATE 也是 mode 切换）
  t += milliseconds(600);
  sm.update(NavVelCommand{0.3, 0.3, 0.0});
  bool s3 = false;
  for (int v = 1; v <= SegmentedMotionConverter::kModeSwitchVotes; ++v) {
    d = sm.decide(false, false, t);
    if (d) { s3 = true; break; }
    t += milliseconds(50);
  }
  check(s3 && d && d->mode == MotionMode::kTranslate &&
        std::abs(d->direction - std::atan2(0.3, 0.3)) < 1e-6 &&
        std::abs(d->speed - std::hypot(0.3, 0.3)) < 1e-9,
        "map: (0.3,0.3,0) -> TRANSLATE dir=pi/4 speed=0.424");
  if (d) sm.note_sent(*d, t);

  // 4) 防抢占风暴去重
  t += milliseconds(600);
  sm.update(NavVelCommand{0.0, 0.0, 0.4});   // 目标切换（translate -> rotate，mode 切换需滞回）
  bool switched = false;
  for (int v = 1; v <= SegmentedMotionConverter::kModeSwitchVotes; ++v) {
    d = sm.decide(false, false, t);
    if (d) { switched = true; break; }
    t += milliseconds(50);
  }
  check(switched && d && d->mode == MotionMode::kRotate && std::abs(d->speed - 0.4) < 1e-9,
        "dedup: mode switch after hysteresis (20 votes)");
  if (d) sm.note_sent(*d, t);

  // 4.5) ROTATE 内 speed 微调不重发（nav2 wz 连续变化若触发重发 → 转向反复重置超时）；
  //      但变化超 kSpeedSwitchTol（0.2）→ 重发（R1）。
  t += milliseconds(100);
  sm.update(NavVelCommand{0.0, 0.0, 0.45});  // speed 0.4→0.45（Δ0.05 < 0.2）
  d = sm.decide(false, false, t);
  check(!d, "dedup: rotate small speed change -> keep goal (no resend)");
  t += milliseconds(100);
  sm.update(NavVelCommand{0.0, 0.0, 0.7});   // speed 0.45→0.7（Δ0.25 > 0.2 → 重发，R1）
  d = sm.decide(false, false, t);
  check(d && d->mode == MotionMode::kRotate && std::abs(d->speed - 0.7) < 1e-9,
        "dedup: rotate big speed change -> new goal (R1)");
  if (d) sm.note_sent(*d, t);

  // 4.5b) R1：ROTATE 内 wz 反号 → 重发（防 nav2 反方向修正时机器人持续原方向旋转）
  t += milliseconds(100);
  sm.update(NavVelCommand{0.0, 0.0, -0.3});  // speed 0.7 → -0.3（反号）
  d = sm.decide(false, false, t);
  check(d && d->mode == MotionMode::kRotate && std::abs(d->speed + 0.3) < 1e-9,
        "dedup: rotate sign flip -> new goal (R1)");
  if (d) sm.note_sent(*d, t);

  // 4.6) 意图级：TRANSLATE dir 小变化不重发，大变化才发（mode 切换同样滞回）
  t += milliseconds(600);
  sm.update(NavVelCommand{0.5, 0.2, 0.0});   // dir=atan2(0.2,0.5)=0.38（rotate -> translate）
  bool switched2 = false;
  for (int v = 1; v <= SegmentedMotionConverter::kModeSwitchVotes; ++v) {
    d = sm.decide(false, false, t);
    if (d) { switched2 = true; break; }
    t += milliseconds(50);
  }
  check(switched2 && d && d->mode == MotionMode::kTranslate,
        "dedup: translate start after hysteresis");
  if (d) sm.note_sent(*d, t);
  t += milliseconds(100);
  sm.update(NavVelCommand{0.52, 0.24, 0.0}); // dir 0.38→0.43（Δ0.05 < kDirSwitchTol=0.5）→ 同目标
  d = sm.decide(false, false, t);
  check(!d, "dedup: translate small dir change -> keep goal");
  t += milliseconds(100);
  sm.update(NavVelCommand{0.1, 0.6, 0.0});   // dir 0.43→1.41（Δ0.98 > kDirSwitchTol=0.5）→ 新目标
  d = sm.decide(false, false, t);
  check(d && d->mode == MotionMode::kTranslate && std::abs(d->direction - std::atan2(0.6, 0.1)) < 1e-6,
        "dedup: translate big dir change -> new goal");
  if (d) sm.note_sent(*d, t);

  t += milliseconds(100);
  d = sm.decide(true, false, t);              // 同目标且执行中 → 不重发
  check(!d, "dedup: same target while active -> no resend");

  // 4.7) R0：暂停（speed=0）后同向低速重启 → 重发（否则机器人永不起步）
  t += milliseconds(600);
  sm.update(NavVelCommand{0.0, 0.0, 0.0});   // 暂停（dir 1.41→0，Δ>0.5 → 立即新目标）
  d = sm.decide(false, false, t);
  check(d && d->mode == MotionMode::kTranslate && d->speed == 0.0,
        "dedup: pause -> TRANSLATE speed=0");
  if (d) sm.note_sent(*d, t);
  t += milliseconds(100);
  sm.update(NavVelCommand{0.1, 0.0, 0.0});   // 同方向（dir=0）低速重启
  d = sm.decide(false, false, t);
  check(d && d->mode == MotionMode::kTranslate && std::abs(d->speed - 0.1) < 1e-9,
        "dedup: pause then same-dir restart -> new goal (R0)");
  if (d) sm.note_sent(*d, t);

  // 4.8) R2：reset_sent 后同目标允许重发（转译层重启/异常终止场景）
  t += milliseconds(100);
  sm.reset_sent();
  d = sm.decide(false, false, t);
  check(d && d->mode == MotionMode::kTranslate, "dedup: reset_sent -> resend allowed");
  if (d) sm.note_sent(*d, t);

  t += milliseconds(100);
  d = sm.decide(false, false, t);             // 完成后 200ms（<500ms 节流）→ 不重发
  check(!d, "dedup: within 500ms throttle -> no resend");

  t += milliseconds(500);
  d = sm.decide(false, false, t);             // 同目标超时后也不重发（duration=0 持续执行）
  check(!d, "dedup: same target never resent (preempt-storm fix)");

  t += milliseconds(100);
  d = sm.decide(false, true, t);              // 有在途 goal → 不叠加
  check(!d, "dedup: goal_pending -> no resend");

  // 5) 显式彻底停止：request_stop() → 发一次 STOP（导航结束/上层停止信号才用，中间暂停不用）
  t += milliseconds(100);
  sm.request_stop();
  d = sm.decide(false, false, t);
  check(d && d->mode == MotionMode::kStop && d->speed == 0.0,
        "stop: request_stop() -> STOP once (explicit)");
  if (d) sm.note_sent(*d, t);

  return ok;
}

}  // namespace ylr1d_plan_nav