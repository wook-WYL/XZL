#!/usr/bin/env bash
# 一键停止并清理 YLR1D 仿真栈（A 档：统一的退出/清理入口）。
#
# 覆盖：Gazebo（gzserver/gzclient/gazebo）、composition 容器、各层独立节点、
#       rviz2、残留的 ros2 launch 编排进程（杀父进程以回收其僵尸子进程）、
#       ros2 daemon（清僵尸 graph 缓存）、/tmp xacro 临时 URDF。
# 用法：bash stop_all.sh
#
# 说明：一律用字符类 pkill -f（模式文本含字符类，不会自匹配本脚本命令行，
#       CLAUDE.md 陷阱 11）；进程清单与 ylr1d_test 的 cleanup_residual 保持一致。
#       第一遍 SIGTERM，1s 后第二遍 SIGKILL 兜底顽固进程。
set -u

PATTERNS=(
  "[g]zserver" "[g]zclient" "[g]azebo"
  "[r]viz2"
  "[c]omponent_container_mt"
  "[r]obot_state_publisher" "[j]oint_state_publisher_gui" "[s]pawner"
  "[t]ranslate_server" "[a]rm_control" "[c]hassis_control"
  "[s]teering_sim" "[w]heels_sim" "[t]orso_sim" "[l]eft_arm_sim" "[r]ight_arm_sim"
  "[i]mage_receiver" "[c]amera_info_receiver" "[p]oint_cloud_receiver" "[l]aser_scan_receiver"
  "[i]mu_receiver" "[h]ealth_aggregator" "[j]oint_state_receiver" "[j]oint_state_estimator"
  "[w]heel_odometry" "[c]ontrol_feedback_guard" "[s]ensor_dispatch"
  "[y]lr1d_hmi"
  "[m]ove_group" "[m]oveit_bridge"
  # 规划层 nav2 / 定位（2026-08-18：多次 bringup 的 nav2/感知残留是 WSL load 高、
  # DDS 端口锁、rviz 卡顿的重要帮凶，必须纳入清场）
  "[c]md_vel_bridge" "[p]lanner_server" "[c]ontroller_server" "[b]t_navigator"
  "[b]ehavior_server" "[l]ifecycle_manager" "[a]mcl" "[m]ap_server"
  "[e]kf_node" "[r]obot_localization"
)

for pat in "${PATTERNS[@]}"; do
  pkill -f "$pat" 2>/dev/null
done

# 顽固进程第二遍 SIGKILL（Gazebo/容器可能忽略 SIGTERM）
sleep 1
for pat in "${PATTERNS[@]}"; do
  pkill -9 -f "$pat" 2>/dev/null
done

# 残留的 ros2 launch 编排进程：杀掉父进程可回收其僵尸子进程（pkill 杀不掉 defunct）
pkill -f "[r]os2 launch" 2>/dev/null
sleep 1
pkill -9 -f "[r]os2 launch" 2>/dev/null

# ros2 daemon 重启：清掉僵尸 graph 缓存（陷阱 17），避免 node list/param 假故障
timeout 15 ros2 daemon stop >/dev/null 2>&1 || true

# /tmp xacro 临时 URDF（process_xacro_to_urdf 产物；launch 退出钩子之外的兜底）
rm -f /tmp/tmp*.urdf 2>/dev/null || true

# B5：bringup 单实例互斥锁（异常退出如 kill -9 时 launch OnShutdown 未触发，
# 此处兜底删除，避免下次启动被陈旧锁拒绝）。
rm -f /tmp/ylr1d_bringup.lock 2>/dev/null || true

# FastDDS SHM 端口锁（2026-08-18 实测）：残留 gzserver/nav2 进程被杀后其 SHM 锁文件
# 可能残留，导致下一个 DDS 参与者 init 失败（"Failed init_port fastrtps_port7411/7413"）
# → gzserver 起不来。清场兜底删除。
rm -f /dev/shm/fastrtps_port*.lock 2>/dev/null || true

# 残留核查（若有，多半是 defunct 僵尸——需要 kill 其父进程，或等 init 回收）
LEFT=$(ps -eo comm,args | grep -iE 'gzserver|gzclient|gazebo|component_container|steering_sim|wheels_sim|torso_sim|left_arm_sim|right_arm_sim|translate_server|image_receiver|health_aggregator|move_group|moveit_bridge' | grep -v grep | head -5)
if [ -n "$LEFT" ]; then
  echo "stop_all: 仍有残留（可能为 defunct 僵尸，检查其父进程）："
  echo "$LEFT"
else
  echo "stop_all: done"
fi
