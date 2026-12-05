# YLR1D 演示指南

> **定位**：展示 / 验收手册——5 个演示脚本、操作与预期效果。读者：演示者 / 验收者。
> **入口关系**：根 [README.md](../README.md)（门面：简介 / 快速开始）→ 本手册；演示细节对应的架构与接口见 [architecture.md](architecture.md) / [api-reference.md](api-reference.md)。

> **前置**：WSL 终端 `source install/setup.bash`；如需 GPU 软渲染 `export LIBGL_ALWAYS_SOFTWARE=1`。
> **清场**：每个演示之间用根目录 `stop_all.sh` 清场（一键清理 Gazebo / 容器 / rviz2 / 残留进程）。

## Demo 1 — 控制闭环（推荐开场）

```bash
ros2 launch ylr1d_bringup bringup_control.launch.py
# 等 30-60s，确认 6 控制器全部 active：
ros2 control list_controllers        # 全部显示 active
ros2 topic echo /health/plant_sim --once   # 应显示 OK
```
预期：HMI 控制面板拖动任意关节滑杆 → 机器人对应关节在 rviz2 中运动；算法层面板可看到每组 PID 参数/状态实时刷新。
**加分演示**：经 `/ctrl/<组>/command` service `set_param` 调大某组 kp → 关节响应更"硬"（运行期调参即时生效，算法层面板只读展示参数 / 状态变化）。

## Demo 2 — 转译层（高级指令驱动）

```bash
ros2 launch ylr1d_bringup bringup_translate.launch.py
# 用 hmi_translate 面板或命令行发指令：
ros2 action send_goal /chassis_move ylr1d_translate/action/ChassisMove \
  "{mode: 0, direction: 0.5, speed: 1.0, duration: 5.0}"   # 平移
ros2 action send_goal /chassis_move ylr1d_translate/action/ChassisMove \
  "{mode: 1, speed: 1.0}"                                   # 原地旋转
ros2 action send_goal /gripper_move ylr1d_translate/action/GripperMove \
  "{part: 0, open: true}"                                   # 夹爪张开
```
预期：底盘先转向到位再移动；夹爪开合可见。

## Demo 3 — 导航（nav2 自主移动）

```bash
ros2 launch ylr1d_bringup bringup_plan_nav.launch.py world:=nav_test.world
# 等 nav2 激活（~40s+，可看 hmi_plan 面板节点状态），hmi 规划导航面板发目标：
#   输入目标 x/y/yaw（如 1.5 / 1.0 / 0）→ 发送
```
预期：rviz2 显示全局/局部代价地图与路径，机器人转向并移动到目标；hmi 记录指令与 goal 状态（succeeded）。

## Demo 4 — 机械臂规划（MoveIt2 + 躯干瞄准）

```bash
ros2 launch ylr1d_bringup bringup_plan_moveit.launch.py
# hmi_moveit 面板：
#   1) 左臂目标：part=1 填末端位姿（Link_Base 系）→ 发送 → 手臂规划并运动到位
#   2) 夹爪：勾选夹爪开/合 → 独立开合
#   3) 躯干瞄准：part=0 填目标点（相机前方 0.5m 默认值即可）→ 发送 → 躯干转动让相机对准目标
```
预期：move_group 规划（避障），waypoint 逐段执行；目标状态 ACCEPTED → EXECUTING → SUCCEEDED；取消按钮可中途取消。

## Demo 5 — 质量保障（一键回归）

```bash
src/ylr1d_test/scripts/run_tests.sh            # Tier0/1 静态 8 项，约 1 分钟
src/ylr1d_test/scripts/run_tests.sh --all      # 全量 14 项（含 Gazebo Tier2 / 故障注入 / moveit_e2e）
```
预期：全 PASS；`test_results/latest/` 生成汇总与日志。可单跑故障注入 `--tests fault` 展示鲁棒性机制（断流急停 / 健康死亡检测 / 容器 respawn）。