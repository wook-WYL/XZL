# ylr1d_decision — 决策层（任务编排）

## 一、简介

ylr1d_decision 是位于规划层之上的**决策层**，以 ROS2 包形式承载「任务编排」：把任务（去哪 / 抓什么 / 顺序）拆成规划层 action 序列并驱动执行。内部为**三层三节点**（顶层接口 / 中层决策 / 下层对接），层间经 ROS2 接口通信，launch 用 composition 封装进同一容器；任务用 **BehaviorTree.CPP v3**（`behaviortree_cpp_v3`，已随 nav2 安装）表达为 BT XML。

- **顶层 `mission_server`**：`/decision/mission`（Mission action，对外任务入口），转发中层 `/decision/run`；
- **中层 `decision`**：**通用 BT 引擎**（一个节点处理任何任务，任务 = bt_xml/*.xml）；叶子节点读 TF 融合当前位姿 + 增量 → 绝对目标，经 `/decision/plan/*` 调下层；发布 `/decision/status` + `/decision/health`；
- **下层 `plan_client`**：包装规划层两个 action client（`/navigate_to_pose`、`/plan/moveit/moveit_move`），把中层的绝对目标准确发下去、收 result、传播取消。

**三个演示任务**（核心演示 nav2 / moveit 两个规划包 + 躯干瞄准）：
1. **底座相对移动**（`base_move`）：TF 读 `map→Link_Base` 当前位姿 + `(dx,dy,dθ)` → `NavigateToPose` 绝对 map 位姿；
2. **机械臂末端相对移动**（`arm_move`）：TF 读 `Link_Base→Link_LeftArm7/RightArm7` 当前末端位姿 + 平移增量 + Δrpy 四元数合成 → `moveit_move` 绝对 Link_Base 位姿；
3. **躯干瞄准**（`torso_aim`）：直接输入瞄准点 `(x,y,z)`（map 系）→ TF 转 Link_Base 系 → `moveit_move` part=0（plan 层 `torso_aim` 解算器求 4 关节角，相机光轴过瞄准点）。

本层**只调规划层两个 action、只读感知层状态**，不碰转译层 3 action、不下控制层；关节空间解算与轨迹规划留给规划层（moveit）。设计文档见根目录 [decision-layer-design.md](../../decision-layer-design.md)。

## 二、包结构

```
ylr1d_decision/
├── action/  Mission.action / RunTask.action / PlanNavigate.action / PlanMoveIt.action
├── bt_xml/  base_move.xml / arm_move.xml / torso_aim.xml  # 任务树（参数走 blackboard）
├── include/ylr1d_decision/
│   ├── top/     mission_server.hpp                  # 顶层节点
│   ├── middle/  decision_node.hpp                   # 中层节点（通用 BT 引擎）
│   │            bt_nodes.hpp                        #   BT 叶子：NavigateToPoseNode / MoveItMoveNode
│   │            tf_helper.hpp                       #   TF 读当前位姿 / 末端位姿
│   └── bottom/  plan_client.hpp                     # 下层节点（包装规划层两 action）
├── src/                                             # 实现 + main + components（双轨）
├── launch/decision.launch.py                        # composition 容器（3 组件）
├── CMakeLists.txt                                   # rosidl（4 action）+ 3 组件库 + 3 可执行
└── package.xml
```

构建产物：`mission_server` / `decision` / `plan_client` 三个可执行（调试）+ 三个 composition 组件。

## 三、接口

### 3.1 对外（顶层 → HMI / 测试）

| 接口 | 类型 | 说明 |
|------|------|------|
| `/decision/mission` | `Mission`（action） | `task`（BT XML 名）+ `args`（float64[]，底座 `[dx,dy,dθ]` / 臂 `[part,dx,dy,dz,droll,dpitch,dyaw]` / 躯干 `[aim_x,aim_y,aim_z]` map 系瞄准点）；feedback=`phase`/`progress`；result=`outcome`（0 成功 1 失败 2 取消 3 超时）+`message` |
| `/decision/status` | `std_msgs/String` | 任务事件（已接受 / 执行中 / 结果，事件驱动） |
| `/decision/health` | `std_msgs/String`（500ms） | `OK` / `BUSY` / `NO_PLAN_CLIENT` |

### 3.2 层间（内部，composition 内通信）

| 接口 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `/decision/run` | 顶层 → 中层 | `RunTask`（action） | `task`+`args`；取消 = halt BT + 传播取消 |
| `/decision/plan/navigate` | 中层 → 下层 | `PlanNavigate`（action） | 绝对 map 系 `PoseStamped` |
| `/decision/plan/moveit` | 中层 → 下层 | `PlanMoveIt`（action） | `part`+绝对 Link_Base `PoseStamped`+`gripper_mode` |

### 3.3 向下（下层 → 规划层，仅两个 action）

| 接口 | 类型 |
|------|------|
| `/navigate_to_pose` | `nav2_msgs/NavigateToPose`（action client） |
| `/plan/moveit/moveit_move` | `ylr1d_plan_moveit/MoveItMove`（action client） |

### 3.4 状态输入（只读）

TF（`map→Link_Base`、`Link_Base→末端`）、`/perception/sensors/joint_states`、`/perception/health` + `/health/*`（供健康门控）。

## 四、启动

```bash
# 独立起决策层（composition 一容器 3 节点；需规划层/转译层/物理层已起）
ros2 launch ylr1d_decision decision.launch.py

# 完整演示栈（物理+感知+定位+转译+nav2+moveit+决策层+HMI+单一rviz）
ros2 launch ylr1d_bringup bringup_decision.launch.py [world:=nav_test.world] [hmi:=true] [rviz:=true]
```

## 五、鲁棒性（M 系列）

| 编号 | 机制 |
|------|------|
| M1 | 任务超时：导航 300s / 机械臂 90s（BT 叶子 + plan_client 看门狗） |
| M2 | 失败回退：BT 树可加 RetryUntilSuccessful / ReactiveFallback（当前两任务为纯 Sequence） |
| M3 | 取消传播：Mission cancel → RunTask cancel → BT halt → 取消在途 plan 层 action |
| M4 | 健康门控：/decision/health 上报 `NO_PLAN_CLIENT` / `BUSY` / `OK` |
| M5 | 状态 / 健康上报：/decision/status（事件）+ /decision/health（周期） |

## 六、HMI 与 rviz

- **HMI `hmi_decision`**（管控制）：任务下拉框（底座/机械臂/躯干瞄准）+ 动态参数表单（躯干 = 瞄准点 x/y/z，map 系）→ `/decision/mission`；显示任务状态/phase/进度/健康 + 指令下发记录。
- **rviz `DecisionStatusPanel`**（管稳定性）：`mission_server`/`decision`/`plan_client` 在线 + `/decision/status`/`/decision/health` 新鲜度；配 `decision_display.rviz`（description 层资产：nav 视图 + RobotModel + Decision/Nav/Moveit 三状态面板）。

## 七、已知限制

1. **rviz2 软渲染 SIGSEGV 两条根因已定位并修复（2026-08-22）**：① Map 类显示（静态地图与 Global/Local Costmap，均 `rviz_default_plugins/Map`）带真实数据时 llvmpipe GLSL 着色器链接失败 → 崩溃，`decision_display.rviz` 已全部禁用（无数据时不触发，验证须带真实数据）；② `-d` 配置 `Tools: ~` 时 `ToolManager::load` 清空工具 → handleChar 空指针（gdb + 反汇编证实），已换成工具列表（`Visualization Manager: Tools:` 下，顶层 `ToolManager:` 段安装版不读取）。详见根目录 [决策层现状总结.md](../../决策层现状总结.md)。
2. WSL 高负载下偶发 amcl 被 lifecycle 杀（`amcl IS DOWN`，陷阱 28.12 同类）——重启 bringup 自愈。
3. 底座导航依赖 SDK"先转向后移动"分段语义，重负载下 0.3m 目标约 28s（导航超时已放宽 300s 兜底）。

## 八、验证

- **Tier1 `decision_e2e`（mock 规划层，`--tests decision_e2e`）**：底座/机械臂相对移动（TF 融合 + 增量 → 绝对目标、Δrpy 四元数合成）+ 取消传播，全 PASS；
- **Tier2 `decision`（真实 Gazebo，`--tests decision`，默认跳过）**：bringup_decision 全流程，底座（nav2 导航）+ 机械臂（moveit 执行）端到端，实跑 8/8 PASS；
- **`hmi`（offscreen 冒烟）**：`ylr1d_hmi_decision` 面板 5s 未崩 PASS。