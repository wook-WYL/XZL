# ylr1d_plan_nav — 规划层 nav2 导航底座

## 一、简介

ylr1d_plan_nav 是规划层（`src/ylr1d_plan/`）的导航包，以 ROS2 包形式承载「决策层（NavigateToPose）→ nav2 → 底盘」导航链路：提供 nav2 最小导航栈（planner / controller / bt / behavior + lifecycle_manager），并由 `cmd_vel_bridge` 把 nav2 的连续 `cmd_vel` 分段为转译层 `ChassisMove` action goal 下发执行。

- **nav2 栈**（`launch/nav.launch.py` + `config/nav2_params.yaml`）：六节点导航栈，参数集中于单文件（见 §五）；
- **指令转换模块**（`command_converter.hpp`）：纯 C++ 无 ROS——抽象接口 + 三态分段状态机，`--logic-test` 18 条断言自测；
- **桥接节点**（`cmd_vel_bridge`）：ROS 通信骨架，订阅 `/cmd_vel`、发 `/chassis_move` action，转换决策全部委托 converter；
- **规划视角 rviz2**（`nav_display.rviz`，随 `ylr1d_description` 安装）：纯观测配置。

本包只覆盖"底盘怎么走"：定位（map_server / amcl / EKF）在感知层 `localization.launch.py`，机械臂规划在 `ylr1d_plan_moveit`。推荐经 `ros2 launch ylr1d_bringup bringup_plan_nav.launch.py world:=nav_test.world` 一键启动（rviz 默认开，`rviz:=false` 关）；仅起 nav2 栈用 `ros2 launch ylr1d_plan_nav nav.launch.py`；转换器自测 `ros2 run ylr1d_plan_nav cmd_vel_bridge --logic-test`。

## 二、功能定位

- **架构位置**：仿真层（`ylr1d_plant`）+ 感知层（含 localization）+ 转译层之上；nav2 栈与 `cmd_vel_bridge` 由本包提供，决策层（HMI / 测试）经 `/navigate_to_pose` 下发目标。
- **职责**：
  - 提供 nav2 最小栈（planner / controller / bt / behavior + lifecycle_manager），参数集中在 `config/nav2_params.yaml`；
  - `cmd_vel_bridge` 把 nav2 连续 `cmd_vel` 分段为转译层 `ChassisMove` goal（先转向后移动），带防抢占去重；
  - 提供规划视角 rviz2 配置（`nav_display.rviz`，纯观测）；
  - 边界：定位（map_server / amcl / EKF）在感知层 `localization.launch.py`，机械臂规划在 `ylr1d_plan_moveit`。

## 三、包结构

```
ylr1d_plan_nav/
├── include/ylr1d_plan_nav/
│   ├── cmd_vel_bridge.hpp        # bridge 节点：订阅 cmd_vel → 发 chassis_move goal
│   └── command_converter.hpp     # 指令转换模块（纯 C++ 无 ROS）：抽象接口 + 三态分段实现
├── src/
│   ├── cmd_vel_bridge.cpp        # ROS 通信骨架 + --logic-test 自测入口
│   └── command_converter.cpp     # 转换器实现与自测断言
├── config/nav2_params.yaml       # nav2 全部参数（costmap / NavFn / DWB / bt / behavior）
├── launch/nav.launch.py          # nav2 六节点 + 可选 rviz2
├── CMakeLists.txt
└── package.xml
```

构建产物：`cmd_vel_bridge` 可执行（含转换器自测模式 `--logic-test`）。

## 四、接口

### 输入

| 接口 | 类型 | 来源 | 说明 |
|------|------|------|------|
| `/navigate_to_pose` | `nav2_msgs/NavigateToPose`（action server） | 决策层（HMI / 测试） | 导航目标入口（map 系位姿） |
| `/cmd_vel` | `geometry_msgs/Twist` | nav2 controller_server | 连续速度（车体系 vx/vy/wz），喂给转换器分段 |

### 输出

| 接口 | 类型 | 去向 | 说明 |
|------|------|------|------|
| `/chassis_move` | `ylr1d_translate/ChassisMove`（action client） | 转译层 | 分段后的离散底盘指令（mode 0=平移 1=旋转 2=停车；duration=0 持续执行） |
| `/global_costmap/costmap`、`/local_costmap/costmap`、`/plan`、`/local_plan` | `nav_msgs/OccupancyGrid`、`nav_msgs/Path` | rviz2（`nav_display.rviz`） | nav2 规划结果监视（nav2 发布，本包 rviz 配置消费） |
| `/amcl_pose`、`/particle_cloud`、`/odom` | `geometry_msgs/PoseWithCovarianceStamped`、`geometry_msgs/PoseArray`、`nav_msgs/Odometry` | rviz2 | 感知层定位 / 里程计监视（感知层发布，本包 rviz 配置消费） |
| `/perception/sensors/radar/scan` | `sensor_msgs/LaserScan` | rviz2 | 雷达扫描监视（感知层发布，本包 rviz 配置消费） |

## 五、配置

nav2 参数集中在 `config/nav2_params.yaml`：

| 项 | 值 / 说明 |
|----|-----------|
| costmap | 双层命名空间 `global_costmap.global_costmap.ros__parameters`（nav2 Humble 要求，单层被静默忽略）；`robot_base_frame=Link_Base`；`transform_tolerance=1.0`；local 必须 `rolling_window: true`（固定窗口在 EKF 漂移后机器人出界） |
| planner_server | NavFn（`nav2_navfn_planner/NavfnPlanner`） |
| controller_server | DWB 全向（`dwb_core::DWBLocalPlanner`，vx/vy/wz 上限 0.5/0.5/1.0）+ `goal_checker`（SimpleGoalChecker，xy 容差 0.25）+ `progress_checker` |
| bt_navigator | `plugin_lib_names` 为官方 nav2_bringup 全表（本机 Humble deb 全部存在）；`default_server_timeout: 20000`（默认 20ms 在 WSL 重负载下 BT action 等 goal ACK 必超时）；`bt_loop_duration: 100`（10Hz tick） |
| behavior_server | spin / back_up / wait 三个 recovery 行为 |
| 预留 | `smoother_server` / `velocity_smoother` / `collision_monitor` 段已写，未被任何 launch 启用 |

## 六、关键机制

### cmd_vel_bridge 分段（连续速度 → 离散 action）

**为什么这样设计**：转译层 `ChassisMove` 是离散 action goal（先转向后移动），而 nav2 controller 输出的是连续 `cmd_vel`（随规划 / 避障持续变化）。若把每帧速度都作为新 goal 下发，会不断触发转译层"新 goal 抢占旧 goal"——正在执行的转向被 abort，机器人永远到不了位（日志特征：`chassis_move superseded by new goal` 高频刷屏）。因此必须把连续速度流分段为离散 goal 序列。

**当前实现**：`cmd_vel_bridge` 订阅 `/cmd_vel` → 喂给转换器 → 发 `/chassis_move` action（同时只活跃一个 goal）。角速度取反（转译层 ROTATE 正 speed=顺时针，bridge 边界取反对齐 ROS 约定）；发送层速度放大（平移 ×5、旋转 ×2.5，nav2 DWB 规划输出速度偏小）。goal 生命周期含在途看门狗（2s 未收到响应清标志重发）、断流检测（>1s 无新 cmd_vel 自动 `request_stop()`）。

**可替换点**：bridge 只做通信，转换决策全部在 converter；接入导航结束信号时在 bridge 增加自动 `request_stop()` 触发即可。

### 指令转换模块（command_converter）

**为什么这样设计**：分段决策（何时转、何时走、何时停）是纯逻辑，与 ROS 通信无关。把它抽成独立模块，转换逻辑可脱离 ROS 图自测（`--logic-test` 18 条断言），改复杂转换不触碰 bridge 通信骨架。

**当前实现**：`CommandConverter` 抽象接口 + `SegmentedMotionConverter` 分段状态机（纯 C++，无 ROS 依赖）。映射：
- `cmd_vel≈0` → TRANSLATE + speed=0（**暂停**：保持姿态、转向角不复位、goal 不结束，可随时恢复）；
- `(0,0,ω)` → ROTATE（speed=ω）；`(vx,vy,0)` → TRANSLATE（dir=atan2(vy,vx)）；
- STOP 仅由 `request_stop()` 显式触发（转向复位 + goal 结束），`decide()` 不对零指令自动产生。

防抢占去重（转译层"新 goal 抢占旧 goal"，重复发同目标会打断转向）：在途 goal 不叠加；同目标永不重发；ROTATE 反号或速度变化 >0.2 重发；TRANSLATE 方向变化 >0.5 或暂停后同向重启重发；mode 切换滞回 20 tick（约 1s）。

**可替换点**：改复杂转换逻辑（边转边平移分解、多段路径、自定义分段）只实现 `CommandConverter` 接口替换 `SegmentedMotionConverter`，并在 bridge 构造函数 `make_unique<XxxConverter>()` 一处更换，ROS 通信零改动。

### nav2 参数结构

**为什么这样设计**：nav2 Humble 的参数解析有几处静默失败点——costmap 须双层命名空间（单层 `global_costmap: ros__parameters:` 被静默忽略，`robot_base_frame` 回落 `base_link` → TF 报 `Invalid frame ID`、插件回落默认三个）；`default_server_timeout` 默认 20ms（WSL 重负载下 BT action 等 goal ACK 必超时，导航必失败）。参数写错时症状隐蔽且难定位，故集中到单文件并被 Tier1 静态测试逐项断言。

**当前实现**：`config/nav2_params.yaml` 双层 costmap 命名空间；`robot_base_frame=Link_Base`；`default_server_timeout: 20000`；local costmap `rolling_window: true`（固定窗口在 EKF 漂移后机器人出界）；`plugin_lib_names` 为官方 nav2_bringup 全表。

**可替换点**：调 nav2 参数改 `config/nav2_params.yaml` 后重编 `ylr1d_plan_nav`（install 旧版静默生效），先 `--tests plan` 静态校验回归。

## 七、已知限制与注意事项

1. 端到端到位存在偏差（实测约 0.4m）：EKF 静止漂移（轮子打滑残余）→ nav2 基于 odom 判定到位；amcl（map 系）定位正确但 goal 判定在 odom。
2. bringup 偶发启动时序：感知层 estimator / amcl 偶发发现失败（guard stale 或 map TF 缺失）→ 控制开环 / 导航等 TF；重启 bringup 通常自愈。
3. nav 场景禁用相机渲染（`YLR1D_DISABLE_CAMERAS=1`）：gzserver CPU 显著下降；感知层 image/pointcloud 无数据（health 报警），导航核心链路不受影响。
4. 导航结束 / 上层停止后 bridge 不自动 `request_stop()`（nav2 goal result 未接线）；依赖 nav2 controller 输出 0 速度 → 转换器暂停来停；cmd_vel 断流 >1s 会自动 STOP。
5. 本包运行依赖 nav2 栈（planner/controller/bt/behavior/lifecycle）、rviz2 与 `ylr1d_description`（`nav_display.rviz`）；package.xml 未声明这些 exec_depend，安装场景需自行保证。

## 八、开发与扩展

本包扩展性的设计核心是：**转换决策与 ROS 通信解耦 + 参数单文件收敛**，使"改分段逻辑、调导航参数、加监视显示"都只触碰局部。

### 稳定契约（扩展的基础）

- **`CommandConverter` 抽象接口**：`update / decide / note_sent / request_stop` 方法集是转换层与通信层的契约——bridge 只调用接口、不感知分段细节，新增转换策略只要实现同一接口，通信骨架、转译层 action 语义、测试断言都不动。这个契约是稳定的，因为"连续速度 → 离散 goal"的边界由转译层 action 语义决定，不随分段策略变化；
- **`cmd_vel_bridge` 通信骨架**：订阅 `/cmd_vel`、维护 goal 生命周期（在途标志 / 看门狗 / 断流 STOP）是 ROS 侧唯一职责，与转换决策隔离；扩展基于它新增触发源（如导航结束信号接自动 `request_stop()`）即可；
- **nav2 参数结构**：双层 costmap、`robot_base_frame=Link_Base`、`default_server_timeout`、`rolling_window` 等是 nav2 Humble 的硬性要求，被 Tier1 静态测试锁定；扩展基于它调整规划策略（换 planner / DWB 参数）而不破坏结构；
- **`nav.launch.py` 六节点装配**：nav2 栈的固定组合（planner / controller / bt / behavior / lifecycle_manager + 可选 rviz），launch 入口与节点集合稳定，扩展在节点参数层面进行；
- **rviz 布局直接改 YAML**：`nav_display.rviz` 随包安装，显示项（含 Map 禁用断言）由 plan 测试校验；面板不能 GUI 保存（会残留旧面板名），改动必须直接改 YAML。

### 扩展方向

本包基于 **nav2 开放架构**搭建：planner / controller / recovery / bt 均为 nav2 插件化、参数化组件，扩展主要沿 nav2 生态进行，多数通过配置启用、不触碰本包代码：

| 扩展方向 | 依托机制 | 说明 |
|---------|---------|------|
| 换全局规划器（NavFn → Smac Planner / Theta* 等） | nav2 planner 插件 + `nav2_params.yaml` | nav2 生态算法，改配置启用，`--tests plan` 回归 |
| 换局部规划器（DWB → TEB / MPPI / Regulated Pure Pursuit） | nav2 controller 插件 + 参数 | 同上 |
| 自定义恢复行为 / 行为树 | nav2 bt_navigator 插件 + 自定义 BT XML | 当前 spin / back_up / wait 之外的恢复策略 |
| 启用规划平滑 / 速度限制 / 碰撞监控 | nav2 `smoother_server` / `velocity_smoother` / `collision_monitor` | `nav2_params.yaml` 已预留三段、当前未启用，可直接启用 |
| 改分段转换策略（边转边平移分解 / 多段路径） | 本包 `CommandConverter` 接口（模块化设计） | 实现接口替换 converter，bridge 构造一处更换，`--logic-test` 回归 |
| 扩展导航监视 | `nav_display.rviz` + `ylr1d_hmi` NavStatusPanel | rviz 布局直接改 YAML（面板不能 GUI 保存） |

### 验证

本包的验证由 `ylr1d_test` 包承担：

- **Tier1 `plan` 测试**：`bash src/ylr1d_test/scripts/run_tests.sh --tests plan`——nav2_params 结构（双层 costmap / robot_base_frame / transform_tolerance / rolling_window / goal_checker）/ bt 插件库存在性 / default_server_timeout / launch 六节点 / rviz 显示项（Map 禁用、无按钮面板、无 RobotModel）+ `cmd_vel_bridge --logic-test` 18 条断言（零 DDS，秒级）；
- **闭环验证**：经 `bringup_plan_nav` 实跑（rviz / hmi 下发目标），感知层 / 转译层 / 控制层链路全接。