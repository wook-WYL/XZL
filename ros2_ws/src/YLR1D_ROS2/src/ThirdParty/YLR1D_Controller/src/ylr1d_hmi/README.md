# ylr1d_hmi — 人机界面（Qt5 七面板）

## 一、简介

ylr1d_hmi 是最顶层的人机界面，以 ROS2 包形式承载基于 Qt5 的调试界面：七个面板覆盖控制 / 转译 / 传感器 / 算法层 / 规划导航 / 规划机械臂 / 监视，另提供 3 个 rviz2 面板插件（监视 + 导航状态 + 机械臂状态）。

- **Qt5 七面板**（`src/main_*.cpp` 8 个可执行）：控制 / 转译 / 传感器 / 算法层 / 规划导航 / 规划机械臂 / 监视，覆盖从底层关节到规划层的观测与指令下发；
- **rviz2 面板插件**（`plugin_description.xml` 声明 3 个 class）：`MonitorRvizPanel`（监视）/ `NavStatusPanel`（导航状态）/ `MoveitStatusPanel`（机械臂状态）；
- **公共组件与静态配置**（`common/` + `config/`）：action 发送模板（`action_sender.hpp`）、健康解析（`health_parse.hpp`）、30 关节与传感器话题单一来源（`joint_defs.hpp` / `sensor_topics.hpp`）。

HMI 只做观测与指令下发，不参与控制闭环——运动由控制层 / 转译层执行。

## 二、功能定位

- **架构位置**：最顶层，面向控制层 / 转译层 / 算法层 / 感知层与规划层接口，只做观测与指令下发。
- **职责**：
  - 控制面板：观测 `/joint_states`，滑杆下发 `/desired_joint_states`（5Hz 合并发送）；
  - 转译面板：3 个 action 客户端（`/chassis_move` / `/arm_move` / `/gripper_move`）+ 底盘方向可视化；
  - 传感器面板（感知层版 `ylr1d_hmi_sensor` / 直连版 `ylr1d_hmi_sensor_direct`）：只读观测 27 路传感器与关节分组；
  - 算法层面板：只读监视 5 组 `/ctrl/<组>/{input,feedback,output,param,state}`（25 话题）存活 / 频率 / 维度，展示最近一帧；
  - 规划导航面板：`NavigateToPose` 客户端 + 目标 / 位姿 / 指令记录 + 运动可视化；
  - 规划机械臂面板：`/plan/moveit/moveit_move` action 客户端 + 取消；
  - 监视与 rviz2 状态插件：`ylr1d_hmi_monitor` 独立窗口 + `MonitorRvizPanel` / `NavStatusPanel` / `MoveitStatusPanel` 三个 rviz2 面板插件（层注册表 + 节点动态探查 + 状态展示）。

## 三、包结构

```
ylr1d_hmi/
├── include/ylr1d_hmi/
│   ├── panels/     # 面板 UI 类：hmi_window / translate_panel / sensor_panel / algorithm_panel
│   │               #   (+ algorithm_group_tab 模板) / monitor_panel / monitor_rviz_panel /
│   │               #   plan_panel / moveit_panel / nav_status_panel / moveit_status_panel /
│   │               #   nav_status_widget / moveit_status_widget / chassis_direction_widget
│   ├── monitor/    # layer_registry.hpp（层注册表）/ node_inspector.hpp（动态探查）
│   ├── config/     # joint_defs.hpp（30 关节单一来源）/ sensor_topics.hpp（传感器话题视图）
│   └── common/     # action_sender.hpp / health_parse.hpp / sim_control.hpp / topic_status.hpp
├── src/            # main_*.cpp 入口（8 个可执行）+ panels/ 实现 + common/sim_control.cpp
├── launch/         # hmi_control / hmi_translate / hmi_sensor / hmi_algorithm / hmi_plan / hmi_moveit
├── plugin_description.xml  # rviz2 插件声明（MonitorRvizPanel / NavStatusPanel / MoveitStatusPanel）
├── CMakeLists.txt
└── package.xml
```

构建产物：8 个可执行（`ylr1d_hmi_control` / `ylr1d_hmi_translate` / `ylr1d_hmi_sensor` / `ylr1d_hmi_sensor_direct` / `ylr1d_hmi_algorithm` / `ylr1d_hmi_plan` / `ylr1d_hmi_moveit` / `ylr1d_hmi_monitor`）+ 1 个插件库 `ylr1d_hmi_monitor_panel`（共 9 个 target）。

## 四、接口

### 输入（订阅与客户端接收）

| 接口 | 类型 | 来源 | 说明 |
|------|------|------|------|
| `/joint_states` | `sensor_msgs/JointState` | 仿真层 | 控制面板：关节反馈；监视面板：频率统计 |
| `/perception/sensors/*`、`/perception/hmi/joints/<组>` | 各传感器消息 | 感知层 | 传感器面板（感知层版）：只读观测 27 路传感器与关节分组；直连版订阅 Gazebo 原始话题 |
| `/ctrl/<组>/{input,feedback,output,param,state}` ×5 组 | `Float64MultiArray` / `JointGroupEstimate` / `*Params` / `*State` | 算法层 | 算法层面板：存活 / 频率 / 维度校验 + 最近一帧展示 |
| `/amcl_pose`、`/cmd_vel` | `PoseWithCovarianceStamped` / `Twist` | 感知层定位 / 规划层（nav2） | 规划导航面板：位姿 + 底盘指令可视化 |
| `/rosout`、`/clock`、各传感器话题 | `rcl_interfaces/Log` / `rosgraph_msgs/Clock` / 各传感器消息 | 系统 / 感知层 / 仿真层 | 监视面板：日志、时间与传感器频率统计 |
| `/health/{chassis_control,arm_control,plant_sim}`、`/perception/health` | `std_msgs/String` | 控制层 / 仿真层 / 感知层 | 监视面板：层健康 |
| `/chassis_move`、`/arm_move`、`/gripper_move`（action client） | `ylr1d_translate` 三 action | 转译层 | 转译面板：发送目标并接收 goal 状态 / 结果 |
| `/navigate_to_pose`（action client） | `nav2_msgs/NavigateToPose` | 规划层（nav2） | 规划导航面板：导航目标 + 取消 + goal 状态 + 指令记录 |
| `/plan/moveit/moveit_move`（action client） | `ylr1d_plan_moveit/MoveItMove` | 规划层（moveit） | 规划机械臂面板：组合目标（part + 位姿 / 瞄准 + gripper_mode + 仅夹爪）+ 取消 + 执行状态 |

### 输出（发布与请求）

| 接口 | 类型 | 去向 | 说明 |
|------|------|------|------|
| `/desired_joint_states` | `sensor_msgs/JointState` | 控制层（采样保持） | 控制面板：用户期望（转向 position / 轮子 velocity / 其余 position）；GUI 触发 + 定时合并发送（默认 5Hz，Rate 可调，Auto 总开关，Send Now 手动） |
| ListControllers / gzserver `Empty`（`/pause_physics` 等）/ `~/set_parameters`（service client） | `controller_manager_msgs/ListControllers` / `std_srvs/Empty` / `rcl_interfaces/SetParameters` | 仿真层 / 目标节点 | 监视面板：控制器状态 / 仿真控制 / 参数修改 |

## 五、配置

- 静态配置单一来源：`include/ylr1d_hmi/config/joint_defs.hpp`（30 关节原子 + 控制 4 标签页 / 转译 3 部位 / 监视 5 组视图）；`config/sensor_topics.hpp`（相机 3 台 × RGB / 深度 / 红外 + camera_info、点云 3、雷达 1、超声 4、IMU 1；话题字符串引用 `ylr1d_description` 单一来源）。改限位 / 话题只改这两处。
- 夹爪展示口径 ±0.015 m，比仿真层 `joint_config.hpp` 限位 ±0.014 略宽松；越界目标由仿真层硬钳制（转译层语义取 ±0.014）。
- 无独立参数 yaml，运行参数均为头文件常量。
- 监视面板预加载：`ylr1d_description/rviz/display.rviz` 的 Panels 段配置 YLR1D Monitor 面板。

## 六、关键机制

### 单线程模型

**为什么**：面板回调与 GUI 同线程免锁——ROS 回调运行在 GUI 线程（QTimer 周期调 `spin_some`，20ms），回调只缓存最新消息，无锁无竞态；这是"观测型 HMI"低负载下的最简单正确模型。

**当前实现**：各面板 ROS 回调运行在 GUI 线程（QTimer 周期调 `spin_some`，20ms），回调只缓存最新消息，无需加锁。

**可替换点**：重负载下可拆独立 spin 线程 + 信号槽，代价是引入锁 / 队列。

### 控制面板（hmi_control）

**为什么**：拖动滑杆产生连续期望，逐帧直发会淹没控制链路；合并发送把 GUI 交互频率与发布频率解耦。

**当前实现**：四标签页（Chassis / Torso / Left Arm / Right Arm，标签英文防 WSL 中文乱码）；拖动仅置脏，由发送定时器合并发送（默认 5Hz，工具栏 Rate 1/2/5/10/20Hz、Auto、Send Now）；状态栏显示 `/joint_states` 的 pub / msg / age / 频率（末帧超 2s 状态灯转红）。

**可替换点**：发送策略（合并 vs 直发）与刷新频率可调。

### 转译面板（hmi_translate）

**为什么**：三组 action 的发送 / 状态 / 结果处理逻辑高度相似，抽成公共模板后新增 action 客户端只实例化。

**当前实现**：Chassis / Arm / Gripper 三卡片，action 发送公共逻辑在 `common/action_sender.hpp`（`waitForActionServer` / `makeGoalOptions` 模板）；底部三 server 连接指示（1s 刷新）+ 事件日志；`ChassisDirectionWidget` 可视化底盘指令（平移箭头 / 旋转弧 / 停车方块）。

**可替换点**：`action_sender.hpp` 模板可复用于新增 action 客户端。

### 监视面板（monitor）

**为什么**：分层监视需要"静态结构 + 动态探查"分离——分层 / 核心节点 / 健康话题 / 重启目标是相对固定的注册表，节点详情是运行期动态的；分离后核心节点增删只改注册表。

**当前实现**：层标签页结构（Overview / Log / Plant / Control / Algorithm / Perception / Translate / HMI / Sensors / Joints）；Overview 只展示控制层 + 仿真层健康（感知层健康在 Perception 页与异常汇总）；`monitor/layer_registry.hpp` 是唯一"半写死"结构（分层 + 核心节点 + 健康话题 + 重启目标），`monitor/node_inspector.hpp` 做动态探查（graph API + rate 采样 + 参数 / 服务 / action 详情）；Restart Layer 用 `pkill -f`（字符类防自匹配）杀容器进程，由容器 respawn 自动拉起（仅对带 respawn 的层：plant / control / algorithm / translate）。

**可替换点**：核心节点增删只改 `layer_registry.hpp`；详情页逻辑在 `node_inspector.hpp`。

### rviz2 面板

**为什么**：rviz Panel 里创建的 rclcpp::Node 若用全局 context，且订阅话题与 rviz 的 display 重叠，rcl 报 typesupport 冲突导致面板加载失败；独立 context 隔离后订阅互不影响。

**当前实现**：`MonitorRvizPanel` 订阅话题（`/health`、`/perception/health` 等）与 rviz display 不重叠，用全局 context；`NavStatusPanel` / `MoveitStatusPanel` 订阅与 display 重叠（`/amcl_pose`、`/odom`、`/cmd_vel`、`/plan/moveit/*`），用独立 context（`NodeOptions.context`）。

**可替换点**：新增面板订阅话题前须确认与 rviz display 是否重叠，重叠必须独立 context。

### 健康解析

**为什么**：控制层 / 仿真层 / 感知层三套发布端健康串格式统一但语义各异，需要统一解析语义供监视面板与测试断言共用，避免各端各自解析产生歧义。

**当前实现**：`common/health_parse.hpp` 统一解析三套发布端健康串（`parseHealthState` / `healthStateDetail`），监视面板与测试断言共用语义。

**可替换点**：改健康状态语义须同步发布端 / 本解析器 / 测试断言。

## 七、已知限制与注意事项

- 勿混用控制 / 转译两套 HMI：同时使用会竞争同一批关节；完整链路走 `bringup_control` / `bringup_translate` 之一。
- 单线程卡顿：GUI 与 ROS spin 同线程，重负载下可能卡顿。
- WSL 软渲染：三台相机不能全量渲染，只渲染选中相机（其余缓存）。
- 监视面板需仿真运行才显示有效状态。
- 节点名冲突：`MonitorRvizPanel` 与独立窗口共用节点名 `ylr1d_hmi_monitor`，同组并行运行会重名。
- 单独启动须与 bringup 同 DDS 组（各 launch 已注入 `ROS_LOCALHOST_ONLY=1`，CLAUDE.md 陷阱 22.5）。

## 八、开发与扩展

本包为开发与扩展做的设计核心是：**面板同构 + 配置单一来源 + 公共组件抽取**，使"改面板、加面板、加 rviz 插件"都尽量落在局部文件。

### 稳定契约

- **Qt5 七面板结构 + 单线程模型**：各面板同构（GUI 线程 QTimer 调 `spin_some` + 缓存最新消息），新增面板按骨架复制，无需引入锁 / 队列；
- **静态配置单一来源**（`config/joint_defs.hpp` / `config/sensor_topics.hpp`）：30 关节原子 + 控制 / 监视 / 转译三组视图、传感器话题视图（话题字符串引用 `ylr1d_description` 单一来源）——改限位 / 话题只改这两处，是"静态配置不动代码"的稳定契约；
- **健康解析**（`common/health_parse.hpp`）：三套发布端健康串的统一解析语义，与各发布端、测试断言同源，改语义须同步各发布端 / 本解析器 / `monitor_panel.cpp` / 测试断言；
- **层注册表**（`monitor/layer_registry.hpp`）：分层 + 核心节点 + 健康话题 + 重启目标的"半写死"结构，节点动态探查独立在 `node_inspector.hpp`；
- **action 公共模板**（`common/action_sender.hpp`）：`waitForActionServer` / `makeGoalOptions` 模板，新增 action 客户端只实例化。

### 扩展设计点

| 扩展目标 | 接入方式 | 触碰范围 |
|---------|---------|---------|
| 改面板显示 / 监视项 | 对应 panel 实现 + `monitor_panel.cpp` | 核心节点增删改 `layer_registry.hpp`；详情逻辑在 `node_inspector.hpp` |
| 加新面板 | 新 widget + `hmi_*.launch.py` | 需同步 bringup 聚合与 `ylr1d_test` 存活测试 |
| 改关节定义 / 传感器清单 | 只改 `joint_defs.hpp` / `sensor_topics.hpp` | 静态配置单一来源，代码零改动 |
| 新增 rviz 面板 | 新 Panel 类 + `plugin_description.xml` 追加 class | 订阅与 display 重叠须独立 context |

### 验证

- **Tier1 `hmi` 测试**：`bash src/ylr1d_test/scripts/run_tests.sh --tests hmi`——offscreen 存活 5s（`QT_QPA_PLATFORM=offscreen`）；
- **闭环验证**：HMI 随 bringup 分层启动；监视面板需仿真运行时看有效状态。