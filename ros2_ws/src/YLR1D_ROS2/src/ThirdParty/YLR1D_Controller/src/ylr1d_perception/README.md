# ylr1d_perception — 感知层

## 一、简介

ylr1d_perception 是仿真层（Gazebo）之上唯一的传感器数据入口，以 ROS2 包形式承载"接收 → 估计 → 分发"三段：接收层恒等转发 27 路传感器并清洗关节状态，估计层出关节速度 / 加速度（TD）并承载高级感知节点（当前以轮式里程计为例），分发层统一派发对外 `/perception/*`——设计上以 `message_filters` 同步多路信息后发送（当前无多路汇聚、未实例化），实际承担发送前数据核查与恒等转发。

- **接收层**（`receive/`）：5 类接收节点（`image_receiver` / `camera_info_receiver` / `point_cloud_receiver` / `laser_scan_receiver` / `imu_receiver`，统一模板 `SensorReceiverNode<MsgT>`）恒等转发 27 路传感器到内部 `/perception_self/sensors/*` 并修正 `header.frame_id`；`joint_state_receiver` 做等长校验 + NaN→0 清洗；`health_aggregator` 聚合健康片段；
- **估计层与高级感知**（`advanced/`）：`joint_state_estimator` 用跟踪微分器（TD）估计机械臂组速度 / 加速度（底座组透传）；`advanced/` 承载高级感知节点，当前实例为轮式里程计（超定最小二乘解车体 (Vx, Vy, ω)）；
- **分发层**（`dispatch/`）：对外统一派发载体——设计上经 `message_filters`（LatestTime）同步收集多路信息后发送（当前各节点单路订阅、多路汇聚未实例化，见 §六）；当前承担**发送前数据核查**（`control_feedback_guard`：维度 / 数值 / 范围 / 新鲜度）与恒等转发（`sensor_dispatch`：传感器、关节全量、5 组分话题、里程计出口）。

感知层当前未实现 SLAM / 视觉 / 多传感器融合（定位例外，见 `localization.launch.py`）——属高级感知扩展方向（见 §六 / §八）；接收层当前保持恒等转发（不滤波降噪，语义无歧义）；多源时间同步基于 `message_filters`（message_filters 同步框架，见 §六）；本层不产生任何命令；对外 `/perception/*` 仅本层发布。

## 二、功能定位

- **架构位置**：仿真层 `ylr1d_plant`（Gazebo）之上、控制层 / 转译层 / HMI 之下；控制层反馈源 `/perception/joint_state` 由本层发布，须随仿真层同起（bringup 0s 并入）。
- **职责**：
  - 接收层：5 类接收节点恒等转发 27 路传感器到内部 `/perception_self/sensors/*`（转发时修正 `header.frame_id`）；`joint_state_receiver` 对 `/joint_states` 做等长校验 + NaN→0 清洗 + 断流告警，输出 `/perception_self/sensors/joint_states`；
  - `joint_state_estimator`：用跟踪微分器（TD）估计机械臂组（torso / left_arm / right_arm）速度 / 加速度，底座组透传，输出 `/perception_self/joint_state`；
  - 高级感知（当前实例：轮式里程计）：`advanced/` 承载关节估计之外的高级感知节点——当前以 `wheel_odometry`（超定最小二乘解车体 (Vx, Vy, ω)）为例，输出内部 `/perception_self/odometry`；`health_aggregator` 聚合各接收节点健康片段，发布 `/perception/health`；
  - 分发层（同步信息派发 + 发送前核查）：设计上以 `message_filters` 同步多路信息后统一发送（当前无多路汇聚、未实例化，见 §六 多源同步框架）；当前承担发送前数据核查（`control_feedback_guard` 发布 `/perception/joint_state`）与恒等转发（`sensor_dispatch`：传感器、关节全量、5 组分话题、里程计出口）。

## 三、包结构

```
ylr1d_perception/
├── msg/                              # JointGroupEstimate.msg / JointStateEstimate.msg
├── include/ylr1d_perception/
│   ├── config/sensor_topics.hpp      # 27 路传感器规格表 + 内部 / 对外话题前缀（字符串单一来源 ylr1d_description）
│   ├── receive/                      # sensor_receiver.hpp（SensorReceiverNode<MsgT> 统一接收模板）
│   │                                 # joint_state_receiver.hpp（关节清洗）/ health_aggregator.hpp（健康聚合）
│   ├── estimator/                    # tracking_differentiator.hpp（二阶非线性 TD）
│   └── dispatch/                     # dispatch_node.hpp（DispatchNodeBase + SyncUnit 骨架、数据核查、同步/限频工具）
│                                     # sensor_dispatch.hpp / control_feedback_guard.hpp
├── src/                              # receive/（5 类接收节点 + health_aggregator + joint_state_receiver）
│                                     # advanced/（joint_state_estimator / wheel_odometry）
│                                     # dispatch/（control_feedback_guard / sensor_dispatch / dispatch_sync_smoke）
├── launch/                           # perception.launch.py（一次启动全部 12 个节点）
│                                     # localization.launch.py（定位：map_server + amcl + ekf_filter_node）
├── config/                           # amcl.yaml / ekf.yaml
├── CMakeLists.txt
└── package.xml
```

构建产物：2 个自建 msg（rosidl 生成）；12 个可执行（5 接收节点 + `health_aggregator` + `joint_state_receiver` + `joint_state_estimator` + `wheel_odometry` + `control_feedback_guard` + `sensor_dispatch` + `dispatch_sync_smoke`）。

## 四、接口

### 输入

| 接口 | 类型 | 来源 | 说明 |
|------|------|------|------|
| `/joint_states` | `sensor_msgs/JointState` | 仿真层 | ros2_control `joint_state_broadcaster` 原始输出（prismatic 关节初始为 NaN） |
| Gazebo 原始传感器话题 ×27 | Image / CameraInfo / PointCloud2 / LaserScan / Imu | 仿真层 | 5 类接收节点订阅（3 相机 × 7 流 + 雷达 + 4 超声 + IMU） |
| `/perception_self/sensors/joint_states` | `sensor_msgs/JointState` | 内部：`joint_state_receiver` → estimator / 分发层 | 清洗后全量关节（NaN→0） |
| `/perception_self/joint_state` | `JointStateEstimate` | 内部：`joint_state_estimator` → guard | 5 组位置 / 速度 / 加速度 |
| `/perception_self/odometry` | `nav_msgs/Odometry` | 内部：`wheel_odometry`（高级感知当前实例）→ `sensor_dispatch` | 轮式里程计（twist 字段，frame = `Link_Base`） |

### 输出

| 接口 | 类型 | 去向 | 说明 |
|------|------|------|------|
| `/perception/joint_state` | `JointStateEstimate` | 控制层（反馈源）/ HMI | 对外：数据核查后输出；控制层经模型预测器封装回发 `/ctrl/<组>/feedback` |
| `/perception/sensors/<原话题>` | 同原始类型 | HMI | 对外：27 路恒等转发 |
| `/perception/sensors/joint_states` | `sensor_msgs/JointState` | 转译层 / rsp / plant_sim | 对外：全量干净关节 |
| `/perception/hmi/joints/<组>` | `sensor_msgs/JointState` | HMI | 对外：5 组（steering / wheels / torso / left_arm / right_arm）纯原始关节（无 TD 估计、不钳制） |
| `/perception/odometry` | `nav_msgs/Odometry` | 定位 / HMI | 对外：里程计出口（内部直通） |
| `/perception/health` | `std_msgs/String` | HMI / 测试 | 对外：`OK` / `STALE:<标签>(<秒>),...` / `<节点名>(unavailable)`，500ms |

### 消息

`JointGroupEstimate`：`group_name`（steering / wheels / torso / left_arm / right_arm）+ `joint_names` + `position` / `velocity` / `acceleration`（float64[]）。`JointStateEstimate`：`stamp` + `groups`（固定 5 组，顺序与 `kJointGroups` 一致）。

## 五、配置

| 配置 | 位置 | 说明 |
|------|------|------|
| 27 路传感器规格表 | `include/ylr1d_perception/config/sensor_topics.hpp`（话题 / 帧率 / frame 单一来源 `ylr1d_description/config/sensor_topics.hpp`） | 加 / 删传感器只改 description 一处，接收与分发循环创建自动覆盖 |
| 传感器 frame 修正 | `sensor_receiver.hpp` 转发时按 `spec.frame` 改写 `header.frame_id` | gazebo_ros 插件 `frame_name` 在本机未生效（原始输出父链 `Link_Base`）；对应 TF 静态帧均存在 |
| 5 组关节定义 | include `ylr1d_description/config/joint_config.hpp`（`kJointGroups`） | 单一来源，不重复定义 |
| 内部 / 对外前缀 | `sensor_topics.hpp`（`/perception_self/sensors`、`/perception_self/joint_state`、`/perception_self/odometry`、`/perception/hmi/joints`、`/perception/odometry`） | 接收层与分发层共用，字符串单一来源 |
| 数据核查 | `dispatch/dispatch_node.hpp`（`finiteOrZero` / `jointPositionClamp` / `jointVelocityClamp` / `jointAccelClamp` / `isTdGroup`） | 位置钳物理限位；TD 组速度 / 加速度限幅，steering / wheels 透传不钳 |
| 定位配置 | `config/amcl.yaml`（nav2_amcl：`OmniMotionModel`、initial_pose (0,0)、`laser_min_range` 0.5、`transform_tolerance` 0.1、`update_min_a/d` 0.0）；`config/ekf.yaml`（robot_localization：odom0 = 轮式里程计 twist + imu0 = IMU vyaw，差分模式，输出 `/odom` + odom→Link_Base TF，`transform_time_offset` 0.1） | 规划层导航用 |
| QoS | 传感器转发 `depth=1`；健康 / 关节 / 估计 `depth=10` | 与对端匹配 |
| TD 参数 | `td.r1` / `td.r2`（默认 50.0 / 100.0） | 速度 / 加速度 TD 跟踪因子（运行期 `ros2 param set` 立即重配全部 TD） |
| 接收节点断流门限 | `stale_timeout`（默认 2.0s，构造函数编译期默认值） | 超时未收到某路 → 健康片段标记 STALE |

## 六、关键机制

### 接收层（转发与清洗）

**为什么**：27 路传感器类型、帧率各异，消费方（HMI / 分发层）需要统一的内部前缀与真实 TF 帧；把"订阅 → 槽位 → worker 转发"抽成统一模板后，新增同类别传感器只加实例。转发保持恒等：预处理不加滤波降噪，消费方拿到原始值、语义无歧义。清洗是控制反馈链路的前置保障：Gazebo prismatic 关节初始为 NaN，不处理会污染下游 TF 与算法。

**当前实现**：`SensorReceiverNode<MsgT>` 一节点一种消息类型，executor 订阅回调只写槽位，节点内 worker 线程 200Hz 扫描恒等转发（PassThrough），每 500ms 聚合断流状态发布健康片段；`joint_state_receiver` 在回调内同步做等长校验 + NaN→0（100Hz 全帧透传），清洗后数据成为仿真层 plant_sim / 转译层 / 分发层的数据源。

**可替换点**：预处理算法化（滤波 / 降频 / 裁剪）在转发处加处理即可，分发层与消费方无需改动。

### TD 估计

**为什么**：关节状态只有位置测量，速度 / 加速度需数值微分；直接差分会放大噪声，需要平滑的跟踪估计。

**当前实现**：韩京清二阶非线性 TD 级联（TD1 位置→速度，TD2 速度→加速度），首帧 reset 防瞬态、按实际 dt 推进；`td.r1` / `td.r2` 运行期可调。

**可替换点**：换估计方法（低通差分、卡尔曼等）只改 `joint_state_estimator` 内部，输出话题与消息不变。

### 高级感知（当前实例：轮式里程计）

**为什么**：接收层只做恒等转发（语义无歧义），关节级估计（TD）之外的理解 / 计算类节点统一放 `advanced/`——它们输出内部 `/perception_self/*`、对外经分发层，彼此独立、可按需增删，这就是高级感知的扩展位。当前实例轮式里程计：底盘为全向四轮，需从四个 steering 角与四个轮速解车体 (Vx, Vy, ω)；四轮方程超定，用最小二乘求解；纯平移时 Vy 方向不可观测、AtA 奇异，需正则化避免除零。

**当前实现**：单路订阅内部关节状态（steering 位置 + wheels 速度同一消息天然时间对齐），按超定最小二乘 `(AᵀA+εI)⁻¹Aᵀb` 解 (Vx, Vy, ω)，ridge ε=1e-6 防 AtA 奇异（纯平移时 Vy 不可观测 → 近零解）；轮半径 / 轮位单一来源 `chassis_kinematics.hpp`，输出 frame = `Link_Base`。

**可替换点**：新增高级感知节点（视觉里程计、激光定位、目标检测等）放 `src/advanced/`、输出内部话题，分发层加出口即可；wheel_odometry 的运动学模型本身也可换（差速、滑动补偿等）；若未来多路汇聚需用 `LatestTimeSync` 同步（框架已就位，当前未实例化）。

### 分发层（骨架 + 同步单元）

**为什么**：对外 `/perception/*` 仅由本层发布（`/perception/health` 例外，由 `health_aggregator` 直接发布）——内部 `/perception_self/*` 与对外前缀隔离，保证对外数据全部经分发层、单一出口，内部新增节点不破坏对外契约；分发层是**同步信息派发**的载体：设计上多源信息经 `message_filters`（LatestTime）同步收集后统一发送（当前各节点均为单路订阅、多路汇聚未实例化，见多源同步框架节），**当前实际承担发送前数据核查**（guard：维度 / 数值 / 范围 / 新鲜度）；多路汇聚与限频需求各异，按 `SyncUnit` 单元化、每单元独立线程，新增对外出口只 addUnit。

**当前实现**：`DispatchNodeBase` 为每个 `SyncUnit` 起独立线程（5ms 轮询 `spinOnce`）；`control_feedback_guard` 1 个单元做数据核查（维度 / 数值 / 范围 / 新鲜度 2s）；`sensor_dispatch` = 27 路传感器直通单元 + 1 个关节单元（全量 + 5 组分话题）+ 1 个里程计单元。

**可替换点**：新增对外出口 = 在 `sensor_dispatch`（或新分发节点）`addUnit`，骨架零改动；按控制器拆分 guard 单元同理。`LatestTimeSync` / `Throttler`（同步 / 限频）为框架级工具，按需实例化。

### 多源同步框架（message_filters）

**为什么**：感知层存在多路消息按时间戳汇聚的需求（多传感器融合、高级感知多输入），时间对齐是多源数据处理的公共基础——采用 `message_filters`（`LatestTime` 策略）作为统一同步框架。

**当前实现**：`dispatch_node.hpp` 内置 `LatestTimeSync`（`message_filters::Synchronizer` + `LatestTime` 策略）与 `Throttler` 工具；`dispatch_sync_smoke` 自测验证同步路径（两路同时间戳输入 → 同步回调命中）。当前各分发节点均为单路订阅（如 wheel_odometry：steering 与 wheels 同在一个 `JointState` 消息、天然时间对齐，无需双流同步），多路汇聚场景在 `SyncUnit` 内组合 `LatestTimeSync`。

**可替换点**：同步策略可换（`ApproximateTime` 等 message_filters 策略）；新增多源汇聚需求时在 `SyncUnit` 内实例化 `LatestTimeSync`，分发骨架零改动。
### 健康话题

**为什么**：接收节点众多且数据源依赖仿真层，需要统一的断流可视：每节点发布片段、聚合节点合并，片段缺失即标记 unavailable，供 HMI 监视与测试断言共用语义。

**当前实现**：接收节点 500ms 发布 `/perception_self/health/<节点名>` 片段（`OK` / `STALE:<标签>(<秒>),...`），`health_aggregator` 合并发布 `/perception/health`（片段缺失记 `<节点名>(unavailable)`）。

**可替换点**：健康语义与 HMI `health_parse.hpp`、测试断言同源，改动需同步四处（CLAUDE.md 陷阱 18）。

## 七、已知限制与注意事项

- 数据源依赖仿真层：无 Gazebo 时接收 / 清洗层无输入空转；bringup 0s 已并入，独立启动须先起仿真层（CLAUDE.md 陷阱 19）。
- 底座组（steering / wheels）加速度为 0：Gazebo 无该量，需要时再估。
- QoS 一致性：传感器话题 `depth=1`，与 Gazebo 发布 / HMI 订阅需匹配。
- 改 amcl / ekf yaml 后须重编本包（install 旧副本静默生效，CLAUDE.md 陷阱 16）。
- WSL 下 estimator 偶发启动发现失败：bringup 同批启动偶发收不到 receiver（guard 报 upstream stale → 控制层开环）；kill 重启 estimator 或重启 bringup 自愈（CLAUDE.md 陷阱 28）。

## 八、开发与扩展

本包为开发与扩展做的设计核心是：**前缀隔离 + 统一模板 + 分发骨架**，使"加传感器、加高级节点、加对外出口"都不触碰对外契约与既有节点。

### 稳定契约

- **内部 `/perception_self/*` 与对外 `/perception/*` 前缀隔离 + 自建 msg**：对外仅分发层发布（health 例外），对外数据全部经核查、单一出口——这是对外契约稳定的基础，内部新增节点 / 重构不影响消费方；`JointGroupEstimate` / `JointStateEstimate` 是 5 组位置 / 速度 / 加速度的层间数据格式，控制层 / HMI / 转译层依赖，改动影响面大；
- **接收层统一模板**（`SensorReceiverNode<MsgT>` 回调入槽 + worker 轮询）：一节点一种消息类型，新增同类别传感器只改 description 规格表，接收与分发循环创建自动覆盖；
- **分发层骨架** `DispatchNodeBase` + `SyncUnit`（每单元独立线程）：新增对外出口 = `addUnit`，骨架零改动；`LatestTimeSync` / `Throttler` / 核查工具（同步 / 限频 / 核查）为框架级能力，按需实例化、不绑定具体节点；
- **健康片段 + 聚合格式**：片段格式（`OK` / `STALE:<标签>(<秒>),...`）与聚合语义（缺失记 unavailable）是 HMI 与测试的共同契约，改语义须同步各发布端 / `ylr1d_hmi/common/health_parse.hpp` / `monitor_panel.cpp` / 测试断言。

### 扩展设计点

| 扩展目标 | 接入方式 | 触碰范围 |
|---------|---------|---------|
| 加高级感知节点（视觉里程计 / 激光定位 / 目标检测…） | `src/advanced/` 新节点 + launch | 高级感知扩展位的主要方向（当前实例为轮式里程计）：输出内部 `/perception_self/*`，对外出口经分发层 |
| 加传感器（既有 5 类 / 新类别） | 既有类别只改 description `sensor_topics.hpp` 规格表；新类别另加接收节点（仿 `SensorReceiverNode` 实例）+ launch + `SensorKind` 枚举 | 既有类别本层零改动；新类别分发层加对应转发单元 |
| 加对外出口 / 新分发单元 | `sensor_dispatch` 加 `SyncUnit`（或新分发节点） | 骨架零改动 |
| 改清洗 / 估计 / 高级感知实例逻辑 | `joint_state_receiver` / `joint_state_estimator` / `wheel_odometry`（当前实例） | 清洗是控制反馈链路前置保障，改后须回归；输出话题与消息不变 |

### 验证

- **Tier1 `perception` 测试**：`bash src/ylr1d_test/scripts/run_tests.sh --tests perception`——假数据注入：转发 / 清洗 / 里程计 3 场景 / 健康断言；实跑对比各转发话题输入输出频率（恒等性）；闭环验证经 bringup（感知层 0s 并入，作为控制层反馈源）。