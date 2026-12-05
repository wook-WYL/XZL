# YLR1D 架构设计详解

> **定位**：开发手册——系统总体架构、数据流与分层设计详解。读者：想理解"系统如何运转"的开发者。
> **入口关系**：根 [README.md](../README.md)（门面：简介 / 快速开始）→ 本手册；接口清单见 [api-reference.md](api-reference.md)，改代码前看 [development.md](development.md)。

## 一、总体架构与核心思路

项目采用**分层结构**：模型资产 → 仿真层 → 感知层 → 控制层（含算法层）→ 转译层 → 规划层 → 人机界面，外加一键启动编排与功能测试体系（11 个 ROS2 包）。

**核心思路**：控制分为**算法层**（`ylr1d_algorithm`，ROS2 接口包：控制算法 + `ControllerT` 单元模板 + 5 个**纯控制器**节点——只算加速度 u，不持有被控对象）与**控制层**（`ylr1d_control`，ROS2 数据中枢）。两层经 **topic/service 通信**解耦（`/ctrl/<组>/*` 六类接口：input / feedback / output / param / state / command）：算法层输出**加速度**，控制层转发给**仿真层组件**（`ylr1d_plant` plant_sim，100Hz 积分成位置）后落到 Gazebo；闭环反馈为控制层 **模型预测器**（独立纯算法类 `ModelPredictor`：预测-校正——100Hz 虚拟对象积分 + 感知层测量（p,v）独立互补校正 αp=0.2/αv=0.1，消除反馈延迟震荡）。

分组与限位以 `ylr1d_description` 的 `joint_config.hpp` 为单一来源，pid 与输出限幅为算法层头文件 `Params` 编译期常量；运行期调参仅走 `/ctrl/<组>/command` service。`ylr1d_translate` 位于上层与控制层之间，让上层以"高级指令"而非"关节坐标"的方式操控机器人。

## 二、系统架构总览

![系统架构图](images/Architecture.png)

```
   模型资产：ylr1d_description（xacro / meshes / config / world / rviz / C++ 配置头）
   编排聚合：ylr1d_bringup（四套一键启动）
   质量保障：ylr1d_test（14 项自动化测试）
   人机交互接口：ylr1d_hmi
```

## 三、数据流

**控制链路**（控制指令逐层下传）：

决策层 / 规划层 HMI → 规划层 / 转译层 HMI → 转译层 / 控制层 HMI → 控制层（<-> 算法层）→ 仿真层 → Gazebo。细化到话题：

- 决策层（HMI / 测试）经 action 下发高级指令（`/chassis_move` / `/arm_move` / `/gripper_move`，或规划层 `/navigate_to_pose`、`/plan/moveit/moveit_move`）；
- 转译层解算为 `/desired_joint_states` → 控制层采样保持 → 算法层计算加速度 u（`/ctrl/<组>/output`）→ 控制层转发 `/plant/<组>/cmd` → 仿真层 plant_sim（100Hz 积分）→ 5 组命令话题 → Gazebo。

**反馈回路**（传感器信息收集派发）：

Gazebo 原始传感器与关节状态 → 感知层 → 控制层 → 算法层闭环。细化到话题：

- `/joint_states` 与 27 路原始传感器 → 感知层：接收层恒等转发（内部 `/perception_self/sensors/*`）、`joint_state_receiver` 清洗（等长校验 + NaN→0）、`joint_state_estimator` TD 估计、分发层数据核查后统一发布对外 `/perception/*`；
- `/perception/joint_state` → 控制层模型预测器（预测-校正：虚拟对象积分 + 测量互补校正）封装 → `/ctrl/<组>/feedback` → 算法层闭环；
- 同时对外分发 27 路传感器供 HMI 展示（`/perception/sensors/*`）。

## 四、包一览

| 包 | 功能用途 | 与其他包的关系 |
|----|---------|----------------|
| `ylr1d_description` | 模型资产单一来源：xacro / meshes / 模型 config / rviz / world + C++ 配置头（`joint_config.hpp` 分组/限位、`sensor_topics.hpp` 传感器话题、`chassis_kinematics.hpp` 底座运动学） | 供 `ylr1d_plant` 与各展示 launch 取资产；配置头被算法层/控制层/仿真层/感知层编译期 include 引用 |
| `ylr1d_plant` | 仿真层（中控）：Gazebo + ros2_control + **仿真组件**（plant_sim 把控制层加速度积分成位置/速度，composition 容器共享进程） | 承接 `ylr1d_control` 的加速度命令（`/plant/<组>/cmd`），发布 5 组命令话题 + 30 关节反馈 |
| `ylr1d_algorithm` | 算法层：ROS2 **接口包**，纯 C++ 算法核心（统一 Controller 接口 + `ControllerT` 单元模板，P=1 前馈 → 逐关节 PID，D 项用反馈速度做 `-kd·v` 阻尼，Eigen 向量化）+ 5 个**纯控制器**节点（组合控制器，只算加速度 u，**独立可执行与 composition 组件双轨**）+ 自建接口 msg/srv | 与控制层经 `/ctrl/<组>/*` topic 通信；被 `ylr1d_control` 内嵌（composition 捆绑）+ include description 配置头 |
| `ylr1d_control` | 控制层：采样保持器 + 通信节点，接收期望值与算法层加速度，采样保持后转发组输入/反馈/输出，**不直接下发 Gazebo 控制器命令**，不做控制算法计算 | 接收 `ylr1d_hmi` / `ylr1d_translate` 的期望值；与 `ylr1d_algorithm` 经 `/ctrl/<组>/*` 通信；加速度转发给 `ylr1d_plant`；从感知层 `/perception/joint_state` 提取测量经 **模型预测器**封装回发反馈；聚合 command service 路由调参 |
| `ylr1d_translate` | 转译层：把上层高级指令（action）解算为关节期望值 | 接收上层 / `ylr1d_hmi` 的 action；解算结果发给 `ylr1d_control` |
| `ylr1d_hmi` | 人机界面：Qt5 七面板（控制 / 转译 / 传感器 / 算法层 / 规划导航 / 规划机械臂 / 监视） | 订阅 `ylr1d_plant` 反馈；控制层链路发期望值给 `ylr1d_control`，转译层链路发 action 给 `ylr1d_translate`，规划层链路发 `NavigateToPose` 给 nav2 |
| `ylr1d_perception` | 感知层：接收层 5 类接收节点恒等转发 27 路传感器（内部 `/perception_self/sensors/*`）+ `health_aggregator` 健康聚合 + `joint_state_receiver` 关节清洗（等长校验 + NaN→0）+ `joint_state_estimator` TD 估计 + `wheel_odometry`（高级感知当前实例）+ 分发层（`control_feedback_guard` 数据核查出 `/perception/joint_state`；`sensor_dispatch` 出全量关节 / 27 路传感器 / 5 组分话题 / 里程计对外出口） | 订阅 Gazebo 原始传感器话题与 `/joint_states`；对外 `/perception/*` 仅分发层发布（`/perception/joint_state` 为控制层反馈源）；HMI 感知层版订阅其输出 |
| `ylr1d_plan_nav` | 规划层 nav2 导航底座（`src/ylr1d_plan/` 双包目录）：nav2 栈 + **cmd_vel_bridge**（nav2 连续 cmd_vel → 转译层 `ChassisMove` 分段）+ 规划 rviz2 配置 | 决策层发 `NavigateToPose` → nav2 规划/控制 → bridge 分段 → `ylr1d_translate`；依赖感知层定位（`/odom`+amcl）与转译层，见 [ylr1d_plan_nav README](../src/ylr1d_plan/ylr1d_plan_nav/README.md) |
| `ylr1d_plan_moveit` | 规划层 MoveIt2 机械臂规划（`src/ylr1d_plan/` 双包目录）：move_group（IK + 避障规划）+ **moveit_goal_server**（对外 action `/plan/moveit/moveit_move`，先臂后爪组合编排）+ **moveit_bridge**（内部原子 topic + 结构化 result → 服务 API 规划 → 转译层 action） | 决策层发 `/plan/moveit/moveit_move` action（part + 位姿/瞄准点 + gripper_mode，统一 Link_Base 系）→ 组合编排 → MoveIt 规划 → bridge 离散 waypoint → `ylr1d_translate`；躯干瞄准（part=0）由 `torso_aim.hpp` 解算器直出关节角，见 [ylr1d_plan_moveit README](../src/ylr1d_plan/ylr1d_plan_moveit/README.md) |
| `ylr1d_bringup` | 一键启动：聚合各包 launch（无节点） | 聚合除 `ylr1d_description` 外的各包 launch，提供四套一键启动链路（`bringup_control` / `bringup_translate` / `bringup_plan_nav` / `bringup_plan_moveit`） |
| `ylr1d_test` | 功能测试包：统一入口跑各层冒烟测试（Tier0 env / Tier1 冒烟 / Tier2 集成），结果落盘 `test_results/` | 独立运行、独立 launch，不并入 bringup，见 [ylr1d_test README](../src/ylr1d_test/README.md) |

## 五、分层详解

### 5.1 ylr1d_description — 模型资产与全局配置单一来源

- **模型**：`urdf/ylr1d.xacro`（30 个 ros2_control 可动关节 + 15 个 Gazebo 传感器）+ `config/*.yaml`（links/colors/limits/calibration/dynamics/scale/sensors）+ 36 个 STL mesh + world/map/rviz 资源；
- **全局参数单一来源**（C++ 头文件，跨包编译期 include）：`joint_config.hpp`（分组 / 工作限位）、`sensor_topics.hpp`（27 路传感器规格与帧率）、`chassis_kinematics.hpp`（底座运动学）——改一处、全局生效；
- 提供模型展示 launch（xacro_display / urdf_display / sensor_vis）与 nav 测试地图。

### 5.2 ylr1d_plant — 仿真层（Gazebo 中控）

- `gzserver`（无头）+ ros2_control：**6 个控制器**（joint_state_broadcaster + 5 组 forward command controller：转向 position / 轮 velocity / 躯干 position / 左右臂 position）；
- **plant_sim 仿真组件**（composition 容器内）：订阅控制层加速度 `/plant/<组>/cmd`，100Hz 积分成位置/速度，限位 / 分组取自 `joint_config.hpp` 单一来源；初始化源为感知层清洗后的关节状态；
- 双方案：position（运动学仿真）与 effort（力矩动力学仿真）；
- **E_STOP 急停**：加速度断流 >500ms → 位置组保持、轮速归零，并经 `/health/plant_sim` 上报；
- 启动工程化：spawn 重试循环、spawner 90s 超时、启动前/退出时进程清理、`ROS_LOCALHOST_ONLY` 注入（WSL 下规避 Fast DDS 慢发现）。

### 5.3 ylr1d_algorithm — 算法层（ROS2 接口包 + 纯 C++ 控制器库）

- **统一控制器接口** `Controller`：`compute(input, feedback, dt)` + 带反馈速度的 `compute_with_velocity` + 参数 / 状态管理（`set_param` / `get_param` / `set_state` / …）；
- **单元模板** `ControllerT<LawT>`：换算法 = 换模板实参（现有 `PidLaw`：标量 kp/ki/kd/output_limit，Eigen 向量化）；
- **组合控制器** `CompositeController`：把单元按"控制器.参数"路由组合（`whole` P=1 前馈 → 逐关节 PID，D 项用反馈速度 `-kd·v` 阻尼）；
- **5 个纯控制器节点**（steering/wheels/torso/left_arm/right_arm）：只算加速度 u、不持有被控对象；**独立可执行与 composition 组件双轨**；
- **运行期调参仅走 service**（`/ctrl/<组>/command`），无 `ros2 param set` 通道——参数即代码、改动可追溯；
- 自建接口包（10 msg + 1 srv）随包导出。

### 5.4 ylr1d_control — 控制层（数据中枢 + 模型预测器反馈封装）

- **采样保持 + 转发**：接收 `/desired_joint_states` 与算法层输出，按组转发 `/ctrl/<组>/*` 六接口与 `/plant/<组>/cmd`，不做控制算法计算；
- **模型预测器**（`ModelPredictor`）：100Hz 虚拟对象积分 + 感知层测量（p,v）**独立互补校正**（αp=0.2 / αv=0.1），封装回发 `/ctrl/<组>/feedback`——消除反馈延迟震荡，反馈平滑且贴真实被控对象；
- **鲁棒性四层保护**：输出新鲜度门限（500ms）/ 断流停止转发 / 下游订阅检测 / loop_hz 校验；
- 聚合 command service（`/control/<节点名>/command`）并行路由调参（总超时 2s）；健康话题 `/health/{chassis_control,arm_control}` 500ms 上报。

### 5.5 ylr1d_translate — 转译层（上层动作 → 关节期望）

- 三个 action server：`/chassis_move`（底盘：平移 / 旋转 / 停车，先转向后移动两阶段）、`/arm_move`（躯干 / 左臂 / 右臂关节位置）、`/gripper_move`（夹爪开合）；
- 解算结果发布 `/desired_joint_states`（按关节名，控制层采样保持）；反馈源为感知层清洗话题；
- **转向硬超时（30s）/ 数据流断流检测（2s）** 防 action 挂死；goal 非法输入（part/mode 越界）直接 REJECT；
- 双轨运行：跨包 composition（默认）与独立节点（调试）。

### 5.6 ylr1d_perception — 感知层（接收 / 清洗 / 估计 / 分发）

- **接收层**：5 类接收节点（image / camera_info / point_cloud / laser_scan / imu）统一模板恒等转发 **27 路传感器**到内部 `/perception_self/sensors/*`（含 frame 修正）+ `joint_state_receiver` 关节清洗（等长校验 + **NaN→0**）+ `health_aggregator` 健康聚合；
- **高级感知**（当前实例：轮式里程计）：`joint_state_estimator` 用**跟踪微分器（TD）**估机械臂组速度/加速度（`td.r1/td.r2` 运行期可调）；`wheel_odometry` 用超定最小二乘 + ridge 正则化解车体 Vx/Vy/ω（高级感知扩展位，新增感知节点放 `advanced/`，见 perception README §八）；
- **分发层**（同步信息派发 + 发送前核查）：`DispatchNodeBase` + `SyncUnit`（每单元独立线程）；多源信息设计上经 `message_filters`（LatestTime）同步后发送（当前无多路汇聚、未实例化）；`control_feedback_guard` 做**数据核查**（维度/数值/范围/新鲜度）出 `/perception/joint_state`（控制层反馈源）；`sensor_dispatch` 出全量关节 / 27 路传感器 / 5 组分话题 / 里程计对外出口；
- 定位：`localization.launch.py`（map_server + amcl + EKF，参数已按 WSL 实跑调优）；
- 内部 `/perception_self/*` 与对外 `/perception/*` 前缀隔离（对外仅分发层发布，health 例外）。

### 5.7 ylr1d_plan — 规划层（nav2 导航 + MoveIt2 机械臂）

**ylr1d_plan_nav（导航底座）**：
- nav2 栈（planner / controller / bt / behavior + lifecycle）+ `cmd_vel_bridge`：把 nav2 连续 `/cmd_vel` 离散为转译层 `ChassisMove` 分段 action；
- **command_converter 纯 C++ 状态机模块**（与 ROS 解耦，`--logic-test` 18 条断言）：三态分段（平移/旋转/暂停）+ 防抢占风暴去重 + 断流 request_stop + goal 看门狗；
- 参数已按 WSL 实跑调优（bt timeout 20s、costmap 双层命名空间、amcl/EKF 定位参数）。

**ylr1d_plan_moveit（机械臂规划）**：
- move_group（IK + 避障规划，config 由 `gen_moveit_config.py` 脚本从 xacro 生成）+ `moveit_bridge`（**服务 API + 全异步回调链**，规划 → StepDiscretizer 等距离散 → 逐 waypoint 下发转译层执行）+ `moveit_goal_server`（对外主入口）；
- 对外 **action `/plan/moveit/moveit_move`**（part + 位姿/关节目标 + gripper_mode），组合编排**先臂后爪**，夹爪失败整单 ABORT，取消走内部控制通道；
- **躯干视觉瞄准**（part=0）：`torso_aim.hpp` 纯 C++ 解算器（多起点 LM），求相机光轴穿过目标点的 4 关节解；
- 位姿目标统一 **Link_Base 系**；start_state 取感知层清洗话题；执行走转译层，不绕开控制闭环。

### 5.8 ylr1d_hmi — 人机界面（Qt5 + rviz2 插件）

- **Qt5 七面板**（8 可执行）：控制（滑杆下发关节期望 + 5Hz 合并发送）、转译（底盘/臂/夹爪 action 客户端 + 方向可视化）、传感器（27 路 + 感知层模式）、算法层（5 组参数/状态只读监视）、规划导航（NavigateToPose + 指令记录）、规划机械臂（moveit_move action 客户端 + 目标状态 + 取消）、监视（层注册表 + 动态节点探查 + 健康/日志/传感器/关节页）；
- **rviz2 三面板插件**：Monitor（系统健康）、NavStatus（nav2/定位/桥节点状态）、MoveitStatus——订阅与 display 重叠话题用独立 context（规避 typesupport 冲突）；
- 定位：**rviz2 管系统稳定性，HMI 管控制过程**。

### 5.9 ylr1d_bringup — 一键启动编排

- **四套链路**：`bringup_control`（控制闭环）/ `bringup_translate`（转译链路）/ `bringup_plan_nav`（导航）/ `bringup_plan_moveit`（机械臂）；
- **固定时延分层**（0s 仿真层 + 感知层 → 30s 控制/转译 → 40s nav2/moveit → 50s 规划 HMI），适配 WSL 慢启动；
- **单实例互斥锁**（`/tmp/ylr1d_bringup.lock`，OnShutdown 释放）防并行实例抢 Gazebo 端口；`ROS_LOCALHOST_ONLY` / `YLR1D_DISABLE_CAMERAS` 环境注入；参数改名隔离（plant_rviz / loc_rviz / rviz）。

### 5.10 ylr1d_test — 功能测试体系

- 统一入口 `run_tests.sh` → 14 项测试，结果落盘 `test_results/`：
  - **Tier0**：env（环境 / install 完整性 / 跨层配置一致性）；
  - **Tier1**（无 Gazebo）：desc / algorithm（单测）/ control / perception（假数据冒烟）/ plan（nav2 静态 + 状态机）/ moveit（静态）/ hmi（offscreen 存活）/ **fault（故障注入 5 用例）** / **moveit_e2e（mock 端到端 7 用例）**；
  - **Tier2**（真实 Gazebo）：plant / translate / full_flow（全链路分层诊断）/ sensor；
- 独立 launch、进程组隔离、前后清理、失败诊断给出解决方案建议。

## 六、相关文档

- [api-reference.md](api-reference.md)：全局接口速查表
- [development.md](development.md)：开发方式（改代码前先看）
- [demo-guide.md](demo-guide.md)：5 个演示脚本与预期效果
- [CLAUDE.md](../CLAUDE.md)：开发备忘、常见陷阱与工程约定（鲁棒性编号注册表、WSL 陷阱等）
- 各包 README：功能细节与扩展指南（索引见 [根 README 文档导航](../README.md#七文档导航)）