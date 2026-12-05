# ylr1d_algorithm — 算法层（ROS2 接口包：控制算法核心 + 纯控制器节点）

## 一、简介

ylr1d_algorithm 是控制链路的**算法层**，以 ROS2 包形式承载控制律：核心控制算法封装为**零 rclcpp 依赖的纯 C++ 库**（可独立单测），外加 5 个 **ROS2 纯控制器节点**（订阅期望与反馈、计算加速度、发布输出），并自建 10 个 msg + 1 个 srv 接口供层间通信。

- **核心库**（`interface/` + `controller/`，零 rclcpp）：统一 `Controller` 接口、单元模板 `ControllerT<LawT>`、PID 控制律 `PidLaw`——「换算法 = 新增一个 Law 换模板实参」；
- **节点**（`src/nodes/` + `src/components/`）：5 个纯控制器 `steering_sim` / `wheels_sim` / `torso_sim` / `left_arm_sim` / `right_arm_sim`，固定线程框架「输入(期望/反馈/反馈速度) → 组合控制器 → 输出加速度 u」，独立可执行与 composition 组件双轨运行、节点名一致；
- **接口**（`msg/` `srv/`）：经 `/ctrl/<组>/*` 六接口与控制层解耦（见 §四）。

算法层只负责"该输出多少加速度"，被控对象积分在仿真层 `ylr1d_plant`（plant_sim），对外不直接暴露（一律经控制层）。

## 二、功能定位

- **架构位置**：控制层（`ylr1d_control`）与仿真层（`ylr1d_plant`）之间，经 `/ctrl/<组>/*` topic/service 与控制层解耦。
- **职责**：
  - 提供统一控制器接口与单元模板（`Controller` / `ControllerT<LawT>` / `PidLaw`），使新增控制算法不改节点框架与控制层；
  - 运行 5 个纯控制器节点，按组（steering / wheels / torso / left_arm / right_arm）基于期望与反馈计算加速度 u 并发布；
  - 提供运行期调参 service `/ctrl/<组>/command`（`get_param` / `set_param` / `get_state` / `set_state` / `reset_state` / `initialize`），`set_param` 即时生效。

## 三、包结构

```
ylr1d_algorithm/
├── include/ylr1d_algorithm/
│   ├── interface/controller.hpp            # Controller 统一接口
│   ├── controller/
│   │   ├── controller_impl.hpp             # ControllerT<LawT> 单元模板
│   │   ├── composite_controller.hpp        # CompositeController（路由表 / 广播分发）
│   │   └── control_law/pid.hpp             # PidLaw（Params + compute）
│   ├── {steering,wheel,torso,left_arm,right_arm}_node.hpp  # 组合控制器 + 节点声明
│   ├── sim_node_base.hpp                   # ROS 绑定壳（独立节点与组件共用）
│   └── utils/                              # dimension / estimate / param_key / pid_msg
├── msg/  srv/                              # 10 msg + 1 srv（rosidl 接口）
├── src/
│   ├── nodes/{组}_node.cpp                 # 节点实现 + main（独立可执行）
│   ├── components/{组}_node_component.cpp  # 组件注册（composition）
│   ├── controller/{组}_controller.cpp      # 组合控制器实现
│   └── sim_node_base.cpp
├── launch/
│   ├── sim_controller.launch.py            # composition 版（默认）
│   └── sim_controller_separate.launch.py   # 独立节点版（调试）
└── test/algorithm_unit_test.cpp            # 零 ROS 单测（由 ylr1d_test 调度）
```

构建产物：`libylr1d_algorithm_core.so`（核心库，导出 target `ylr1d_algorithm::ylr1d_algorithm_core`；构建期 include `<WS_ROOT>/ThirdParty/Eigen`，Eigen 3.4 vendor 不导出）；5 个独立可执行 `{组}_sim_node` + 5 个组件库 `lib{组}_sim_component.so`（按组分库——`{组}_node.cpp` 各含一个 `main`，合库会符号冲突）；`algorithm_unit_test`（零 ROS 单测）。

## 四、接口

### 输入

| 接口 | 类型 | 来源 | 说明 |
|------|------|------|------|
| `/ctrl/<组>/input` | `std_msgs/Float64MultiArray` | 控制层 | 组期望（位置组=期望位置、速度组=期望速度） |
| `/ctrl/<组>/feedback` | `ylr1d_perception/JointGroupEstimate` | 控制层 | 模型预测器状态（100Hz 积分 + 感知层测量 (p,v) 互补校正），来自控制层封装 |
| `/ctrl/<组>/command` | `ylr1d_algorithm/ControllerCommand`（srv 请求） | 控制层 / 测试 | 调参指令：`get_param` / `set_param` / `get_state` / `set_state` / `reset_state` / `initialize` |

### 输出

| 接口 | 类型 | 去向 | 说明 |
|------|------|------|------|
| `/ctrl/<组>/output` | `std_msgs/Float64MultiArray` | 控制层 | 加速度 u 数组（组关节数 4 / 4 / 4 / 9 / 9） |
| `/ctrl/<组>/param` | `{Steering,Wheel,Torso,Arm}Params` | 展示（HMI） | 参数只读展示（10Hz） |
| `/ctrl/<组>/state` | `{Steering,Wheel,Torso,Arm}State` | 展示（HMI） | PID 状态只读展示（10Hz：integral / prev_error） |
| `/ctrl/<组>/command` | `ControllerCommand`（srv 响应） | 调用方 | 调参结果（`success` + `values`/错误消息） |

### 组清单（组定义见 `ylr1d_description` 的 `joint_config.hpp` `kJointGroups`）

| 组 | 控制类型 | 关节数 | 节点 | 组合控制器 |
|----|---------|--------|------|-----------|
| `steering` | 位置 | 4 | `SteeringSimNode` | `SteeringController` |
| `wheels` | 速度 | 4 | `WheelSimNode` | `WheelController` |
| `torso` | 位置 | 4 | `TorsoSimNode` | `TorsoController` |
| `left_arm` | 位置 | 9 | `LeftArmSimNode` | `LeftArmController`（夹爪 j=7/8） |
| `right_arm` | 位置 | 9 | `RightArmSimNode` | `RightArmController`（夹爪 j=7/8） |

## 五、配置

| 文件 | 内容 | 说明 |
|------|------|------|
| `include/ylr1d_algorithm/{组}_node.hpp` | 默认参数常量（kp / ki / kd / output_limit） | 控制参数单一来源（编译期常量），改后重编重启；运行期经 service 覆盖 |
| `ylr1d_description/include/ylr1d_description/config/joint_config.hpp` | 分组 `kJointGroups` + 限位 `jointLimitFor` | 分组 / 限位单一来源，本包 include 引用 |
| `launch/sim_controller.launch.py` | composition 版（`arm_sim_container` / `chassis_sim_container`，`component_container_mt` 共享 executor，容器 respawn `respawn_delay=2.0`，控制层 `loop_hz=100`） | 默认启动方式 |
| `launch/sim_controller_separate.launch.py` | 独立节点版（5 个 `Node`，节点名与 composition 版一致） | 调试用 |

## 六、关键机制

### 统一接口 + 单元模板（扩展性设计的核心）

**为什么这样设计**：控制算法（PID、MPC、自适应…）千差万别，但"基于输入算输出、可调参、可读状态"的接口是共同的。把接口抽象出来，新增算法就不动节点框架与控制层。

**当前实现**：`Controller` 定义统一方法集（`compute` / `compute_with_velocity` / `set_param` / `get_param` / `set_state` / `get_state` / `reset_state` / `initialize` / `dim`）；`ControllerT<LawT>` 把任意满足约定（`Params` + `configure` + 统一方法集）的 Law 适配为 `Controller`；`{组}_node.hpp`（组合控制器 + 节点）是 ROS2 适配层，只做订阅 / 发布 / service / 定时器。

**可替换点**：新增算法 = 在 `controller/control_law/` 新增 Law + 把节点的 `ControllerT<PidLaw>` 换成 `ControllerT<NewLaw>`；改组合控制结构 = 改 `{组}_node.hpp` 的单元装配与 `compute`。

### 组合控制器与参数路由

**为什么 key 是 `controller.<子控制器标识>.<参数>`**：组合控制器内部由多个**子控制器**组成（各自有参数），service 调参按子控制器标识路由——key 形态由**当前组合结构**决定，不是固定协议。

**当前实现**：`CompositeController` 基类收敛路由表与广播分发，`key::split` 剥离 `controller.` 前缀后按子控制器标识委托；5 组节点的组合控制器当前含三类子控制器：`whole`（位置组 P=1 前馈）、`joints`（逐关节 PID：`joints_list` 广播 / `joints_<j>` 单关节覆盖）、`gripper`（臂夹爪 j=7/8）；裸 key `controller.output_limit` 为组合控制器自身参数。

**可替换点**：组合结构改变（换前馈律、加解耦项）→ 子控制器集合变化 → key 形态随之变化；路由机制（`key::split` + 路由表）不变。

### 输出语义与限幅

**为什么 output_limit 低于物理 `max_accel`**：仿真层 plant_sim 对加速度命令**不钳制**，若限幅等于物理值，大误差时输出直接饱和进入 bang-bang 极限环，表现为关节剧烈震荡——限幅取低于物理值是防极限环的策略。

**当前实现**：u 为加速度语义（位置组 `1/s²`、速度组 `1/s`），节点内按 `controller.output_limit` 限幅；默认值位置组 2.0 / 夹爪 0.5 / 轮子 5.0（物理基准 `max_accel`：转向 / 躯干 / 臂 5.0、夹爪 1.0、轮子 10.0）。

**可替换点**：输出语义属层间契约（下游为控制层转发 + 仿真层积分），改动需同步两层；限幅值运行期可经 service 调整。

### 初始化时序

**为什么只等首帧 input**：节点初始化不依赖反馈首帧（`feedback_ = desired_`、反馈速度清零 → 首轮误差 0），因此脱离感知层 / 仿真层也能输出（开环），真实闭环由控制层接入感知层测量后形成——避免启动顺序死锁。

**当前实现**：首帧 `/ctrl/<组>/input` 到达即初始化；运行期调参经 `/ctrl/<组>/command` `set_param` 即时生效。

**可替换点**：改初始化依赖（如等反馈首帧）需改 `SimNodeBase`，会改变脱离感知层的启动行为。

## 七、已知限制与注意事项

- 参数默认值 = 头文件编译期常量，改后重编重启；运行期仅 service 调参（无 `ros2 param set` 通道）。
- 消费方链接须用命名空间 target `ylr1d_algorithm::ylr1d_algorithm_core`（裸库名丢失 include 目录与编译特性，见 CLAUDE.md 陷阱 14）。
- feedback 来自感知层（经控制层模型预测器封装回发）；脱离感知层 / 仿真层无反馈 → 以首帧期望作 feedback，不闭环（CLAUDE.md 陷阱 10）。
- input / feedback 无时间戳，节点取最新帧不论新旧；输入断流 >500ms 仅 WARN，断流防护依赖控制层的断流检测与停止转发。
- service 错误语义：未知 key / 维度错 → `success=false` + 错误消息；`get_param("controller.output_limit")` 返回空 `values` 且 `success=true`（组合控制器自身参数未持久化）。
- composition 容器为多线程 executor（`component_container_mt`），回调并发共享状态由锁保护，回调内不得长时间阻塞。

## 八、开发与扩展

本包扩展性的设计核心是：**接口抽象 + 模板适配 + 固定线程框架**，使"换算法、改组合结构、加组"都不触碰节点框架与控制层。

### 稳定契约（扩展的基础）

- **`Controller` 统一接口**：所有控制器实现必须满足的方法集——新增算法只要实现同一套方法，节点与层间通信零改动；
- **`ControllerT<LawT>` 单元模板**：把任意满足约定的 Law 适配为 `Controller`，算法与框架解耦；
- **节点固定线程框架**（输入 → 组合控制器 → 输出）：5 个 `{组}_node` 同构，新增组按骨架复制；
- **`/ctrl/<组>/*` 六接口 + command service**：层间契约，改动影响控制层 / HMI / 测试；
- **双轨运行**（独立可执行 / composition 组件，节点名一致）：运行形态可切换，依赖节点名的下游无感知。

### 扩展设计点

| 扩展目标 | 接入方式 | 触碰范围 |
|---------|---------|---------|
| 新增控制算法（如 MPC / 自适应） | 新增 Law（`controller/control_law/`）+ 换 `ControllerT<LawT>` 模板实参 | 节点框架 / 控制层 / 接口零改动 |
| 改组合控制结构（前馈 → 逐关节 PID 等） | 改该组 `{组}_node.hpp` 的单元装配与 `compute` | 节点框架与控制层零改动 |
| 新增组 / 关节 | `joint_config.hpp`（description）+ 新 `{组}_node.hpp` | 层间接口随组扩展 |
| 新增接口 msg / srv | `msg/` `srv/` + `rosidl_generate_interfaces` | 注意 target 命名与链接约定（CLAUDE.md 陷阱 21/23） |

### 验证

本包的验证由 `ylr1d_test` 包承担：

- **Tier1 `algorithm` 测试**：`bash src/ylr1d_test/scripts/run_tests.sh --tests algorithm`——运行 `algorithm_unit_test`（零 ROS 单测：5 组控制器 compute / 参数路由 / 异常路径断言）；
- **闭环验证**：经 `bringup_control` 完整闭环（感知层 / 仿真层接入后反馈链路生效），Tier2 `full_flow` 覆盖全链路。