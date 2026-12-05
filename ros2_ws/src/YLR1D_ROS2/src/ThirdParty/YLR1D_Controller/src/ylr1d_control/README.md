# ylr1d_control — 控制层（采样保持器 + 通信节点）

## 一、简介

ylr1d_control 是控制链路的**控制层**，以 ROS2 包形式承载"期望与反馈的中转"：订阅上层期望（`/desired_joint_states`）与算法层加速度输出（`/ctrl/<组>/output`），采样保持后回发组输入 / 反馈，并把加速度转发给仿真层仿真组件（`/plant/<组>/cmd`）；反馈经模型预测器封装回发 `/ctrl/<组>/feedback`。

- **转发器**（`groups/group_forwarder.hpp`）：`GroupForwarder` 封装一组关节的完整转发语义——按关节名提取期望、推进预测器、回发反馈、转发加速度，节点只做订阅 / 发布 / 定时器 / service；
- **模型预测器**（`predictor/model_predictor.hpp`）：独立纯算法类（预测-校正），100Hz 虚拟对象积分 + 感知层测量 (p,v) 独立互补校正（αp=0.2 / αv=0.1），为算法层提供无阶梯、无延迟滞后的反馈；
- **节点**：`chassis_control`（steering + wheels 2 组）与 `arm_control`（torso + left_arm + right_arm 3 组），独立可执行与 composition 组件双形态、节点名一致，另提供聚合调参 service `/control/<节点名>/command`。

控制层不做控制算法计算（PID 在算法层），不做被控对象积分（在仿真层 `ylr1d_plant` 的 plant_sim），不产生仿真层命令（命令源自算法层，本层仅采样保持转发）；保留模型预测器虚拟对象仅用于反馈封装。

## 二、功能定位

- **架构位置**：HMI / 转译层与算法层之间；与算法层经 `/ctrl/<组>/*` 六接口（input / feedback / output / param / state / command）topic/service 解耦。
- **职责**：
  - 采样保持期望：订阅 `/desired_joint_states`，按关节名提取本组期望（消息中未出现的关节保持原值），发布 `/ctrl/<组>/input`；
  - 封装反馈：订阅感知层 `/perception/joint_state`，提取本组测量驱动模型预测器，回发 `/ctrl/<组>/feedback`；
  - 转发加速度：订阅算法层 `/ctrl/<组>/output`，采样保持后转发 `/plant/<组>/cmd`（仿真层 plant_sim 积分）；断流 / 无订阅不转发；
  - 路由调参：聚合入口 service `/control/<节点名>/command` 把 `{group,command,key,values}` 并行路由到各组的 `/ctrl/<组>/command` 算法层客户端（总超时 2s）。

## 三、包结构

```
ylr1d_control/
├── include/ylr1d_control/
│   ├── groups/group_forwarder.hpp        # GroupForwarder：一组关节的转发器（组合持有模型预测器）
│   ├── predictor/model_predictor.hpp     # ModelPredictor：模型预测器（纯算法类）
│   └── nodes/{chassis,arm}_control_node.hpp
├── src/
│   ├── groups/group_forwarder.cpp
│   ├── predictor/model_predictor.cpp
│   ├── nodes/{chassis,arm}_control_node.cpp   # 节点实现（无 main）
│   ├── components/{chassis,arm}_control_component.cpp  # 组件注册
│   └── main_chassis.cpp  main_arm.cpp     # 独立入口
└── launch/
    ├── control.launch.py                  # 默认：内嵌算法层 composition
    └── control_separate.launch.py         # 独立节点版（调试）
```

构建产物：`chassis_control` / `arm_control` 可执行 + `libylr1d_control_components.so` 组件库（注册 `ylr1d_control::ChassisControlNode` / `ylr1d_control::ArmControlNode`）。依赖：`ylr1d_algorithm`（msg / srv，仅接口不链接核心算法库）+ `ylr1d_perception`（msg）+ `ylr1d_description`（`joint_config.hpp`）+ `rclcpp / rclcpp_components / std_msgs / sensor_msgs`。

## 四、接口

### 输入

| 接口 | 类型 | 来源 | 说明 |
|------|------|------|------|
| `/desired_joint_states` | `sensor_msgs/JointState` | 上层（HMI / 转译层） | 期望输入，按 `name` 对齐；位置组（转向 / 躯干 / 臂 / 夹爪，26 关节）用 `position`，轮子（4 关节）用 `velocity` |
| `/ctrl/<组>/output` | `std_msgs/Float64MultiArray` | 算法层 | 组加速度 u 数组（组关节数 4 / 4 / 4 / 9 / 9） |
| `/perception/joint_state` | `ylr1d_perception/JointStateEstimate` | 感知层 | 5 组位置 / 速度 / 加速度测量，按组提取驱动模型预测器 |
| `/control/<节点名>/command` | `ylr1d_algorithm/ControllerCommand`（srv 请求） | HMI / 测试 | 聚合调参入口，`group` 字段路由到对应组 |

### 输出

| 接口 | 类型 | 去向 | 说明 |
|------|------|------|------|
| `/ctrl/<组>/input` | `std_msgs/Float64MultiArray` | 算法层 | 组期望（位置组=期望位置、速度组=期望速度），采样保持后发布 |
| `/ctrl/<组>/feedback` | `ylr1d_perception/JointGroupEstimate` | 算法层 | 模型预测器状态：位置组 position/velocity = 模型值，速度组 position 恒 0 / velocity = 模型速度；acceleration = 感知层值 |
| `/plant/<组>/cmd` | `std_msgs/Float64MultiArray` | 仿真层（plant_sim） | 加速度采样保持（断流 / 无订阅不发布） |
| `/simulated_{chassis,arm}_states` | `sensor_msgs/JointState` | 调试 | 感知层位置采样保持；按 `name` 查名，位置组 velocity 恒 0、速度组 position 恒 0 |
| `/health/<节点名>` | `std_msgs/String` | HMI / 测试 | 健康状态（500ms）：`OK` / `STALE:<组>(<秒>),...` / `NO_CMD_SUB:<组>,...` / `AWAITING_ACCEL` |
| `/control/<节点名>/command` | `ControllerCommand`（srv 响应） | 调用方 | 调参结果（`success` + `values` / 错误消息） |

### 参数

- `loop_hz`（默认 100.0）：采样 / 转发频率；非法值（≤0 / NaN / >1000）回退 100 并告警。
- 控制参数（pid / 限幅）在算法层 `{组}_node.hpp` 的 `Params`；分组 / 限位在 `ylr1d_description/joint_config.hpp`（本层不加载）。

## 五、配置

| 文件 | 内容 | 说明 |
|------|------|------|
| `launch/control.launch.py` | 内嵌 `ylr1d_algorithm/sim_controller.launch.py`（composition，`loop_hz=100`） | 默认路径，算法层与本层同容器 |
| `launch/control_separate.launch.py` | 单起 `chassis_control` + `arm_control` | 调试，需配算法层独立版 |
| `src/predictor/model_predictor.cpp` | 模型预测器校正强度 `kAlphaP=0.2` / `kAlphaV=0.1` | 编译期常量，改后重编 |
| `ylr1d_description/include/ylr1d_description/config/joint_config.hpp` | 分组 / 限位单一来源 | include 引用 |
| `ylr1d_algorithm/include/ylr1d_algorithm/{组}_node.hpp` | 控制参数单一来源 | 本层不加载 |

## 六、关键机制

### 采样保持与转发框架

**为什么**：控制链路里本层是"期望与反馈的中转站"——算法层只算加速度、仿真层只做积分，都不该关心"按关节名提取期望、保持、转发"的语义；把这段收敛为固定框架后，节点退化为纯订阅 / 发布 / 定时器 / service 壳，层间契约（六接口 + `/plant/<组>/cmd`）保持稳定。

**当前实现**：`GroupForwarder` 每周期 `publish(dt)`：无条件发布 input；模型就绪且输出新鲜时推进预测器；模型就绪即回发 feedback；`have_output && fresh && /plant/<组>/cmd 有订阅` 才转发。`setup → set_desired → on_output → on_perception → publish → fill_state_msg` 六步，节点只做订阅 / 发布 / 定时器 / service。

**可替换点**：加转发组 / 关节改 `joint_config.hpp` + 节点组列表；转发节奏（如分组错峰）可改节点 `update()`。

### 模型预测器

**为什么**：反馈若直接用感知层测量，测量阶梯与网络延迟会被算法层放大为输出抖动（延迟震荡）；需要一层虚拟对象以 100Hz 平滑积分跟踪真实被控对象、再用低频测量独立互补校正，使反馈连续、无延迟滞后——这是反馈封装的意义：算法层看到的是平滑的模型状态而非原始测量。

**当前实现**：`predictor/model_predictor.hpp` 独立纯算法类（零 ROS 依赖，输入输出 `std::vector<double>`），由 `GroupForwarder` 组合持有；100Hz 积分口径对齐仿真层 plant_sim（`v += u·dt` clamp ±max_vel，位置组 `p += v·dt` clamp 限位）；感知层测量到达时 (p,v) 独立互补校正（位置组 `p += αp·(meas_p−p)`、`v += αv·(meas_v−v)`；速度组 `v = meas_v`）；首帧测量 initialize（位置组 p=meas / v=0，速度组 v=meas）；算法层输出断流时模型冻结（与 `/plant` cmd 急停对齐）。反馈 = 模型状态，无测量阶梯与延迟滞后。

**可替换点**：校正强度 αp / αv 为编译期常量（`kAlphaP` / `kAlphaV`）；预测器实现可换（如观测器形式），`GroupForwarder` 组合持有、对外接口不变。

### 鲁棒性保护

**为什么**：转发链路任一环断流（算法层停发、下游无订阅）都会使仿真层收到错误命令；需要门限与断流判定，把"不转发"做成安全态——仿真层按 cmd 断流急停，健康话题把状态结构化暴露给 HMI 监视与测试断言。

**当前实现**：输出新鲜度门限 500ms（`kStaleTimeout`）；断流停止转发 `/plant/<组>/cmd`（不下发 0 → 仿真层按 cmd 断流急停）；`/plant/<组>/cmd` 无订阅不转发；`loop_hz` 校验回退默认；`/health/<节点名>` 500ms 结构化状态（与 `update()` 告警同源，供 HMI monitor 展示）。

**可替换点**：门限 / 周期可调；新增保护在 `GroupForwarder` + 节点 `update()` 聚合处加。

### 聚合 command service

**为什么**：调参入口若按组分分散，HMI / 测试要对每组分别调用；聚合入口按节点收敛、并行路由，对外只暴露一个 service，路由细节封装在节点内。

**当前实现**：`/control/<节点名>/command` 并行发送全部目标组 + 统一等待（总超时 2s）；客户端挂在独立 `cmd_node_` + 专用 executor 上（`handle_command` 内 `spin_until_future_complete` 不阻塞主 executor 的 100Hz 转发）。

**可替换点**：路由策略（如按组超时降级、批量 key）可改 `handle_command`。

## 七、已知限制与注意事项

- 反馈是模型状态而非真实位置，模型与真实存在偏差；感知层测量仅低频校正（换来反馈平滑、无延迟震荡）。
- 断流期间 feedback 照常发布，但为冻结的模型状态（模型不积分）。
- 算法层未起时聚合调参客户端可能超时返回 failure，调参避开启动窗口。
- `desired_joint_states` / `simulated_*_states` 为相对话题名，`/ctrl`、`/plant`、`/perception`、`/health`、`/control` 为绝对话题名；节点应运行在根命名空间 `/`。
- 控制步长固定 `dt = 1/loop_hz`，不测真实经过时间；负载高时转发可能慢于真实时间。
- 仿真层 `max_accel` / `max_vel` 是运动学限幅，不代表 Gazebo 真实电机 / 关节物理极限。
- 模型长期无测量校正（>2s）会偏离真实，节点告警。
- bringup 固定时延分层启动（仿真层 + 感知层 → 控制层 → HMI），控制层就绪前 health 会短暂显示 AWAITING / NO_CMD_SUB，就绪后自动恢复（CLAUDE.md 陷阱 19）。

## 八、开发与扩展

本包为开发与扩展做的设计核心是：**固定转发框架 + 组合持有预测器 + 稳定层间契约**，使"加组、换预测器、调参数"都不触碰层间接口与仿真层。

### 稳定契约

- **`GroupForwarder` 固定六步框架**：一组关节的完整转发语义（期望提取 / 预测器推进 / 反馈回发 / 输出转发）封装在单一转发器内，节点只做订阅 / 发布 / 定时器 / service——这是扩展的基础：新增组 = 实例化一个转发器挂到节点组列表，转发逻辑本身零改动；
- **`/ctrl/<组>/*` 六接口 + `/plant/<组>/cmd` 转发**：算法层 / 仿真层 / HMI / 测试都依赖的层间契约，改动影响面大，因此作为稳定接口长期不变；
- **模型预测器组合持有、对外接口固定**：预测器是零 ROS 依赖的纯算法类，由 `GroupForwarder` 组合持有，实现可整体替换而层间接口不变；
- **鲁棒性保护（新鲜度门限 / 断流停转发 / 订阅检测 / 频率校验）+ 健康话题**：断流不转发、无订阅不转发、健康状态结构化是闭环的安全基线，改健康语义须同步各发布端 / `ylr1d_hmi/common/health_parse.hpp` / `monitor_panel.cpp` / 测试断言；
- **双形态运行**（独立可执行 / composition 组件，节点名一致）：运行形态可切换，依赖节点名的下游（launch / 测试 / HMI）无感知。

### 扩展设计点

| 扩展目标 | 接入方式 | 触碰范围 |
|---------|---------|---------|
| 调校正强度 αp / αv | `src/predictor/model_predictor.cpp` 的 `kAlphaP` / `kAlphaV` | 编译期常量，改后重编；αp 过大（≈1.0）会把测量阶梯灌进反馈致震荡 |
| 调转发频率 | 节点参数 `loop_hz`（launch 传入） | 非法值回退默认 |
| 加转发组 / 关节 | `joint_config.hpp` + 节点组列表 | 本层是数据中枢，不承载算法逻辑（新算法在算法层加） |
| 换预测器实现 | `predictor/` 实现 + `GroupForwarder` 组合处 | 对外接口不变 |
| 新增鲁棒性保护 | `GroupForwarder` + 节点 `update()` 聚合处 | 稳定框架内扩展 |
| 改路由策略 / 超时 | `handle_command` | 聚合入口不变 |

### 验证

- **Tier1 `control` 测试**：`bash src/ylr1d_test/scripts/run_tests.sh --tests control`——`control_test.py`：假数据闭环 + 健康话题断言 + `set_param` 生效；
- **闭环验证**：经 `bringup_control.launch.py` 完整闭环（仿真层 + 感知层 + 控制层（内嵌算法层）+ HMI）。