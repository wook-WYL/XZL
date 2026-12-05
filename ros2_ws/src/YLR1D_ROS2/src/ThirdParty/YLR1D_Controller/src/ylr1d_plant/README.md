# ylr1d_plant — 仿真层（Gazebo 中控，ROS2 功能包）

## 一、简介

ylr1d_plant 是 YLR1D 机器人在 Gazebo 中的**仿真层**：以 ROS2 功能包形式管理 Gazebo + ros2_control 的配置与启动，并以仿真组件 `plant_sim` 把控制层转发的加速度积分成位置/速度落到 Gazebo。模型资产统一取自 `ylr1d_description`，本包只保留自己的控制器配置与仿真组件。

- **仿真组件**（`include/ylr1d_plant/sim/`）：`plant_sim` 组件——积分核心 `SimPlant` 为纯 C++（零 rclcpp）类、组件本体为 ROS2 节点——订阅 `/plant/<组>/cmd` 加速度，100Hz 积分后经 5 组命令话题下发 Gazebo，并发布健康状态 `/health/plant_sim`；
- **启动与控制器**（`launch/` + `config/`）：position / effort 两套 launch 与控制器配置，position 方案捆绑 robot_state_publisher + plant_sim 进 composition 容器，spawn 6 个 ros2_control 控制器；
- **接口常量**（`config/command_topics.hpp`）：5 组命令话题常量单一来源。

本包只负责"执行命令 + 给反馈"：不含控制算法 / 转译 / HMI 逻辑，加速度的计算在上游算法层，本包只把它积分成 Gazebo 可执行的命令。

## 二、功能定位

- **架构位置**：仿真层（中控），承接 `ylr1d_control` 转发的加速度命令，向下对接 Gazebo；模型资产来自 `ylr1d_description`。
- **职责**：
  - 启动 Gazebo 并 spawn 机器人（position 无头 gzserver / effort 带 GUI），position 方案捆绑 robot_state_publisher + plant_sim 进 composition 容器；
  - 启动 6 个 ros2_control 控制器（joint_state_broadcaster + 5 组命令控制器），`plant_sim` 100Hz 积分加速度 → 位置/速度，下发 5 组命令话题；
  - 发布 30 关节反馈（joint_state_broadcaster → `/joint_states`）。

## 三、包结构

```text
ylr1d_plant/
├── launch/                        gazebo_position.launch.py（position：无头 gzserver + composition 容器）/ gazebo_effort.launch.py（effort：带 GUI + 独立 rsp）
├── config/                        controllers.yaml（position）/ effort_controllers.yaml（effort，_effort 后缀）
├── include/ylr1d_plant/config/    command_topics.hpp（命令话题常量单一来源）
├── include/ylr1d_plant/sim/       sim_plant.{hpp,cpp}（SimPlant 纯算法类）+ plant_sim_component.{hpp,cpp}（组件）
└── CMakeLists.txt / package.xml
```

构建产物：`libplant_sim_component.so`（共享库，仅 composition 加载，无独立可执行）+ 手写 rclcpp_components ament index（注册 `ylr1d_plant::PlantSim`）；`install/share/ylr1d_plant/{config,launch}`。

## 四、接口

### 输入

| 接口 | 类型 | 来源 | 说明 |
|------|------|------|------|
| `/plant/<组>/cmd` ×5 | `std_msgs/Float64MultiArray` | 控制层 | 加速度命令（steering / wheels / torso / left_arm / right_arm；plant_sim 采样保持 + 非有限值清洗为 0） |
| `/perception/sensors/joint_states` | `sensor_msgs/JointState` | 感知层 | 清洗后（NaN→0）关节状态；plant_sim 初始化源，rsp 的 TF 数据源 |
| `*_effort_controller/commands` ×5 | `std_msgs/Float64MultiArray` | 用户 / 调试 | effort 方案力矩命令（不经仿真组件，直接 topic pub） |

### 输出

| 接口 | 类型 | 去向 | 说明 |
|------|------|------|------|
| `/joint_states` | `sensor_msgs/JointState` | 感知层 / 测试 | 30 关节全量反馈（position/velocity/effort，joint_state_broadcaster） |
| `*_controller/commands` ×5 | `std_msgs/Float64MultiArray` | Gazebo | position 方案命令（位置组 position 值 / wheels velocity 值，plant_sim 积分输出） |
| `/health/plant_sim` | `std_msgs/String` | HMI / 测试 | 仿真组件健康状态（500ms）：OK / AWAITING_FEEDBACK / AWAITING_ACCEL:<组> / E_STOP:<组> |
### 命令数组顺序（与 controllers.yaml / joint_config.hpp 一致）

| 控制器 | 关节数 | 关节 |
|--------|--------|------|
| `chassis_steering` | 4 | `Joint_Base_to_{RF,LF,RB,LB}WheelF` |
| `chassis_wheels` | 4 | `Joint_{RF,LF,RB,LB}WheelF_to_{RF,LF,RB,LB}Wheel` |
| `torso` | 4 | `Joint_Base_to_Body1`、`Joint_Body1_to_Body2`、`Joint_Body2_to_Body3`、`Joint_Body3_to_Body4` |
| `left_arm` / `right_arm` | 9 | 7-DOF 臂 + 2 夹爪指 |

### 使用方法

```bash
ros2 launch ylr1d_plant gazebo_position.launch.py   # position 方案（默认，无头 gzserver）
ros2 launch ylr1d_plant gazebo_effort.launch.py     # effort 力控方案（带 GUI）
ros2 launch ylr1d_plant gazebo_position.launch.py world:=sensors_test.world plant_rviz:=false
export ROS_LOCALHOST_ONLY=1      # 终端 CLI 须与节点同 DDS 组
ros2 control list_controllers    # 轮询至全部 active（effort 控制器名加 _effort 后缀）
ros2 topic echo /joint_states --once
```

参数：`world`（默认 `empty.world`，`ylr1d_description/worlds/` 下）；`plant_rviz`（默认 `true`，`false` 跳过本层 rviz2）。与感知层 / 控制层 / HMI 组成完整闭环时用 `ylr1d_bringup` 一键启动（`ros2 launch ylr1d_bringup bringup_control.launch.py`）；WSL 下 Gazebo 加载 30-60s，不能抢跑。

## 五、配置

| 文件 | 方案 | 内容 |
|------|------|------|
| `config/controllers.yaml` | position | 6 控制器：joint_state_broadcaster + 5 个 `forward_command_controller/ForwardCommandController`（转向/躯干/双臂 interface=position，车轮 interface=velocity） |
| `config/effort_controllers.yaml` | effort | 同名 `_effort_controller`，全部 interface=effort |

- 两方案基于同一份 `ylr1d_description` xacro 资产：`${controllers_yaml_path}` 占位符由各自 launch 注入对应 yaml；effort 方案另经 `transforms` 向 ros2_control 块注入 `<command_interface name="effort"/>`。
- 命令话题常量单一来源：`include/ylr1d_plant/config/command_topics.hpp`（plant_sim 发布端引用）。
- 两套方案差异：position 方案为无头 gzserver、composition 容器（rsp + plant_sim）、命令话题 `*_controller/commands`（经 plant_sim 积分下发）；effort 方案为 `gazebo` 带 GUI、rsp 独立 Node（无 plant_sim）、命令话题 `*_effort_controller/commands`（力矩，直接 topic pub 调试）——position 是闭环默认形态，effort 用于力控调试。

## 六、关键机制

### plant_sim 仿真组件（position 方案闭环核心）

**为什么这样设计**：控制层输出的是**加速度语义**，而 Gazebo 命令控制器需要位置 / 速度命令——plant_sim 是"加速度 → 位置/速度"的积分器，把算法层的加速度契约落到 Gazebo 可执行的命令；积分核心与 ROS 通信解耦（`SimPlant` 纯算法类），换被控对象模型不动通信。

**当前实现**：单个组件（注册宏 `ylr1d_plant::PlantSim`），内部持 5 组 `SimPlant`（组定义 / 限位来自 description `joint_config.hpp`，单一来源）。数据流：`/plant/<组>/cmd`（加速度，采样保持 + 非有限值清洗为 0）→ 100Hz 积分 → `*_controller/commands` → Gazebo。积分：位置组 u→速度限幅→速度积分→位置积分→位置限位（1/s²）；速度组 u→速度限幅→速度积分（1/s）。初始化源 `/perception/sensors/joint_states` 首帧（组内任一关节命中即整组初始化，缺失补 0）；命令话题无人订阅时不下发（门控 + 节流告警）。

**可替换点**：`SimPlant` 是被控对象模型，可整体替换（换动力学、加噪声），ROS 通信零改动；积分频率 `kLoopHz` 为编译期常量。

### E_STOP 断流急停

**为什么这样设计**：加速度流断流意味着控制层 / 算法层失效或链路中断，若继续积分最后一条加速度，机器人会失去约束持续运动——断流后必须执行明确的安全动作，并保证外部可观测（健康话题）。

**当前实现**：任一组成加速度断流 >500ms → 位置组保持当前位置、wheels 速度归零（直接下发安全命令，不再积分），`/health/plant_sim` 上报 `E_STOP:<组>`；加速度流恢复即自动恢复积分（状态迁移时打日志）。从未收到 cmd 的组上报 `AWAITING_ACCEL:<组>`（控制层未起，非异常）；未初始化上报 `AWAITING_FEEDBACK`。

**可替换点**：断流门限 `kStaleTimeout`（500ms）与急停动作（保持 / 归零）均为实现内常量 / 策略，可调。

### composition 容器（position 方案）

**为什么这样设计**：rsp 与 plant_sim 依赖同一数据源（`/perception/sensors/joint_states`）并需与 Gazebo 生命周期对齐——同一容器共享进程可一并启动、一并守护，组件崩溃时容器级 respawn 自动重启并重载全部组件。

**当前实现**：`component_container_mt`（plant_container）捆绑 rsp + plant_sim 两组件共享进程；rsp 的 `joint_states` remap 到 `/perception/sensors/joint_states`；容器级 respawn（`respawn_delay` 2s）。

**可替换点**：容器内组件列表可增减；effort 方案未用容器（rsp 为独立 Node），两方案可互相借鉴。

### 启动时序与预清理

**为什么这样设计**：Gazebo 启动慢且时序敏感（controller_manager 就绪前 spawner 连不上服务），残留 gzserver 会导致二次启动 `Entity already exists`——需要重试循环、延迟 spawner 与启动前 / 退出清理。

**当前实现**：spawn_entity 重试循环（position：每轮 `-timeout 10`、失败 sleep 3 重试、最多 30 轮后 `exit 1` 显式失败；effort：`-unpause` 无超时、30 轮）；spawner 经 `TimerAction(period=8.0)` 延迟启动 + `--controller-manager-timeout 90`（超时即失败，不会无限等待）；启动前在 gzserver 启动命令内联 `pkill -x gzserver/gzclient`（`-x` 精确匹配进程名防自匹配）；`OnShutdown` 退出清理 gzserver/gzclient + 删临时 URDF。

**可替换点**：时延 / 轮数是 launch 常量，可参数化；Gazebo 就绪变快后可收紧。

### ROS_LOCALHOST_ONLY 注入

**为什么这样设计**：单机仿真下所有子进程必须同处 loopback DDS 组——launch 库语义下显式 `env=` 不合并 context.environment，只注入一处会漏掉部分子进程，故须双层注入；单独启动的 CLI 若不在同一 DDS 组，与节点互相看不见。

**当前实现**：env 字典直接写入 + `SetEnvironmentVariable` 双层注入，保证 gzserver / 容器 / spawner / rviz 同处 loopback DDS 组；单独起的终端 CLI 须自行 `export`。

**可替换点**：单机仿真依赖 loopback；多机场景须移除注入并配置正常 DDS 发现。

## 七、已知限制与注意事项

- **控制器 active 慢**：WSL 下 30-60s，用 `ros2 control list_controllers` 轮询，不能抢跑（spawner 90s 超时上限）。
- **残留进程**：launch 内置启动前 / 退出清理；`kill -9` 等异常退出后仍可能残留，用根目录 `stop_all.sh` 清理。
- **单独启动须同组**：终端 ros2 CLI 先 `export ROS_LOCALHOST_ONLY=1`（或 `ros2 daemon stop`），否则只见到 `/gazebo`。
- **感知层须并入**：rsp 与 plant_sim 的数据源是 `/perception/sensors/joint_states`（感知层输出）；本层单独启动时该话题无发布者，rsp 无 TF、plant_sim 不下发命令（健康话题 AWAITING_FEEDBACK）。
- **`Joint_Base_to_Body1` 限位**：[-0.3, 0.3] rad，初始位置就在 0.3（上限），正向推不动，先负向离开。
- **effort 命令需持续发送**：单次 `--once` 在重力/碰撞下可能不足以产生可见运动，用 `--rate 20`。

## 八、开发与扩展

本包的扩展性设计核心是：**骨架稳定 + 组件内策略可调**——Gazebo / ros2_control / 容器 / launch 时序构成稳定骨架，仿真行为（积分 / 急停 / 健康）收敛在 `plant_sim` 组件内。

### 稳定契约（扩展的基础）

- **Gazebo + ros2_control 骨架**：两套 launch + 控制器配置 + spawn 重试循环与预清理 / 退出清理、`ROS_LOCALHOST_ONLY` 注入——扩展（加控制器、换 world）基于骨架增删，不改时序与清理逻辑；
- **composition 容器（rsp + plant_sim）**：position 方案固定形态，容器级 respawn 守护——换组件 / 增减组件基于容器声明，节点名与话题 remap 是下游依赖的稳定面；
- **健康话题格式**：`/health/plant_sim` 的 OK / AWAITING_FEEDBACK / AWAITING_ACCEL:<组> / E_STOP:<组> 语义与其它层健康话题统一（改语义须同步各发布端 / 解析端 / 测试断言，见 CLAUDE.md 陷阱 18）；
- **命令话题常量单一来源**：`config/command_topics.hpp`——plant_sim 发布端引用，改话题只改此处。

### 扩展设计点

| 扩展目标 | 接入方式 | 触碰范围 |
|---------|---------|---------|
| 加 / 改控制器 | `config/controllers.yaml`（或 effort 版）+ launch 内 spawner 列表 | 控制器名与 spawner 一一对应；关节接口须与 description 分组一致 |
| 改仿真行为（积分 / 急停 / 健康） | `src/sim/plant_sim_component.cpp` | 限位/分组来自 description `joint_config.hpp`（单一来源）；健康语义见陷阱 18 |
| 换被控对象模型 | `src/sim/sim_plant.cpp`（`SimPlant`） | 纯算法类，与 ROS 通信解耦 |

### 验证

本包的验证由 `ylr1d_test` 包承担：

- **Tier2 `plant` 测试**（需 Gazebo）：`bash src/ylr1d_test/scripts/run_tests.sh --tests plant`——经 `plant_stack.launch.py`（复用 gazebo_position.launch.py，关 rviz2）断言：6 控制器全部 active、`/joint_states` 有数据（30 关节）、gzserver 存活；
- **Tier1 `fault` 故障注入测试**（显式跑）：`bash src/ylr1d_test/scripts/run_tests.sh --tests fault`——注入 E_STOP 三态（AWAITING_ACCEL → OK → E_STOP，wheels 归零 / 位置组冻结）、断流停转、健康话题死亡、respawn 恢复；改这些机制须同步更新对应断言；
- **闭环验证**：经 `bringup_control` 完整闭环（仿真层 + 感知层 + 控制层 + HMI），Tier2 `full_flow` 覆盖全链路（6 控制器 active / `/joint_states` 有数据为仿真层证据）。
