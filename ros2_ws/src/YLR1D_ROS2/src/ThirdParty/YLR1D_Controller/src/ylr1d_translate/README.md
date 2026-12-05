# ylr1d_translate — 转译层（ROS2 功能包）

## 一、简介

ylr1d_translate 是控制链路的**转译层**：以 ROS2 功能包形式位于上层（规划层 / HMI）与控制层 `ylr1d_control` 之间，把上层的高级指令经 action 接收、解算为控制层可消费的期望关节值，发布到 `/desired_joint_states`。

- **Action 接口**（`action/`）：3 个 action server `/chassis_move` / `/arm_move` / `/gripper_move`，三个目标独立推进、互不阻塞；
- **解算与状态机**（`src/translate_node.cpp` + `constants.hpp` / `joint_names.hpp`）：底盘三模式（平移 / 旋转 / 停车）解算为 4 转向角 + 4 轮速（先转向后移动两阶段），臂 / 躯干按 `part` 映射关节期望，夹爪把布尔开合映射为两夹指目标；
- **双轨运行**（`launch/`）：跨包 composition 版（控制层 + 算法层 + 转译层同容器）与独立节点版，节点名 hardcode 两形态一致。

本包只做转译：不接触 Gazebo、不直接向控制器下发命令、不做控制算法计算——上层指令到期望关节值的转换由本包唯一承担。

## 二、功能定位

- **架构位置**：控制层（含算法层）之上、规划层 / HMI 之下，与上层仅经 action 耦合，与下层仅经话题耦合。
- **职责**：
  - 提供 3 个 action server：`/chassis_move` / `/arm_move` / `/gripper_move`，三个目标独立推进、互不阻塞；
  - 底盘：把「运动方式 + 方向 + 速度」解算为 4 转向角 + 4 轮速（先转向后移动两阶段）；
  - 机械臂 / 躯干：按 `part` 把关节期望位置映射到对应关节组；夹爪：把布尔开合映射为两夹指目标位置；
  - 20Hz 定时推进，把活跃目标的期望值合并发布到 `/desired_joint_states`。

## 三、包结构

```text
ylr1d_translate/
├── action/                       ChassisMove / ArmMove / GripperMove（3 个 .action）
├── include/ylr1d_translate/      constants.hpp（模式/容差/超时/轮速比常量）/ joint_names.hpp（关节名表）/ translate_node.hpp（节点声明）
├── src/                          translate_node.cpp（目标解算/状态机/期望发布）+ main.cpp（独立入口）+ components/（组件注册）
├── launch/                       translate.launch.py（跨包 composition）/ translate_separate.launch.py（独立节点）
└── CMakeLists.txt / package.xml
```

构建产物：可执行 `translate_server`；组件库 `translate_server_component`（注册 `ylr1d_translate::TranslateNode`，rclcpp_components 索引手写）；3 个 action 接口由 rosidl 生成。

## 四、接口

### 输入

| 接口 | 类型 | 来源 | 说明 |
|------|------|------|------|
| `/chassis_move`（goal） | `ylr1d_translate/action/ChassisMove` | 上层（规划层 / HMI） | mode + direction + speed + duration |
| `/arm_move`（goal） | `ylr1d_translate/action/ArmMove` | 上层 | part + positions[] |
| `/gripper_move`（goal） | `ylr1d_translate/action/GripperMove` | 上层 | part + open |
| `/perception/sensors/joint_states` | `sensor_msgs/JointState` | 感知层 | 清洗后（NaN→0）关节状态，转向 / 到位判定与断流检测的数据源 |

### 输出

| 接口 | 类型 | 去向 | 说明 |
|------|------|------|------|
| `/desired_joint_states` | `sensor_msgs/JointState` | 控制层 | 活跃目标对应关节的期望值（name / position / velocity 等长按索引对齐，未用字段填 0；仅发布活跃目标涉及的关节，无活跃目标不发布） |
| `/chassis_move` / `/arm_move` / `/gripper_move`（feedback / result） | 各 action 类型 | 上层 | phase（steering / moving）或 progress（已到位关节占比）+ success + message |
发布规则：转向关节 `position` = 转向角、轮子 `velocity` = 轮速（position 填 0）；躯干 / 臂 / 夹指 `position` = 目标位置。

### 目标语义

新 goal 到达会 `abort` 上一目标（message = "superseded by new goal"）；取消则 `abort`（"canceled"）。

**ChassisMove**：`mode` 0 平移 / 1 原地旋转 / 2 停车（非法 mode 拒绝）；`direction` 平移时的运动方向角（rad，四轮转向角 = direction），旋转 / 停车忽略；`speed` 平移 = 车体线速度（m/s，轮速 = speed / `TRANSLATE_RATIO`），旋转 = 车体角速度（rad/s，轮速 = speed / `TRANSLATE_RATIO` / `ROTATE_RATIO`），停车忽略；`duration` 移动时长（s，0 = 持续执行直到被替换 / 取消）。两阶段：先转向（轮速钳 0）到位后移动并开始 `duration` 计时，反馈 `phase` = `steering` / `moving`；`MODE_STOP` 转向到位即 `succeeded`。

**ArmMove**：`part` 0 躯干（4 关节）/ 1 左臂（7 关节）/ 2 右臂（7 关节）；`positions` 数量与该部位关节数不一致时 `abort`（"positions size mismatch"）；反馈 `progress` = 已到位关节占比，全部到位（容差 `ARM_TOL`）即 `succeeded`。

**GripperMove**：`part` 0 左夹爪 / 1 右夹爪；`open` true 开 / false 关。夹指目标位置（m）见下表；到位容差 `GRIPPER_TOL` = 0.002 m（夹指行程仅 0.014 m）。

| 夹爪 | 开 | 关 |
|------|----|----|
| 左 | -0.014 | 0.0 |
| 右 | 0.0 | +0.014 |
### 使用方法

```bash
ros2 launch ylr1d_bringup bringup_translate.launch.py   # 完整链路（推荐）：仿真层 + 感知层 + 控制层 / 算法层 / 转译层 + HMI
ros2 launch ylr1d_translate translate.launch.py         # 分层启动（下层已起）：跨包 composition（内嵌控制层 + 算法层）
ros2 launch ylr1d_translate translate_separate.launch.py  # 独立节点版（需控制层已起）
ros2 action list -t                                     # 期望出现 /chassis_move /arm_move /gripper_move
ros2 action send_goal /chassis_move ylr1d_translate/action/ChassisMove "{mode: 0, direction: 0.0, speed: 0.5, duration: 0}" --feedback
ros2 topic echo /desired_joint_states --once
```

## 五、配置

本包无独立 yaml，运行参数为头文件常量：

| 常量 | 值 | 位置 |
|------|----|------|
| `MODE_TRANSLATE` / `MODE_ROTATE` / `MODE_STOP` | 0 / 1 / 2 | `constants.hpp` |
| `TURN_TOL` / `ARM_TOL` / `GRIPPER_TOL` | 0.03 rad / 0.02 rad / 0.002 m | `constants.hpp` |
| `ARM_TIMEOUT` / `STEER_TIMEOUT` / `JOINT_STALE_TIMEOUT` | 30.0 / 30.0 / 2.0 s（臂/夹爪到位超时 / 转向硬超时 / 断流判定） | `constants.hpp` |
| `LOOP_DT` | 0.05 s（20Hz 推进） | `constants.hpp` |
| `TRANSLATE_RATIO` / `ROTATE_RATIO` / `ROTATE_STEERING` / `STOP_STEERING` | 0.0775 / -3.7538 / 旋转、停车固定转向角表 | 单一来源 `chassis_kinematics.hpp`（constants.hpp constexpr 别名引用） |
| 关节名表 | 转向 / 轮子 / 躯干 / 臂 / 夹指分组 | `joint_names.hpp` |

> 改常量须改头文件后重新编译。

## 六、关键机制

### 底盘解算（先转向后移动）

**为什么这样设计**：底盘是四轮全向结构——上层给的"运动方式 + 方向 + 速度"与执行侧的"4 转向角 + 4 轮速"是两套表达，需要解算；转向与移动共用同一批轮子，若边转边动，运动方向在转向过程中持续变化——先转向后移动把"方向确定"与"位移执行"分成两阶段，转向到位（`TURN_TOL`）才进入移动阶段。

**当前实现**：平移模式四轮转向角 = direction、轮速 = speed / `TRANSLATE_RATIO`；旋转模式用固定转向角 `ROTATE_STEERING`、轮速再除 `ROTATE_RATIO`（负号使正速度对应逆时针）；停车模式用 `STOP_STEERING`、轮速 0。转向阶段轮速钳 0。

**可替换点**：轮速 / 转向换算常量在 `ylr1d_description/config/chassis_kinematics.hpp` 单一来源（感知层轮式里程计共用）；"先转向后移动"是当前状态机，可改为边转边动等多段策略。

### 到位判定与鲁棒性超时

**为什么这样设计**：到位判定依赖反馈末帧——反馈缺失时 `all_reached` 恒 false，无超时则 goal 无法结束，故转向阶段设硬超时；反馈数据流断流说明链路失效，继续等待到位无意义，故臂 / 夹爪到位前先判新鲜度。断流检测仅对"曾收到后断流"生效——从未收到时不断流，此时开环发布期望。

**当前实现**：转向 / 臂 / 夹爪到位均以 `/perception/sensors/joint_states` 末帧 position 与目标比较。转向阶段 30s 硬超时；臂 / 夹爪到位前检查数据流新鲜度（超过 2s 判断流并快速 `abort`）。

**可替换点**：反馈源换成其它关节状态话题只需改订阅与消息处理；超时 / 断流阈值与语义可调整（如按目标距离动态超时）。

### 期望发布

**为什么这样设计**：三个目标独立推进、互不阻塞，但控制层只消费一个 `/desired_joint_states`——需要定时把活跃目标的期望合并成单一消息。

**当前实现**：20Hz 定时把三个活跃目标合并为一个 `JointState` 消息发布（等长按索引对齐）；发布规则：转向关节 `position` = 转向角、轮子 `velocity` = 轮速、躯干 / 臂 / 夹指 `position` = 目标位置。

**可替换点**：发布周期（`LOOP_DT`）与"只发活跃关节"策略可调；控制层若改按其它话题取期望，改发布出口一处即可。

### 双轨形态（composition / 独立节点）

**为什么这样设计**：完整链路需控制层 + 算法层 + 转译层同起——跨包 composition 把三者捆绑进共享容器一次全起（含容器 respawn 看门狗）；独立节点版保留单层调试能力；节点名 hardcode 使两形态对下游（launch / 测试 / HMI）无差异。

**当前实现**：`translate.launch.py` 跨包 composition——include 算法层 `sim_controller.launch.py`（算法层 5 节点 + 控制层 2 节点），再把 `translate_server` 组件装进 `translate_container`；`translate_separate.launch.py` 单进程。节点名 hardcode `translate_server`，两形态一致。

**可替换点**：节点名 / 容器名可改，但依赖该节点名的 launch / 测试 / HMI 需同步。

## 七、已知限制与注意事项

- 下层须已运行：解算走 `/desired_joint_states` → 控制层，转向 / 到位判定依赖感知层反馈；下层未起时目标停留在 `steering` 阶段（或开环发布期望、progress 0）。
- cancel 不停车：取消底盘目标只 `abort` 并停止发布，控制层保持最后轮速；停车用 `mode=2`（`MODE_STOP`）。
- 勿与控制层 HMI 混用：`hmi_control` 与 `hmi_translate` 同时使用会竞争同一批关节，完整链路走 `bringup_translate`。
- 超时 / 断流的 abort message 写 "check /joint_states"，实际订阅的是 `/perception/sensors/joint_states`（消息文本刻意保留）。

## 八、开发与扩展

本包的扩展性设计核心是：**action 接口 + 解算出口 + 关节表 + 鲁棒性超时**——新增上层指令不改解算出口，改解算策略不改接口。

### 稳定契约（扩展的基础）

- **3 个 action 接口**（`/chassis_move` / `/arm_move` / `/gripper_move`）：上层与转译层唯一的耦合面——新增目标类型 = 新增 action 并实现解算，既有接口与出口不变；
- **解算出口 `/desired_joint_states`**：与控制层的层间契约（转向 position / 轮子 velocity / 其它 position 的期望语义）——所有解算结果统一走此出口，控制层对解算内部变化零感知；
- **关节表（`joint_names.hpp`）**：臂组仅 7 关节、夹指独立成组——关节名与分组单一来源，与 description `kJointGroups` 分组语义对齐；
- **到位超时与断流检测**：转向硬超时 + 断流快速 abort——保证任何反馈异常下 goal 都可结束，新增目标类型沿用同一超时框架；
- **20Hz 定时推进**：三个目标独立推进、合并发布——新增目标不阻塞既有目标。

### 扩展设计点

| 扩展目标 | 接入方式 | 触碰范围 |
|---------|---------|---------|
| 新增上层指令（新 action） | 新增 `.action` + action server + 解算逻辑 | 解算结果仍走 `/desired_joint_states`；关节名取 `joint_names.hpp` |
| 改轮速 / 转向换算 | `ylr1d_description/config/chassis_kinematics.hpp` | 与感知层轮式里程计共用，改后重编两处 |
| 改到位判定 / 超时策略 | `constants.hpp` + 状态机 | 依赖反馈话题语义 |

### 验证

本包的验证由 `ylr1d_test` 包承担：

- **Tier2 `translate` 测试**（需 Gazebo）：`bash src/ylr1d_test/scripts/run_tests.sh --tests translate`——经 `test_stack.launch.py`（plant + perception + control + translate）断言：3 个 action server 在线、gripper_move goal 被接受、`/desired_joint_states` 收到夹指目标（action → 期望值通路）；
- **闭环验证**：经 `bringup_translate` 完整闭环（上层 action 驱动），Tier2 `full_flow` 覆盖全链路（3 action server 在线 / chassis goal 后期望发布为转译层证据）。
