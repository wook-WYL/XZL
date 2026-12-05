# YLR1D 开发方式

> **定位**：开发手册——改代码 / 加功能前的必读指引。读者：所有开发者。
> **入口关系**：根 [README.md](../README.md)（门面）→ 本手册；架构理解见 [architecture.md](architecture.md)，接口见 [api-reference.md](api-reference.md)。

项目把**稳定的框架**与**可扩展的内容**显式区分。改代码 / 加功能前，先判断动的是哪一层：

**写死（稳定框架，改动影响面大，改完须同步文档与测试）**：
- **分层结构与层间接口**：`/ctrl/<组>/*` 六接口（input / feedback / output / param / state / command）、`/plant/<组>/cmd`、`/perception/*`、action 四接口（`/chassis_move` `/arm_move` `/gripper_move` `/plan/moveit/moveit_move`）、`/desired_joint_states`、健康话题格式（见 [CLAUDE.md](../CLAUDE.md) 陷阱 18）；
- **核心节点**：每层主干（plant_sim / control 两节点 / 算法 5 仿真节点 / joint_state_receiver + 分发层 / translate_server / HMI 七面板）与启动编排（bringup 固定时延分层、单实例互斥锁）；
- **配置单一来源**：`joint_config.hpp`（分组 / 限位）、`sensor_topics.hpp`（传感器规格与帧率）、`chassis_kinematics.hpp`（底盘运动学）、算法层 `Params`（pid / 限幅）——改单一来源即改全局，消费方 include 自动生效（注意重编）。

**可扩展（扩展方向，按各包 README「开发与扩展」节指引）**：
- 算法实现（控制器 Law、TD 估计、里程计、模型预测器校正系数）；
- 传感器清单、话题内容、参数取值；
- 新功能节点（感知高级节点、分发出口、HMI 面板、测试用例）。

**扩展方向**（各包 README「开发与扩展」详述）：

| 扩展方向 | 接入方式 | 说明 |
|---------|--------|---------|
| 换 / 加控制算法 | `ylr1d_algorithm`：新增 Law 换模板实参，或改组合控制器节点 | [algorithm README §八](../src/ylr1d_algorithm/README.md) |
| 调控制参数（pid / 限幅） | 改头文件 `Params` 后重编，或运行期 `/ctrl/<组>/command` service | [algorithm README §八](../src/ylr1d_algorithm/README.md) |
| 调模型预测器校正强度 αp/αv | `ylr1d_control` `model_predictor.cpp` 的 `kAlphaP` / `kAlphaV` | [control README §八](../src/ylr1d_control/README.md) |
| 加传感器 | `sensor_topics.hpp` 规格表（感知层接收 / 分发自动覆盖） | [description README §八](../src/ylr1d_description/README.md) |
| 改关节限位 / 分组 | `joint_config.hpp`（对照 `limits.yaml` 语境） | [description README §八](../src/ylr1d_description/README.md) |
| 改模型几何 / 换 world | xacro / meshes / worlds/ | [description README §八](../src/ylr1d_description/README.md) |
| 改仿真层行为 / 控制器配置 | `controllers.yaml`、plant_sim 组件、world 参数 | [plant README §八](../src/ylr1d_plant/README.md) |
| 加高级感知 / 新分发出口 | 感知层 `advanced/` 新节点 + 分发层 `SyncUnit` | [perception README §八](../src/ylr1d_perception/README.md) |
| 加上层指令（action） | translate 新增 action 接口 + 解算逻辑 | [translate README §八](../src/ylr1d_translate/README.md) |
| 改 HMI 面板 / 监视显示 | hmi widget + 监视层注册表（`monitor/layer_registry.hpp`，详情逻辑在 `monitor/node_inspector.hpp`） | [hmi README §八](../src/ylr1d_hmi/README.md) |
| 加 / 删启动聚合、改时序 | bringup launch（改后**须重编 `ylr1d_bringup`**，陷阱 16） | [bringup README §八](../src/ylr1d_bringup/README.md) |
| 加测试用例 | ylr1d_test 新模块 / 断言（改后**须重编 `ylr1d_test`**，陷阱 16） | [test README](../src/ylr1d_test/README.md) |

> **原则**：**接口与核心节点尽量写死**（换实现不动框架、下游零改动），**算法与话题内容放开**（按包内指引扩展）。改"写死"部分前对照 [CLAUDE.md](../CLAUDE.md) 陷阱与本手册，改完同步包 README / CLAUDE.md / ylr1d_test 断言，并跑默认回归（`run_tests.sh`，默认集 8 项全 PASS）。