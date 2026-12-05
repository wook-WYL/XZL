# ylr1d_description — 模型资产单一来源（ROS2 功能包）

## 一、简介

ylr1d_description 是 YLR1D 机器人模型资产的**单一来源**：以 ROS2 功能包形式承载 xacro 模板、STL 网格、模型参数 yaml、world、rviz 显示配置与跨包 C++ 配置头，仿真层 `ylr1d_plant` 与各展示 launch 均从本包取资产。

- **模型资产**（`urdf/` + `config/` + `meshes/` + `worlds/`）：`ylr1d.xacro` 宏 + `config/*.yaml` 参数化定义 30 个可动关节与 15 个 Gazebo 传感器块，36 个 STL 网格、3 个 world、nav 测试地图；
- **展示与公共管道**（`launch/`）：3 个展示 launch（`xacro_display` / `urdf_display` / `sensor_vis`）与 `python_utils/xacro_utils.py`（xacro → URDF 公共管道，仿真层 launch 复用）；
- **C++ 配置头**（`include/ylr1d_description/config/`）：`joint_config.hpp`（分组/限位）、`sensor_topics.hpp`（传感器话题/帧率）、`chassis_kinematics.hpp`（底盘运动学），跨包编译期单一来源。

本包无运行期节点、无 topic 收发：只提供资产与编译期接口，模型"长什么样、怎么动"由本包唯一决定。

## 二、功能定位

- **架构位置**：最底层资产提供方，无运行期依赖；上游供仿真层（`ylr1d_plant`）与展示 launch 取模型，配置头被算法层 / 控制层 / 仿真层 / 感知层编译期 include 引用。
- **职责**：
  - 维护模型定义（`urdf/ylr1d.xacro` 宏 + `config/*.yaml` 参数化，30 个可动关节 + 15 个传感器块）与 36 个 STL 网格、3 个 world、4 个 rviz 显示配置、nav 测试地图；
  - 提供 C++ 配置头单一来源：`joint_config.hpp`（分组/限位）、`sensor_topics.hpp`（传感器话题/帧率）、`chassis_kinematics.hpp`（底盘运动学）；
  - 提供 xacro → URDF 公共管道与 3 个展示 launch（展示 launch 仅注入 minimal controller_manager 配置，不 spawn 任何控制器）。

## 三、包结构

```text
ylr1d_description/
├── urdf/                        ylr1d.xacro（模型宏，${links.*} 等 727 处 yaml 引用；30 可动关节 + 15 传感器块）/ ylr1d_sensor_vis.xacro（诊断副本，仅 <visualize> 不同）
├── config/                      模型参数 yaml（links/colors/limits/calibration/dynamics/scale/sensors）+ minimal controllers.yaml
├── meshes/                      36 个 STL 网格（Link_*.STL）
├── worlds/                      empty.world（默认）/ sensors_test.world / nav_test.world
├── maps/                        nav_test.yaml / nav_test.pgm / gen_nav_map.py（nav2 测试地图）
├── rviz/                        display.rviz / display_no_monitor.rviz / nav_display.rviz / moveit_display.rviz
├── launch/                      xacro_display / urdf_display / sensor_vis（3 个展示 launch）+ python_utils/xacro_utils.py（公共管道）
├── include/ylr1d_description/config/  joint_config.hpp / sensor_topics.hpp / chassis_kinematics.hpp
├── model.config                 Gazebo 模型库描述（model://ylr1d_description 查找用）
└── CMakeLists.txt / package.xml
```

构建产物：`install/share/ylr1d_description/{urdf,meshes,config,launch,rviz,worlds,maps}`；`install/include/ylr1d_description/config/*.hpp`（`ament_export_include_directories` 导出，消费方经 `ament_target_dependencies(... "ylr1d_description")` 引用）。

## 四、接口

### 输入

| 接口 | 类型 | 来源 | 说明 |
|------|------|------|------|
| `${controllers_yaml_path}` 占位符 / `transforms` 预处理链 | launch 注入 | 仿真层 launch | GazeboSystem 解析控制器配置的路径（展示 launch 注入 minimal 版，仅 `controller_manager.update_rate: 100`）；effort 方案经 transforms 注入 `<command_interface name="effort"/>`，nav 场景把相机类 sensor 的 `update_rate` 置 0 |
| `GAZEBO_MODEL_PATH` | 环境变量 | launch 自动注入 | 追加 meshes 目录 + 包 share 目录，使 `model://ylr1d_description/...` 可解析（一般无需手动设置） |

### 输出

| 接口 | 类型 | 去向 | 说明 |
|------|------|------|------|
| `robot_description` | ROS2 参数 | robot_state_publisher（展示 launch 内） | launch 运行时经公共管道生成的 URDF |
| `xacro_utils.py` | Python 模块 | 仿真层 launch | xacro → URDF 公共管道（`resolve_yaml_refs` / `process_xacro_to_urdf`） |
| C++ 配置头 ×3 | 编译期头文件 | 算法层 / 控制层 / 仿真层 / 感知层 | `joint_config.hpp` / `sensor_topics.hpp` / `chassis_kinematics.hpp` |
| `model://ylr1d_description/...` | Gazebo 模型库资源 | Gazebo | meshes 与包 share 目录（经 `GAZEBO_MODEL_PATH`） |

### 使用方法

```bash
# 注意：不能直接跑 xacro——${links.X.Y} 等占位符须 xacro_utils.resolve_yaml_refs 预替换（xacro 本身不加载 yaml）
ros2 launch ylr1d_description xacro_display.launch.py    # 动态生成 URDF（推荐）
ros2 launch ylr1d_description urdf_display.launch.py     # 同一管道
ros2 launch ylr1d_description sensor_vis.launch.py       # 传感器可视化诊断
```

展示 launch 启动 robot_state_publisher + joint_state_publisher_gui + gzserver/gzclient + rviz2（`sensor_vis` 例外：无 jsp_gui 与 rviz2），可在 RViz 拖动滑杆预览关节运动。

## 五、配置

### 模型参数（config/*.yaml）

| 文件 | 作用 | 状态 |
|------|------|------|
| `links.yaml` / `colors.yaml` | link 质量 / 惯量（`${links.*}` 280 处）、部件材质颜色（31 处） | 被 xacro 引用 |
| `limits.yaml` | 关节限位 effort / lower / upper / velocity（104 处） | 被 xacro 引用；改限位先对照 `joint_config.hpp` 语境 |
| `calibration.yaml` / `dynamics.yaml` | 关节校准 rising/falling、阻尼 / 摩擦（各 78 处，全 0） | 被 xacro 引用 |
| `sensors.yaml` | 15 个传感器参数（156 处） | 被 xacro 引用，传感器参数单一来源 |
| `scale.yaml` | 密度 density | 未被 xacro 引用（无 `${scale.*}`），改后不生效 |

### C++ 配置头（include/ylr1d_description/config/）

| 文件 | 内容 | 注意 |
|------|------|------|
| `joint_config.hpp` | 关节分组 `kJointGroups`（5 组）+ 限位查表 `jointLimitFor`（26 位置 + 4 速度条目） | 跨包编译期单一来源；改后须重编算法层 / 控制层 / 仿真层 / 感知层消费方 |
| `sensor_topics.hpp` | 27 路传感器话题规格与帧率（3 相机 ×7 + 雷达 + 4 超声 + IMU） | 感知层接收节点与 HMI 引用；改话题只改此处 |
| `chassis_kinematics.hpp` | 底盘运动学常量（轮位 / 轮距 / 原地旋转与停车转向角 / 换算比） | 转译层三模式与感知层轮式里程计共用；改后重编这两层 |

## 六、关键机制

### xacro → URDF 公共管道

**为什么这样设计**：xacro 内 `${name.key}` 引用跨 yaml 与 xacro 两层命名空间，xacro 本身不加载 yaml（直接跑报 `name 'links' is not defined`）；把"yaml 引用替换 + xacro 展开"收敛为一处公共管道，展示与仿真层走同一条路径，保证各处 URDF 一致。

**当前实现**：`resolve_yaml_refs`（正则预替换 `${name.key}` 为 yaml 字面量，纯变量名留给 xacro 解析）+ `process_xacro_to_urdf`（注入 `${controllers_yaml_path}`、可选 `transforms` 预处理链、`xacro.process_file` 展开，写 /tmp 临时 URDF 由各 launch OnShutdown 清理）。

**可替换点**：预替换只支持点分路径，若 xacro 改用宏参数传值可去掉该步；`transforms` 链是注入型扩展点（见 §八）。

### 模型参数化

**为什么这样设计**：几何 / 惯量 / 限位 / 传感器参数与模型结构分离——改参数不重编、不进 xacro 逻辑，且正式模型与诊断副本共享同一参数源。

**当前实现**：参数全部外置 `config/*.yaml`，xacro 内以 `${name.key}` 引用（`links` 280 处 / `limits` 104 处 / `sensors` 156 处等）。

**可替换点**：`scale.yaml`（密度）当前未被引用——若接入，在 xacro 加 `${scale.*}` 引用并把 `scale` 加入 `xacro_utils._BASE_CONFIGS`。

### 传感器定义

**为什么这样设计**：Gazebo 侧的传感器块定义与感知侧的话题 / 帧率规范分离——加传感器时两侧各改一处，感知层接收节点按规格表循环创建、零代码改动。

**当前实现**：15 个传感器块（3 相机 × rgb/depth/infrared、雷达、IMU、4 超声波）定义在 xacro 的 `<gazebo reference=...>` 内，参数集中 `config/sensors.yaml`，话题 / 帧率规范在 `sensor_topics.hpp`（27 路规格）。

**可替换点**：加传感器改 `sensors.yaml` + `sensor_topics.hpp` 规格表；新传感器须属于既有 5 类接收节点之一。

### ros2_control 接口划分

**为什么这样设计**：关节的命令接口（position / velocity / effort）由模型资产声明、由仿真层 launch 注入的 `controllers.yaml` 决定——本包只声明"关节存在与物理量"，方案差异留给仿真层。

**当前实现**：30 个可动关节全走 `gazebo_ros2_control/GazeboSystem`，接口划分：转向 4×position、车轮 4×velocity、躯干 4×position、双臂 7+7×position、手指 4×position。

**可替换点**：effort 命令接口由仿真层 launch 以 `transforms` 注入，不改本包。

### 传感器可视化诊断副本

**为什么这样设计**：正式模型不渲染传感器 `<visualize>`（避免干扰），诊断需要看到传感器朝向 / 位置——同一模型保留一个可视化开关不同的副本，避免两处维护完整模型。

**当前实现**：`urdf/ylr1d_sensor_vis.xacro` 与正式模型除 `<visualize>`（true / false）外一致；`sensor_vis.launch.py` 固定加载它 + `sensors_test.world`，在 Gazebo GUI 中查看传感器朝向 / 位置。

**可替换点**：加传感器时须同步两份 xacro（否则诊断副本缺传感器）；朝向稳定后可直接用正式模型可视化并删除诊断副本。

## 七、已知限制与注意事项

- 改模型参数流程：改 `config/*.yaml` → `xacro_display.launch.py` 预览；包内无落盘生成 URDF 的命令（launch 只写 /tmp）。
- xacro 中 `base_footprint` 虚拟连接被注释，TF 根帧为 `Link_Base`（rviz 固定帧同）。
- WSL 下 Gazebo 显示需软渲染（launch 已注入 `LIBGL_ALWAYS_SOFTWARE=1`），模型 / 控制器加载慢需耐心等待（30-60s）。

## 八、开发与扩展

本包的扩展性设计核心是：**包结构约定 + 公共管道 + 配置头单一来源**——加传感器、改限位、改运动学都收敛在资产侧，消费方经 include 自动引用。

### 稳定契约（扩展的基础）

- **包结构约定**（urdf / config / meshes / worlds / rviz / maps）：资产按类型分目录，消费方与测试按固定路径取资产——新增资产类型按约定落位即被现有流程覆盖；
- **xacro → URDF 公共管道**（`xacro_utils.py`）：展示与仿真层共用同一生成路径，URDF 一致性由单点保证——仿真层经 `transforms` 注入方案差异，不改管道本身；
- **C++ 配置头为全项目单一来源**：`joint_config.hpp` / `sensor_topics.hpp` / `chassis_kinematics.hpp` 被算法层 / 控制层 / 仿真层 / 感知层编译期 include——改动即全局生效，扩展基于"改一处、全层跟随"，代价是改后须重编消费方。

### 扩展设计点

| 扩展目标 | 接入方式 | 触碰范围 |
|---------|---------|---------|
| 加传感器 | `sensors.yaml` + `sensor_topics.hpp` 规格表（+ 诊断副本 xacro） | 感知层按规格表自动创建接收节点；新传感器须属于既有 5 类之一 |
| 改关节限位 / 分组 | `joint_config.hpp`（`kJointGroups` / `jointLimitFor`） | 算法 / 控制 / 仿真 / 感知层均 include，改后重编；先对照 `limits.yaml` 语境 |
| 改底盘运动学 | `chassis_kinematics.hpp` | 转译层三模式 + 感知层轮式里程计共用，改后重编 |
| 改模型几何 / 换 world | `config/*.yaml` / `meshes/` / `worlds/` | 预览用 `xacro_display.launch.py`；launch 只生成 /tmp URDF |

### 验证

本包的验证由 `ylr1d_test` 包承担：

- **Tier1 `desc` 测试**（静态，无需 Gazebo）：`bash src/ylr1d_test/scripts/run_tests.sh --tests desc`——资产完整性（经公共管道生成 URDF、30 受控关节名齐全、关键限位与 `limits.yaml` 一致）与传感器配置（5 个 ray + imu 插件与 `sensors.yaml` 一致）；
- **闭环验证**：经 `bringup_control` 完整闭环（模型资产被仿真层加载、30 关节进入控制链路）。
