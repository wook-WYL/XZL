cmake_minimum_required(VERSION 3.8)
project(ylr1d_perception)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)          # 高级感知 C1 里程计输出
find_package(builtin_interfaces REQUIRED)
find_package(ylr1d_description REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(message_filters REQUIRED)   # 分发层 D1 同步（Humble 4.3.14 系统库）

# ── 感知层内建消息 ──
# 关节状态估计输出（含加速度，JointState 装不下）。后续控制层反馈消息与之对齐
# （接口重构方案：反馈话题/消息统一走感知层输出）。
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/JointGroupEstimate.msg"
  "msg/JointStateEstimate.msg"
  DEPENDENCIES builtin_interfaces std_msgs
)

# ── 传感器接收层：5 类消息节点 + health 聚合 ──
# 统一框架 SensorReceiverNode<MsgT>（一节点一种消息类型，接收线程→预处理线程，
# 恒等转发到内部 /perception_self/sensors/*（对外 /perception/sensors/* 由分发层
# sensor_dispatch 发布）+ 健康片段 /perception_self/health/<节点名>），
# 模板在 include/ylr1d_perception/receive/sensor_receiver.hpp；各节点 cpp 仅含 main。
function(ylr1d_add_receiver exe src)
  add_executable(${exe} ${src})
  target_include_directories(${exe} PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)
  ament_target_dependencies(${exe} "rclcpp" "sensor_msgs" "std_msgs" "ylr1d_description")
  target_compile_features(${exe} PUBLIC cxx_std_17)
  install(TARGETS ${exe} DESTINATION lib/${PROJECT_NAME})
endfunction()

ylr1d_add_receiver(image_receiver src/receive/image_receiver.cpp)
ylr1d_add_receiver(camera_info_receiver src/receive/camera_info_receiver.cpp)
ylr1d_add_receiver(point_cloud_receiver src/receive/point_cloud_receiver.cpp)
ylr1d_add_receiver(laser_scan_receiver src/receive/laser_scan_receiver.cpp)
ylr1d_add_receiver(imu_receiver src/receive/imu_receiver.cpp)
# health 聚合：订阅各接收节点 /perception_self/health/<节点名>，合并发布 /perception/health。
ylr1d_add_receiver(health_aggregator src/receive/health_aggregator.cpp)

# ── joint_state_receiver：接收层关节状态清洗 ──
# 订阅 /joint_states（ros2_control joint_state_broadcaster 输出），等长校验 + NaN→0 清洗
# + 断流告警，发布全量干净关节状态到内部 /perception_self/sensors/joint_states
# （对外 /perception/sensors/joint_states 由分发层发布，与 27 路转发命名统一）。
add_executable(joint_state_receiver
  src/receive/joint_state_receiver.cpp
)
target_include_directories(joint_state_receiver PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(joint_state_receiver
  "rclcpp" "sensor_msgs" "std_msgs" "ylr1d_description")
target_compile_features(joint_state_receiver PUBLIC cxx_std_17)
install(TARGETS joint_state_receiver DESTINATION lib/${PROJECT_NAME})

# ── joint_state_estimator：TD 估关节速度/加速度，发布 5 组位置/速度/加速度 ──
# 组定义取 ylr1d_description joint_config.hpp（kJointGroups，inline header-only），链接命名空间
# target 传递 include（陷阱 14）。
add_executable(joint_state_estimator
  src/advanced/joint_state_estimator.cpp
)
target_include_directories(joint_state_estimator PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
rosidl_get_typesupport_target(perception_ts_jse ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(joint_state_estimator ${perception_ts_jse})
ament_target_dependencies(joint_state_estimator
  "rclcpp" "sensor_msgs" "std_msgs" "ylr1d_description")
target_compile_features(joint_state_estimator PUBLIC cxx_std_17)
install(TARGETS joint_state_estimator DESTINATION lib/${PROJECT_NAME})

# ── 高级感知：C1 轮式里程计 ──
# 订阅感知层清洗后的关节状态（/perception_self/sensors/joint_states，100Hz），取底座
# steering（位置）+ wheels（速度）8 关节，按超定最小二乘解车体 (Vx, Vy, ω)，发布
# nav_msgs/Odometry 到 /perception_self/odometry。参数单一来源 ylr1d_description
# chassis_kinematics.hpp（轮半径/轮位/轮距）。
add_executable(wheel_odometry
  src/advanced/wheel_odometry.cpp
)
target_include_directories(wheel_odometry PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(wheel_odometry
  "rclcpp" "sensor_msgs" "nav_msgs" "ylr1d_description")
target_compile_features(wheel_odometry PUBLIC cxx_std_17)
install(TARGETS wheel_odometry DESTINATION lib/${PROJECT_NAME})

# ── 分发层（骨架 + 同步器单元）──
# 分发层 = 感知层统一对外出口：接收层/estimator 输出在内部 /perception_self/，
# 下游消费的 /perception/* 由本层发布。架构 = DispatchNodeBase（多线程骨架，每个
# SyncUnit 一个独立线程，对齐下游层级）+ SyncUnit<MsgT>（同步器单元，订阅→同步→
# 处理→输出，对齐下游模块）。实例：sensor_dispatch（所有直通出口）+
# control_feedback_guard（估计核查）。框架在 include/ylr1d_perception/dispatch/，
# 实例 cpp 仅含 main。
function(ylr1d_add_dispatch exe src)
  add_executable(${exe} ${src})
  target_include_directories(${exe} PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)
  # B4：分发层含 nav_msgs（sensor_dispatch 里程计出口 /perception/odometry）。
  ament_target_dependencies(${exe}
    "rclcpp" "message_filters" "sensor_msgs" "std_msgs" "nav_msgs" "ylr1d_description")
  target_compile_features(${exe} PUBLIC cxx_std_17)
  install(TARGETS ${exe} DESTINATION lib/${PROJECT_NAME})
endfunction()

# 控制层反馈链路守卫：订阅内部估计，D3 核查后发布对外 /perception/joint_state。
# 消费自建 msg（JointStateEstimate），用 rosidl_get_typesupport_target 链接（陷阱 21）。
ylr1d_add_dispatch(control_feedback_guard src/dispatch/control_feedback_guard.cpp)
rosidl_get_typesupport_target(perception_ts_guard ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(control_feedback_guard ${perception_ts_guard})
# 直通出口：27 路传感器恒等转发 + 关节全量/5 组分话题（raw，不含 TD 估计；
# 含原 joint_states_exit 的全量出口）。
ylr1d_add_dispatch(sensor_dispatch src/dispatch/sensor_dispatch.cpp)
# D1 同步路径框架级自测（验证 LatestTimeSync 同步框架可用）。
ylr1d_add_dispatch(dispatch_sync_smoke src/dispatch/dispatch_sync_smoke.cpp)

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME}/ PATTERN "__pycache__" EXCLUDE PATTERN "*.pyc" EXCLUDE)   # config/ 含 ekf.yaml / amcl.yaml（P1 定位）
# 导出 include（config/sensor_topics.hpp 等）供 HMI 等消费方引用，与 msg 一起经
# ament_target_dependencies(... "ylr1d_perception") 传入。
install(DIRECTORY include/ DESTINATION include)  # 带斜杠：拷内容而非目录本身，避免 include/include 嵌套
ament_export_include_directories(include)

ament_export_dependencies(rosidl_default_runtime)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
