cmake_minimum_required(VERSION 3.8)
project(ylr1d_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(ylr1d_algorithm REQUIRED)
find_package(ylr1d_perception REQUIRED)
find_package(ylr1d_description REQUIRED)

# ── chassis_control ──────────────────────────────
add_executable(chassis_control
  src/nodes/chassis_control_node.cpp
  src/groups/group_forwarder.cpp
  src/predictor/model_predictor.cpp
  src/main_chassis.cpp
)
target_include_directories(chassis_control PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
# 算法层接口（srv/ControllerCommand）经 ament_target_dependencies 传 rosidl target
# （陷阱 21：接口 target 走 modern target 分支）；感知层 msg + description config 同经 deps。
ament_target_dependencies(chassis_control
  "rclcpp" "std_msgs" "sensor_msgs" "ylr1d_algorithm" "ylr1d_perception" "ylr1d_description")

# ── arm_control ──────────────────────────────────
add_executable(arm_control
  src/nodes/arm_control_node.cpp
  src/groups/group_forwarder.cpp
  src/predictor/model_predictor.cpp
  src/main_arm.cpp
)
target_include_directories(arm_control PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
ament_target_dependencies(arm_control
  "rclcpp" "std_msgs" "sensor_msgs" "ylr1d_algorithm" "ylr1d_perception" "ylr1d_description")

# ── 组件库（composition 捆绑用）：控制节点注册为 rclcpp_components 组件 ──
# 源文件 = nodes/{arm,chassis}_control_node.cpp（实现）+ components/*_component.cpp（注册宏）
# + groups/group_forwarder.cpp。节点名 hardcode（arm_control / chassis_control），与独立
# 可执行一致，容器内无需指定 name。独立可执行不链接本库，main 不变。
add_library(ylr1d_control_components SHARED
  src/nodes/arm_control_node.cpp
  src/components/arm_control_component.cpp
  src/nodes/chassis_control_node.cpp
  src/components/chassis_control_component.cpp
  src/groups/group_forwarder.cpp
  src/predictor/model_predictor.cpp
)
target_include_directories(ylr1d_control_components PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
ament_target_dependencies(ylr1d_control_components
  "rclcpp" "rclcpp_components" "std_msgs" "sensor_msgs"
  "ylr1d_algorithm" "ylr1d_perception" "ylr1d_description")

# 组件注册：手写 ament index（rclcpp_components 资源），等价于 rclcpp_components_register_node
# 但不生成单节点容器 EXECUTABLE（独立可执行 chassis_control/arm_control 保留）。
set(CTL_COMPONENTS_LIB "lib/libylr1d_control_components.so")
set(CTL_COMPONENTS_INDEX
"ylr1d_control::ArmControlNode;${CTL_COMPONENTS_LIB}
ylr1d_control::ChassisControlNode;${CTL_COMPONENTS_LIB}")
ament_index_register_resource("rclcpp_components" CONTENT "${CTL_COMPONENTS_INDEX}")

install(TARGETS
  chassis_control arm_control
  DESTINATION lib/${PROJECT_NAME})
# 组件库单独装到 lib/（与索引 rclcpp_components 里 "lib/libylr1d_control_components.so" 一致）
install(TARGETS ylr1d_control_components
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}/
  PATTERN "__pycache__" EXCLUDE PATTERN "*.pyc" EXCLUDE)


if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
