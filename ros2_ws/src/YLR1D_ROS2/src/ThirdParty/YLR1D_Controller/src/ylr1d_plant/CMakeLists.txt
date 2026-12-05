cmake_minimum_required(VERSION 3.8)
project(ylr1d_plant)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(ylr1d_description REQUIRED)

# 定位工作空间 ThirdParty（Eigen vendored，仅构建期使用，不导出）——
# ylr1d_description export 的 BUILD_INTERFACE 在 install 后不保留，消费方需自行 include（陷阱 14 变体）。
set(YLR1D_THIRD_PARTY "${CMAKE_CURRENT_SOURCE_DIR}/../../ThirdParty/Eigen")

# ── 物理层仿真组件（composition 捆绑用）：plant_sim 持 5 组 SimPlant ──
# 数据流：控制层加速度 /plant/<组>/cmd → 采样保持 → 100Hz 逐组 SimPlant 积分
#   → *_controller/commands → Gazebo。初始化源 = /perception/sensors/joint_states
#   （感知层 joint_state_receiver 清洗后的全量关节状态）。
# 限位单一来源 = ylr1d_description/config/joint_config.hpp（jointLimitFor/jointGroupFor，
# inline header-only），经 ament_target_dependencies 传递 include。
add_library(plant_sim_component SHARED
  src/sim/plant_sim_component.cpp
  src/sim/sim_plant.cpp
)
target_include_directories(plant_sim_component PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${YLR1D_THIRD_PARTY}>)
ament_target_dependencies(plant_sim_component
  "rclcpp" "rclcpp_components" "sensor_msgs" "std_msgs" "ylr1d_description")
target_compile_features(plant_sim_component PUBLIC cxx_std_17)
install(TARGETS plant_sim_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

# 组件注册：手写 ament index（rclcpp_components 资源），等价于 rclcpp_components_register_node
# 但不生成单节点容器 EXECUTABLE。index 内容 = "<Class>;<library_path>" 行。
set(PLANT_COMPONENTS_INDEX
"ylr1d_plant::PlantSim;lib/libplant_sim_component.so")
ament_index_register_resource("rclcpp_components" CONTENT "${PLANT_COMPONENTS_INDEX}")

install(DIRECTORY
  config
  launch
  DESTINATION share/${PROJECT_NAME}/
  PATTERN "__pycache__" EXCLUDE PATTERN "*.pyc" EXCLUDE)


install(FILES
  package.xml
  DESTINATION share/${PROJECT_NAME}/)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
