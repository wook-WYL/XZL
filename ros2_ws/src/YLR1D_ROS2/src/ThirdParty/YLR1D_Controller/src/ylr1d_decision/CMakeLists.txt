cmake_minimum_required(VERSION 3.8)
project(ylr1d_decision)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(ylr1d_plan_moveit REQUIRED)
find_package(behaviortree_cpp_v3 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)

# 接口包：4 个 action（顶层 Mission / 顶层→中层 RunTask / 中层→下层 PlanNavigate、PlanMoveIt）
rosidl_generate_interfaces(${PROJECT_NAME}
  "action/Mission.action"
  "action/RunTask.action"
  "action/PlanNavigate.action"
  "action/PlanMoveIt.action"
  DEPENDENCIES geometry_msgs
)

# ── 下层 plan_client（双轨）──
add_library(plan_client_component SHARED
  src/components/plan_client_component.cpp
  src/plan_client.cpp)
target_include_directories(plan_client_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(plan_client_component PUBLIC c_std_99 cxx_std_17)
ament_target_dependencies(plan_client_component
  "rclcpp" "rclcpp_action" "rclcpp_components" "geometry_msgs" "std_msgs" "nav2_msgs" "ylr1d_plan_moveit")
rosidl_get_typesupport_target(plan_client_component_msg_ts ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(plan_client_component ${plan_client_component_msg_ts})
rclcpp_components_register_nodes(plan_client_component "ylr1d_decision::PlanClient")

add_executable(plan_client
  src/plan_client_node.cpp
  src/plan_client.cpp)
target_include_directories(plan_client PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(plan_client PUBLIC c_std_99 cxx_std_17)
ament_target_dependencies(plan_client
  "rclcpp" "rclcpp_action" "geometry_msgs" "std_msgs" "nav2_msgs" "ylr1d_plan_moveit")
rosidl_get_typesupport_target(plan_client_msg_ts ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(plan_client ${plan_client_msg_ts})

# ── 中层 decision（通用 BT 引擎，双轨）──
add_library(decision_component SHARED
  src/components/decision_component.cpp
  src/decision_node.cpp
  src/bt_nodes.cpp)
target_include_directories(decision_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(decision_component PUBLIC c_std_99 cxx_std_17)
ament_target_dependencies(decision_component
  "rclcpp" "rclcpp_action" "rclcpp_components" "geometry_msgs" "std_msgs"
  "behaviortree_cpp_v3" "tf2_ros" "tf2_geometry_msgs" "ament_index_cpp")
rosidl_get_typesupport_target(decision_component_msg_ts ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(decision_component ${decision_component_msg_ts})
rclcpp_components_register_nodes(decision_component "ylr1d_decision::DecisionNode")

add_executable(decision
  src/decision_node_main.cpp
  src/decision_node.cpp
  src/bt_nodes.cpp)
target_include_directories(decision PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(decision PUBLIC c_std_99 cxx_std_17)
ament_target_dependencies(decision
  "rclcpp" "rclcpp_action" "geometry_msgs" "std_msgs"
  "behaviortree_cpp_v3" "tf2_ros" "tf2_geometry_msgs" "ament_index_cpp")
rosidl_get_typesupport_target(decision_msg_ts ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(decision ${decision_msg_ts})

# ── 顶层 mission_server（双轨）──
add_library(mission_server_component SHARED
  src/components/mission_server_component.cpp
  src/mission_server.cpp)
target_include_directories(mission_server_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(mission_server_component PUBLIC c_std_99 cxx_std_17)
ament_target_dependencies(mission_server_component
  "rclcpp" "rclcpp_action" "rclcpp_components" "geometry_msgs")
rosidl_get_typesupport_target(mission_server_component_msg_ts ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(mission_server_component ${mission_server_component_msg_ts})
rclcpp_components_register_nodes(mission_server_component "ylr1d_decision::MissionServer")

add_executable(mission_server
  src/mission_server_main.cpp
  src/mission_server.cpp)
target_include_directories(mission_server PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(mission_server PUBLIC c_std_99 cxx_std_17)
ament_target_dependencies(mission_server
  "rclcpp" "rclcpp_action" "geometry_msgs")
rosidl_get_typesupport_target(mission_server_msg_ts ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(mission_server ${mission_server_msg_ts})

install(TARGETS plan_client decision mission_server DESTINATION lib/${PROJECT_NAME})
install(TARGETS plan_client_component decision_component mission_server_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch bt_xml DESTINATION share/${PROJECT_NAME}/
  PATTERN "__pycache__" EXCLUDE PATTERN "*.pyc" EXCLUDE)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()