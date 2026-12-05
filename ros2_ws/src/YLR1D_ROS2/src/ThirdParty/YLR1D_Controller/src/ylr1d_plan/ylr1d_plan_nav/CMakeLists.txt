cmake_minimum_required(VERSION 3.8)
project(ylr1d_plan_nav)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(ylr1d_translate REQUIRED)

add_executable(cmd_vel_bridge src/cmd_vel_bridge.cpp src/command_converter.cpp)
target_include_directories(cmd_vel_bridge PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(cmd_vel_bridge PUBLIC c_std_99 cxx_std_17)
ament_target_dependencies(cmd_vel_bridge
  "rclcpp" "rclcpp_action" "geometry_msgs" "ylr1d_translate")

install(TARGETS cmd_vel_bridge DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME}/ PATTERN "__pycache__" EXCLUDE PATTERN "*.pyc" EXCLUDE)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
