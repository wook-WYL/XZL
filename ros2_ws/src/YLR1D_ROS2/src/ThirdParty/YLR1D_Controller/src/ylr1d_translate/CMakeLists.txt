cmake_minimum_required(VERSION 3.8)
project(ylr1d_translate)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(ylr1d_description REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# ── action 接口 ─────────────────────────────────────────
rosidl_generate_interfaces(${PROJECT_NAME}
  "action/ChassisMove.action"
  "action/ArmMove.action"
  "action/GripperMove.action"
)

# ── translate_server 节点 ──────────────────────────────
add_executable(translate_server
  src/translate_node.cpp
  src/main.cpp
)
target_include_directories(translate_server PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(translate_server
  "rclcpp" "rclcpp_action" "std_msgs" "sensor_msgs" "ylr1d_description")
# 链接 rosidl 生成的 action 接口库（提供生成的头文件与类型支持）
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(translate_server "${cpp_typesupport_target}")

install(TARGETS translate_server
  DESTINATION lib/${PROJECT_NAME})

# ── 组件库（composition 捆绑用）：translate_server 注册为 rclcpp_components 组件 ──
# 源文件 = src/translate_node.cpp（实现）+ src/components/translate_node_component.cpp
# （注册宏）。节点名 hardcode（translate_server，构造函数），与独立可执行一致，容器内
# 无需指定 name。独立可执行 translate_server 不链接本库，main（src/main.cpp）不变。
add_library(translate_server_component SHARED
  src/components/translate_node_component.cpp
  src/translate_node.cpp
)
target_include_directories(translate_server_component PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(translate_server_component
  "rclcpp" "rclcpp_action" "rclcpp_components" "std_msgs" "sensor_msgs" "ylr1d_description")
# 链接 rosidl 生成的 action 接口库（提供生成的头文件与类型支持）
rosidl_get_typesupport_target(cpp_typesupport_comp ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(translate_server_component "${cpp_typesupport_comp}")

# 组件注册：手写 ament index（rclcpp_components 资源），等价于 rclcpp_components_register_node
# 但不生成单节点容器 EXECUTABLE（独立可执行 translate_server 保留，避免重复）。
# index 内容 = "<Class>;<library_path>" 行，container 按 plugin 名查库再 class_loader 加载。
set(TRANSLATE_COMPONENTS_INDEX
"ylr1d_translate::TranslateNode;lib/libtranslate_server_component.so")
ament_index_register_resource("rclcpp_components" CONTENT "${TRANSLATE_COMPONENTS_INDEX}")

# 组件库单独装到 lib/（与索引 rclcpp_components 里 "lib/libtranslate_server_component.so" 一致）
install(TARGETS translate_server_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}/
  PATTERN "__pycache__" EXCLUDE PATTERN "*.pyc" EXCLUDE)


if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
