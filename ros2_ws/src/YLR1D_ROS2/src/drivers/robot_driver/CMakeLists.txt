cmake_minimum_required(VERSION 3.8)
project(robot_driver)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(robot_interfaces REQUIRED)
find_package(ylr1d_translate REQUIRED)

# SDK（复用 robot_package 内的 SDK 副本；真机侧 SDK 封装层仍在 robot_package）
# 架构自适应（2026-12-05）：与 robot_package 相同的选择逻辑——
# 优先 External_lib 中按架构分目录的 SDK（linux_x64 / linux_aarch64），
# 否则回退到 robot_package 内的副本（历史副本只含 linux_x64）。
if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
  set(_sdk_arch "linux_aarch64")
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|amd64")
  set(_sdk_arch "linux_x64")
else()
  set(_sdk_arch "")
endif()

set(SDK_ROOT "${PROJECT_SOURCE_DIR}/../robot_package/RobotConSys_SDK")
set(_external_sdk "${PROJECT_SOURCE_DIR}/../../../External_lib/RobotConSys_SDK")
if(DEFINED YLR1D_SDK_ROOT AND EXISTS "${YLR1D_SDK_ROOT}/include")
  set(SDK_ROOT "${YLR1D_SDK_ROOT}")
elseif(_sdk_arch AND EXISTS "${_external_sdk}/lib/${_sdk_arch}" AND EXISTS "${_external_sdk}/include")
  set(SDK_ROOT "${_external_sdk}")
endif()

set(SDK_LIB_DIR ${SDK_ROOT}/lib)
if(_sdk_arch AND EXISTS "${SDK_ROOT}/lib/${_sdk_arch}")
  set(SDK_LIB_DIR "${SDK_ROOT}/lib/${_sdk_arch}")
endif()
message(STATUS "robot_driver: SDK_ROOT=${SDK_ROOT} SDK_LIB_DIR=${SDK_LIB_DIR}（架构 ${_sdk_arch}）")
include_directories(
    ${SDK_ROOT}/include
    ${SDK_ROOT}/include/3rdLib
    ${SDK_ROOT}/include/SystemLayer
    ${SDK_ROOT}/include/DeviceLayer
    ${SDK_ROOT}/include/RobSoft
    ${SDK_ROOT}/include/RobotConSys
    ${SDK_ROOT}/include/RobotInterpreter
)
link_directories(${SDK_LIB_DIR})

find_library(SYSTEMLAYER_LIB NAMES "libSystemLayer.so" PATHS ${SDK_LIB_DIR} REQUIRED)
find_library(ROBSOFT_LIB NAMES "libRobSoft.so" PATHS ${SDK_LIB_DIR} REQUIRED)

# 驱动节点：3 action（复用 ylr1d_translate 类型）+ SDK 直调 + /sensors/*_raw + /health
add_executable(robot_driver src/robot_driver.cpp)
target_include_directories(robot_driver PRIVATE include)
ament_target_dependencies(robot_driver rclcpp rclcpp_action std_msgs robot_interfaces ylr1d_translate)
target_link_libraries(robot_driver ${SYSTEMLAYER_LIB} ${ROBSOFT_LIB} pthread dl rt)
set_target_properties(robot_driver PROPERTIES
    INSTALL_RPATH "\$ORIGIN/../lib"
    BUILD_RPATH "${SDK_LIB_DIR}"
)
install(TARGETS robot_driver DESTINATION lib/${PROJECT_NAME})

# SDK 运行库随包安装（与 robot_package 同款，保证 $ORIGIN/../lib 命中）
install(FILES
    "${SDK_LIB_DIR}/libRobotConSys_Client.so"
    "${SDK_LIB_DIR}/libCamDev_Client.so"
    "${SDK_LIB_DIR}/libTCPConDev_Client.so"
    "${SDK_LIB_DIR}/libmodbus.so"
    "${SDK_LIB_DIR}/libmodbus.so.5"
    "${SDK_LIB_DIR}/libmodbus.so.5.1.0"
    "${SDK_LIB_DIR}/libRobSoft.so"
    "${SDK_LIB_DIR}/libSystemLayer.so"
    DESTINATION lib)

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()