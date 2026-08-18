cmake_minimum_required(VERSION 3.13)

project(hik_camera)


# ============================================================
# C++17
#
# std::filesystem需要C++17
# ============================================================

set(CMAKE_CXX_STANDARD 17)

set(CMAKE_CXX_STANDARD_REQUIRED ON)


# ============================================================
# 编译警告
# ============================================================

add_compile_options(
  -Wall
  -Wextra
)


# ============================================================
# ROS2 package构建系统
#
# 程序本身不使用ROS，
# 但仍然保留为ament package，
# 因此仍可通过ros2 launch启动。
# ============================================================

find_package(
  ament_cmake
  REQUIRED
)


# ============================================================
# OpenCV
#
# 现在只使用：
#
# cv::FileStorage
#
# 读取YAML。
# ============================================================

find_package(
  OpenCV
  REQUIRED
)


# ============================================================
# executable
# ============================================================

add_executable(
  ${PROJECT_NAME}_node

  src/hik_camera_node.cpp
)


# ============================================================
# include
#
# include/tcpdump_capture.hpp
#
# hikSDK/include/MvCameraControl.h
# ============================================================

target_include_directories(
  ${PROJECT_NAME}_node

  PRIVATE

  ${CMAKE_CURRENT_SOURCE_DIR}/include

  ${CMAKE_CURRENT_SOURCE_DIR}/hikSDK/include

  ${OpenCV_INCLUDE_DIRS}
)


# ============================================================
# Hikvision SDK
# ============================================================

if(
  CMAKE_SYSTEM_PROCESSOR
  MATCHES
  "x86_64"
)

  target_link_directories(
    ${PROJECT_NAME}_node

    PRIVATE

    ${CMAKE_CURRENT_SOURCE_DIR}/hikSDK/lib/amd64
  )


  install(
    DIRECTORY
      hikSDK/lib/amd64/

    DESTINATION
      lib
  )


elseif(
  CMAKE_SYSTEM_PROCESSOR
  MATCHES
  "aarch64"
)

  target_link_directories(
    ${PROJECT_NAME}_node

    PRIVATE

    ${CMAKE_CURRENT_SOURCE_DIR}/hikSDK/lib/arm64
  )


  install(
    DIRECTORY
      hikSDK/lib/arm64/

    DESTINATION
      lib
  )


else()

  message(
    FATAL_ERROR

    "Unsupported architecture: ${CMAKE_SYSTEM_PROCESSOR}"
  )

endif()


# ============================================================
# link
#
# 不再有：
#
# Threads::Threads
# rclcpp
# cv_bridge
# image_transport
# ============================================================

target_link_libraries(
  ${PROJECT_NAME}_node

  FormatConversion
  MediaProcess
  MvCameraControl
  MVRender
  MvUsb3vTL

  ${OpenCV_LIBS}
)


# ============================================================
# 默认YAML路径使用
#
# CMAKE_CURRENT_SOURCE_DIR
# ============================================================

target_compile_definitions(
  ${PROJECT_NAME}_node

  PRIVATE

  CMAKE_CURRENT_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
)


# ============================================================
# install executable
#
# 保持可通过：
#
# ros2 run hik_camera hik_camera_node
#
# 找到程序。
# ============================================================

install(
  TARGETS
    ${PROJECT_NAME}_node

  DESTINATION
    lib/${PROJECT_NAME}
)


# ============================================================
# config / launch
# ============================================================

install(
  DIRECTORY
    config
    launch

  DESTINATION
    share/${PROJECT_NAME}
)


ament_package()