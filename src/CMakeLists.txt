cmake_minimum_required(VERSION 3.13)

project(hik_camera_capture)

# ============================================================
# C++17
# ============================================================
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_compile_options(
    -Wall
    -Wextra
)

# ============================================================
# 工作空间根目录
# 当前 CMakeLists.txt 假设位于：
#   MVS_ROS2_DRIVER/src/CMakeLists.txt
# 因此 WORKSPACE_ROOT 为：
#   MVS_ROS2_DRIVER
# ============================================================
get_filename_component(
    WORKSPACE_ROOT
    "${CMAKE_CURRENT_SOURCE_DIR}/.."
    ABSOLUTE
)

message(STATUS "WORKSPACE_ROOT = ${WORKSPACE_ROOT}")

# ============================================================
# 可执行文件统一输出到：
#   MVS_ROS2_DRIVER/bin
# ============================================================
file(MAKE_DIRECTORY "${WORKSPACE_ROOT}/bin")
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${WORKSPACE_ROOT}/bin")

# ============================================================
# OpenCV
# 仅 hik_camera_capture 使用
# ============================================================
find_package(OpenCV REQUIRED)

# ============================================================
# libpcap
# 仅 pcap_image_sync 使用
# ============================================================
find_path(
    PCAP_INCLUDE_DIR
    NAMES pcap.h
)

find_library(
    PCAP_LIBRARY
    NAMES pcap
)

if(NOT PCAP_INCLUDE_DIR OR NOT PCAP_LIBRARY)
    message(FATAL_ERROR
        "libpcap not found. Please install it with: sudo apt install libpcap-dev"
    )
endif()

message(STATUS "PCAP_INCLUDE_DIR = ${PCAP_INCLUDE_DIR}")
message(STATUS "PCAP_LIBRARY     = ${PCAP_LIBRARY}")

# ============================================================
# 1. 海康相机采集程序
# ============================================================
add_executable(
    hik_camera_capture
    src/hik_camera_node.cpp
)

target_include_directories(
    hik_camera_capture
    PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/hikSDK/include
    ${OpenCV_INCLUDE_DIRS}
)

# ============================================================
# 海康 SDK 库目录
# ============================================================
if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|AMD64")

    message(STATUS "Build hik_camera_capture for x86_64")

    target_link_directories(
        hik_camera_capture
        PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/hikSDK/lib/amd64
    )

elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")

    message(STATUS "Build hik_camera_capture for aarch64")

    target_link_directories(
        hik_camera_capture
        PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/hikSDK/lib/arm64
    )

else()

    message(FATAL_ERROR
        "Unsupported architecture: ${CMAKE_SYSTEM_PROCESSOR}"
    )

endif()

# ============================================================
# 海康相机程序链接库
# ============================================================
target_link_libraries(
    hik_camera_capture
    PRIVATE
    FormatConversion
    MediaProcess
    MvCameraControl
    MVRender
    MvUsb3vTL
    ${OpenCV_LIBS}
)


add_executable(
    pcap_image_sync

    src/sync.cpp
    src/sync_io.cpp
)

target_include_directories(
    pcap_image_sync
    PRIVATE

    # sync_io.h / udp_convert.h 在 include/ 时
    ${CMAKE_CURRENT_SOURCE_DIR}/include

    ${PCAP_INCLUDE_DIR}

    ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(
    pcap_image_sync
    PRIVATE
    ${PCAP_LIBRARY}
    ${OpenCV_LIBS}
)

target_compile_definitions(
    pcap_image_sync

    PRIVATE

    CMAKE_CURRENT_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
    WORKSPACE_ROOT="${WORKSPACE_ROOT}"
)

# ============================================================
# 向 C++ 传递工程路径宏
# 两个程序都可以使用：
#   CMAKE_CURRENT_SOURCE_DIR
#   WORKSPACE_ROOT
# ============================================================
target_compile_definitions(
    hik_camera_capture
    PRIVATE
    CMAKE_CURRENT_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
    WORKSPACE_ROOT="${WORKSPACE_ROOT}"
)

target_compile_definitions(
    pcap_image_sync
    PRIVATE
    CMAKE_CURRENT_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
    WORKSPACE_ROOT="${WORKSPACE_ROOT}"
)
