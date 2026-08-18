cmake_minimum_required(VERSION 3.13)

project(hik_camera_capture)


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




get_filename_component(
    WORKSPACE_ROOT
    "${CMAKE_CURRENT_SOURCE_DIR}/.."
    ABSOLUTE
)


message(
    STATUS
    "WORKSPACE_ROOT = ${WORKSPACE_ROOT}"
)


# ============================================================
# 创建bin目录
#
# 如果：
#
# MVS_ROS2_DRIVER/bin
#
# 不存在，则自动创建。
#
# 如果已经存在，不会报错。
# ============================================================

file(
    MAKE_DIRECTORY
    "${WORKSPACE_ROOT}/bin"
)


# ============================================================
# 设置可执行文件输出目录
#
# 编译完成后生成：
#
# MVS_ROS2_DRIVER/bin/hik_camera_capture
# ============================================================

set(
    CMAKE_RUNTIME_OUTPUT_DIRECTORY
    "${WORKSPACE_ROOT}/bin"
)


# ============================================================
# OpenCV
#
# 当前主要用于：
#
# cv::FileStorage
#
# 读取YAML参数文件
# ============================================================

find_package(
    OpenCV
    REQUIRED
)


# ============================================================
# 生成可执行文件
# ============================================================

add_executable(
    hik_camera_capture

    src/hik_camera_node.cpp
)


# ============================================================
# 头文件路径
#
# include/tcpdump_capture.hpp
#
# hikSDK/include/MvCameraControl.h
# ============================================================

target_include_directories(
    hik_camera_capture

    PRIVATE

    ${CMAKE_CURRENT_SOURCE_DIR}/include

    ${CMAKE_CURRENT_SOURCE_DIR}/hikSDK/include

    ${OpenCV_INCLUDE_DIRS}
)


# ============================================================
# 海康SDK库目录
# ============================================================

if(
    CMAKE_SYSTEM_PROCESSOR
    MATCHES
    "x86_64"
)

    message(
        STATUS
        "Build for x86_64"
    )


    target_link_directories(
        hik_camera_capture

        PRIVATE

        ${CMAKE_CURRENT_SOURCE_DIR}/hikSDK/lib/amd64
    )


elseif(
    CMAKE_SYSTEM_PROCESSOR
    MATCHES
    "aarch64"
)

    message(
        STATUS
        "Build for aarch64"
    )


    target_link_directories(
        hik_camera_capture

        PRIVATE

        ${CMAKE_CURRENT_SOURCE_DIR}/hikSDK/lib/arm64
    )


else()

    message(
        FATAL_ERROR

        "Unsupported architecture: ${CMAKE_SYSTEM_PROCESSOR}"
    )

endif()


# ============================================================
# 链接海康SDK + OpenCV
# ============================================================

target_link_libraries(
    hik_camera_capture

    FormatConversion
    MediaProcess
    MvCameraControl
    MVRender
    MvUsb3vTL

    ${OpenCV_LIBS}
)


# ============================================================
# 向C++代码传递路径宏
#
# CMAKE_CURRENT_SOURCE_DIR:
#
#   /xxx/MVS_ROS2_DRIVER/src
#
#
# WORKSPACE_ROOT:
#
#   /xxx/MVS_ROS2_DRIVER
#
#
# C++里面可以直接：
#
# std::filesystem::path(WORKSPACE_ROOT)
# ============================================================

target_compile_definitions(
    hik_camera_capture

    PRIVATE

    CMAKE_CURRENT_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"

    WORKSPACE_ROOT="${WORKSPACE_ROOT}"
)