cmake_minimum_required(VERSION 3.5)
project(hik_camera)

set(CMAKE_CXX_STANDARD 14)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Wno-unused-parameter)
endif()

# 1. 查找依赖包
find_package(ament_cmake REQUIRED)
find_package(OpenCV REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED) # 新增
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(camera_info_manager REQUIRED)

# 2. 设置海康 SDK 库路径
if(CMAKE_HOST_SYSTEM_PROCESSOR MATCHES "aarch64")
  set(MVS_LIB_DIR ${PROJECT_SOURCE_DIR}/hikSDK/lib/arm64)
elseif(CMAKE_HOST_SYSTEM_PROCESSOR MATCHES "x86_64")
  set(MVS_LIB_DIR ${PROJECT_SOURCE_DIR}/hikSDK/lib/amd64)
else()
  set(MVS_LIB_DIR ${PROJECT_SOURCE_DIR}/hikSDK/lib/amd64)
endif()

# 3. 包含头文件路径
include_directories(
    ${OpenCV_INCLUDE_DIRS}
    ${PROJECT_SOURCE_DIR}/hikSDK/include
)

# 4. 创建可执行文件
add_executable(hik_camera src/grab__trigger.cpp)
# add_executable(mvs_test src/test.cpp)

# 5. 添加 ROS 2 依赖
ament_target_dependencies(hik_camera 
    rclcpp 
    cv_bridge 
    image_transport # 新增
    sensor_msgs 
    std_msgs
    camera_info_manager
)
# ament_target_dependencies(mvs_test
#     rclcpp
#     cv_bridge
#     image_transport
#     sensor_msgs
#     std_msgs
#     camera_info_manager
# )

# 6. 链接海康 SDK 动态库
# 显式链接 MvCameraControl 库
target_link_libraries(hik_camera
    ${MVS_LIB_DIR}/libMvCameraControl.so
    ${OpenCV_LIBS}
)
# target_link_libraries(mvs_test
#     ${MVS_LIB_DIR}/libMvCameraControl.so
#     ${OpenCV_LIBS}
# )


# 7. 安装设置
install(TARGETS
  hik_camera
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

# install(TARGETS
#   mvs_test
#   DESTINATION lib/${PROJECT_NAME}
# )


ament_package()