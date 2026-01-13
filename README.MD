# hik_camera: 海康威视 MVS 相机 ROS 2 驱动

本项目是一个基于 ROS 2 Humble 的海康威视工业相机驱动程序，支持 GigE 和 USB 3.0 接口相机。它提供了图像采集、参数配置（如曝光、增益、白平衡）以及相机内参发布功能。


## 安装与编译

1. **克隆项目到工作空间**：
   mkdir -p ~/ros2_ws/src
   cd ~/ros2_ws/src
   # 将项目放入 src 目录下
   2. **安装 ROS 2 依赖**：
   sudo apt update
   sudo apt install ros-humble-cv-bridge ros-humble-image-transport ros-humble-camera-info-manager
   3. **编译**：
   cd ~/ros2_ws
   colcon build --symlink-install
   ## 配置说明

项目主要涉及两个配置文件，位于 `config/` 目录下：

1.  **`config_path.yaml`**：包含相机驱动的核心配置。
    - `pub_topic`: 图像发布话题。
    - `camera_info_topic`: 相机内参发布话题。
    - `serial_number`: 指定相机的序列号（留空则打开搜索到的第一个相机）。
    - `trigger_enable`: 是否开启硬件触发模式（0 为连续采集，1 为触发模式）。
    - `image_scale`: 图像缩放比例。
    - 相机参数（Exposure, Gain, Gamma 等）。

2.  **`config.yaml`**：标准的 ROS 相机标定文件，包含相机矩阵 (K) 和畸变系数 (D)。

## 运行方式

### 使用 Launch 文件启动（推荐）

Launch 文件会自动加载默认的配置文件：

source install/setup.bash

ros2 launch hik_camera hik_camera.launch.py              ### 自定义配置启动

你可以通过 Launch 参数指定配置文件路径：

ros2 launch hik_camera hik_camera.launch.py config_path:=/path/to/your/config.yaml## 发布的话题

- `/hik_camera/image_raw` (`sensor_msgs/msg/Image`)：原始图像流。

- `/hik_camera/camera_info` (`sensor_msgs/msg/CameraInfo`)：相机内参信息。

## 注意事项

- **共享内存**：如果开启了硬件触发且需要高精度同步，请确保系统中存在 `/dev/shm/timeshare` 共享内存对象。如果不需要此功能，程序会发出警告并退回到系统时间戳。
- **SDK 权限**：若无法识别相机，请检查是否已安装海康 SDK 的 Udev 规则。