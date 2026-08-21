# hik_camera: 海康威视 MVS 相机 和 mid360 雷达 数据采集驱动

本项目是一个基于的海康威视工业相机驱动sdk程序，它提供了图像原始数据raw和lidar的pcap采集。


## 安装与编译

    mkdir build && cd build
    cmake ../src/  && make -j3

   ## 配置说明

项目主要涉及两个配置文件，位于 `config/` 目录下：

1.  **`params_2.yaml`**：包含相机驱动的核心配置。

    - `TriggerEnable`: 0是连续采集，1是外部触发

    - `serial_number`: 指定相机的序列号（留空则打开搜索到的第一个相机）。

    - `PixelFormat`: 图像数据采集的原始数据格式。

    - `TcpdumpInterface`: 采集的雷达数据网口。

    - `TcpdumpPcapPath`: lidar数据的保存路径，是当前工作空间下的相对路径。

    - `TcpdumpPcapName`: pcap数据名称。
    
    - `CameraRawSavePath`: 图像原始数据保存路径，当前工作空间下的相对路径。 

    - `CameraRawFileName`: 图像数据保存名称。

    - `CameraFrameInfoName`: 图像数据保存帧索引文件名称。

    - `CameraFlushEveryNFrames`: 缓存采集图像多少帧开始写入。

    - 相机参数（Exposure, Gain, Gamma 等）。

2.  **`config.yaml`**：标准的 ROS 相机标定文件，包含相机矩阵 (K) 和畸变系数 (D)。

## 运行方式

bin/hik_camera_capture

## 注意事项

如果执行出现MV_CC_EnumDevices ret = 0x80000006可能是没有找到调用当前工作空间下相机的sdk；

sudo apt update
sudo apt install patchelf

cd 工作空间
patchelf --set-rpath '$ORIGIN' src/hikSDK/lib/arm64/libMvCameraControl.so

