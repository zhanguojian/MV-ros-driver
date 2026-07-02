驱动运行后，可以使用 ROS 自带的 camera_calibration 工具进行标定，并将生成的 .yaml 文件路径填入驱动配置中。
相机标定的目的是获取内参（Camera Matrix）和畸变系数（Distortion Coefficients），这对后续的视觉识别和 3D 定位至关重要。


1. 准备工作

● 标定板： 准备一个棋盘格标定板（通常是黑白方格）。
  ○ 你需要知道标定板的横向内角点数、纵向内角点数以及方格的边长（米）。
  ○ 注意： 角点数是“内部交叉点”的数量。例如，一个 
8×118×11的方格纸，内角点通常是 7×107×10

sudo apt update
sudo apt install ros-humble-camera-calibration




2. 启动标定节点

确保你的相机驱动正在运行（即 ros2 topic list 能看到 /image_raw）。
打开一个新终端，运行以下指令（根据你的标定板修改参数）：

ros2 run camera_calibration cameracalibrator \
--size 11x8 \
--square 0.015 \
--ros-args -r image:=/image_raw 

参数说明：
● --size 11x8：表示标定板内角点数量（横向11个点，纵向8个点）。如果一块标定板有 9 行、12 列个方格，那么它的内部交点数为：行数减 1，列数减 1（即 8 行、11 列）。
● --square 0.02：表示每个黑白方格的实际边长，单位是米（例如 20mm 就是 0.02）。
● -r image:=/image_raw：将驱动发布的图像话题重映射到标定工具。





3. 开始标定操作

运行后会弹出一个标定窗口。你会看到图像上出现了彩色线条，表示识别到了角点。
你需要缓慢移动标定板，使窗口右侧的四个进度条（X, Y, Size, Skew）变绿：
● X (Left/Right)： 在镜头内左右移动标定板。
● Y (Top/Bottom)： 在镜头内上下移动标定板。
● Size (Forward/Backward)： 前后移动标定板（改变标定板在画面中的大小）。
● Skew (Tilt)： 倾斜标定板（改变角度）。

技巧：
● 尽量覆盖到镜头的四个角落。
● 动作要慢，防止画面模糊导致角点识别失败。
● 当 CALIBRATE 按钮从灰色变亮时，说明数据足够了






4. 计算并保存结果

● 点击变亮的 CALIBRATE 按钮。界面会卡顿一会儿，这是后台在计算复杂的畸变矩阵。
● 计算完成后，终端会打印出结果。点击 COMMIT。
● 点击 SAVE。
  ○ 标定文件通常会保存到系统的 /tmp/calibrationdata.tar.gz 压缩包里





5. 获取标定后的 YAML 文件

去 /tmp 目录找到压缩包并解压：
cd /tmp
tar -zxvf calibrationdata.tar.gz

● 在解压出的文件夹中，你会找到一个名为 ost.yaml 的文件。这个文件就是你相机的“身份证”。
● 重命名并移动：
建议将其重命名为 camera_info.yaml，并放到你的驱动配置目录下（例如 ~/hik_ws/src/ros2_hik_camera/config/）。

为了让 ROS 节点发布正确的 camera_info（这样 Rviz 里的图像才不会畸变，或者才能进行 3D 视觉），你需要修改驱动的启动参数。
● 打开你的驱动参数文件：~/hik_ws/src/ros2_hik_camera/config/camera_params.yaml。
● 找到 camera_info_url 这一项。

camera_info_url: "package://hik_camera/config/camera_info.yaml"




6.验证标定结果

  ros2 topic echo /camera_info