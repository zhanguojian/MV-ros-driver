#include "MvCameraControl.h"
// ROS
#include <camera_info_manager/camera_info_manager.hpp>
#include <image_transport/image_transport.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/utilities.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <thread>

namespace hik_camera {
class HikCameraNode : public rclcpp::Node {
public:
    explicit HikCameraNode(const rclcpp::NodeOptions& options);

    bool initCamera();

    ~HikCameraNode() override; // 析构函数

private:
    void declareParameters(); // 声明参数

    rcl_interfaces::msg::SetParametersResult parametersCallback(
        const std::vector<rclcpp::Parameter>& parameters); // 参数回调函数


    int nRet = MV_OK; // 返回值
    void* camera_handle_ { nullptr }; // 相机句柄
    MV_IMAGE_BASIC_INFO img_info_; // 图像基本信息

    MV_CC_PIXEL_CONVERT_PARAM convert_param_; // 像素转换参数

    std::string camera_name_; // 相机名称
    std::unique_ptr<camera_info_manager::CameraInfoManager> camera_info_manager_; // 相机信息管理器
    image_transport::CameraPublisher camera_pub_; // 图像发布器
    sensor_msgs::msg::CameraInfo camera_info_msg_; // 相机信息消息
    sensor_msgs::msg::Image image_msg_; // 图像消息

    int fail_conut_ = 0; // 失败次数
    std::thread capture_thread_; // 捕获线程

    // OnSetParametersCallbackHandle::SharedPtr params_callback_handle_; // 参数回调句柄

    MV_CC_DEVICE_INFO_LIST device_list; // 设备列表
};

HikCameraNode::HikCameraNode(const rclcpp::NodeOptions& options)
    : Node("hik_camera", options)
{
    RCLCPP_INFO(this->get_logger(), "Starting HikCameraNode!");

    nRet = MV_CC_EnumDevices(MV_USB_DEVICE, &device_list); // 枚举设备
    RCLCPP_INFO(this->get_logger(), "Found camera count = %d", device_list.nDeviceNum); // 打印设备数量

    while (device_list.nDeviceNum == 0 && rclcpp::ok()) { // 如果设备数量为0，则继续枚举
        RCLCPP_ERROR(this->get_logger(), "No camera found!"); // 打印错误信息
        RCLCPP_INFO(this->get_logger(), "Enum state: [%x]", nRet); // 打印枚举状态
        std::this_thread::sleep_for(std::chrono::seconds(1)); // 睡眠1秒
        nRet = MV_CC_EnumDevices(MV_USB_DEVICE, &device_list); // 继续枚举设备
    }

    if (rclcpp::ok()) {
        initCamera();
    }
}

bool HikCameraNode::initCamera()
{
    MV_CC_CreateHandle(&camera_handle_, device_list.pDeviceInfo[0]); // 创建设备句柄
    MV_CC_OpenDevice(camera_handle_); // 打开设备
    MV_CC_GetImageInfo(camera_handle_, &img_info_); // 获取图像信息

    image_msg_.data.reserve(img_info_.nHeightMax * img_info_.nWidthMax * 3); // 预留图像数据空间

    convert_param_.nWidth = img_info_.nWidthValue; // 设置宽度
    convert_param_.nHeight = img_info_.nHeightValue; // 设置高度
    convert_param_.enDstPixelType = PixelType_Gvsp_RGB8_Packed; // 设置像素类型

    bool use_sensor_data_qos = this->declare_parameter("use_sensor_data_qos", true); // 使用传感器数据QoS
    auto qos = use_sensor_data_qos ? rmw_qos_profile_sensor_data : rmw_qos_profile_default; // 设置QoS
    camera_pub_ = image_transport::create_camera_publisher(this, "image_raw", qos); // 创建图像发布器

    declareParameters(); // 声明参数

    // int nRet = MV_CC_SetEnumValue(camera_handle_, "PTPEnable", 1); 
    // if (nRet == MV_OK) {
    //     RCLCPP_INFO(this->get_logger(), "PTP enabled successfully");
        
    //     // 检查PTP状态
    //     MVCC_ENUMVALUE ptp_status;
    //     nRet = MV_CC_GetEnumValue(camera_handle_, "PTPStatus", &ptp_status);
    //     if (nRet == MV_OK) {
    //         RCLCPP_INFO(this->get_logger(), "PTP Status: %d", ptp_status.nCurValue);
    //     } else {
    //         RCLCPP_WARN(this->get_logger(), "Failed to get PTP Status: 0x%x", nRet);
    //     }
    // } else {
    //     RCLCPP_WARN(this->get_logger(), "Failed to enable PTP: 0x%x", nRet);
    // }
    
    MV_CC_StartGrabbing(camera_handle_);
    // ..

    // Load camera info
    camera_name_ = this->declare_parameter("camera_name", "hik_camera"); // 相机名称
    camera_info_manager_ = std::make_unique<camera_info_manager::CameraInfoManager>(this, camera_name_); // 创建相机信息管理器

    auto camera_info_url = this->declare_parameter("camera_info_url", "package://hik_camera/config/camera_info.yaml"); // 相机信息URL
    if (camera_info_manager_->validateURL(camera_info_url)) { // 验证相机信息URL
        camera_info_manager_->loadCameraInfo(camera_info_url); // 加载相机信息
        camera_info_msg_ = camera_info_manager_->getCameraInfo(); // 获取相机信息
    } else {
        RCLCPP_WARN(this->get_logger(), "Invalid camera info URL: %s", camera_info_url.c_str()); // 打印错误信息
    }



    // 获取触发模式参数
    capture_thread_ = std::thread([this]() -> void {
        MV_FRAME_OUT out_frame;
        int nRet ;
        
        image_msg_.encoding = "rgb8";
        image_msg_.header.frame_id = "camera_optical_frame";
    
        RCLCPP_INFO(this->get_logger(), "Publishing image!");
    
        // 获取触发模式参数
        auto trigger_mode = this->get_parameter("trigger_mode").as_int();
        auto trigger_source = this->get_parameter("trigger_source").as_int();
        bool is_software_trigger = (trigger_mode == 1 && trigger_source == 7);
        
        unsigned long frame_count = 0;

        while (rclcpp::ok()) {
            // 如果是软件触发模式，先执行软触发
            if (is_software_trigger) {
                nRet = MV_CC_TriggerSoftwareExecute(camera_handle_);
                RCLCPP_INFO(this->get_logger(), "Software trigger executed!");
                if (nRet != MV_OK) {
                    RCLCPP_WARN(this->get_logger(), "Software trigger failed! nRet: [%x]", nRet);
                    std::this_thread::sleep_for(std::chrono::milliseconds(10));
                    continue;
                }
                // 等待图像准备好（通常需要几毫秒）
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
    
            nRet = MV_CC_GetImageBuffer(camera_handle_, &out_frame, 1000);
            if (MV_OK == nRet) {
                convert_param_.pDstBuffer = image_msg_.data.data();
                convert_param_.nDstBufferSize = image_msg_.data.size();
                convert_param_.pSrcData = out_frame.pBufAddr;
                convert_param_.nSrcDataLen = out_frame.stFrameInfo.nFrameLen;
                convert_param_.enSrcPixelType = out_frame.stFrameInfo.enPixelType;

                // 设置源像素类型
                MV_CC_ConvertPixelType(camera_handle_, &convert_param_); // 转换像素类型

                image_msg_.header.stamp = this->now(); // 设置时间戳
                image_msg_.height = out_frame.stFrameInfo.nHeight; // 设置高度
                image_msg_.width = out_frame.stFrameInfo.nWidth; // 设置宽度
                image_msg_.step = out_frame.stFrameInfo.nWidth * 3; // 设置步长
                image_msg_.data.resize(image_msg_.width * image_msg_.height * 3); // 设置数据大小

                camera_info_msg_.header = image_msg_.header; // 设置相机信息头
                camera_pub_.publish(image_msg_, camera_info_msg_); // 发布图像

                frame_count++;

                    // 每100帧打印一次图像信息
                if (frame_count % 2 == 0) {
                    RCLCPP_INFO(this->get_logger(), 
                        "Published %lu images: %dx%d @ %d", 
                        frame_count,
                        image_msg_.width, 
                        image_msg_.height,
                        image_msg_.header.stamp.sec);
                        // image_msg_.header.stamp.sec + image_msg_.header.stamp.nanosec * 1e-9);
                }

                MV_CC_FreeImageBuffer(camera_handle_, &out_frame); // 释放图像缓冲区
                fail_conut_ = 0;
            } else {
                RCLCPP_WARN(this->get_logger(), "Get buffer failed! nRet: [%x]", nRet);
                MV_CC_StopGrabbing(camera_handle_);
                MV_CC_StartGrabbing(camera_handle_);
                fail_conut_++;
            }
    
            if (fail_conut_ > 5) {
                RCLCPP_FATAL(this->get_logger(), "Camera failed!");
                rclcpp::shutdown();
            }
    
            // 如果是软件触发模式，可以控制触发频率（例如 10Hz）
            if (is_software_trigger) {
                std::this_thread::sleep_for(std::chrono::milliseconds(100)); // 10Hz
            }
        }
    });
    // capture_thread_ = std::thread([this]() -> void {
    //     MV_FRAME_OUT out_frame;

    //     image_msg_.encoding = "rgb8"; // 设置编码
    //     image_msg_.header.frame_id = "camera_optical_frame"; // 设置帧ID

    //     RCLCPP_INFO(this->get_logger(), "Publishing image!"); // 打印日志

    //     while (rclcpp::ok()) {
    //         nRet = MV_CC_GetImageBuffer(camera_handle_, &out_frame, 1000); // 获取图像缓冲区
    //         if (MV_OK == nRet) {
    //             convert_param_.pDstBuffer = image_msg_.data.data(); // 设置目标缓冲区
    //             convert_param_.nDstBufferSize = image_msg_.data.size(); // 设置目标缓冲区大小
    //             convert_param_.pSrcData = out_frame.pBufAddr; // 设置源缓冲区
    //             convert_param_.nSrcDataLen = out_frame.stFrameInfo.nFrameLen; // 设置源缓冲区大小
    //             convert_param_.enSrcPixelType = out_frame.stFrameInfo.enPixelType;

    //             // 设置源像素类型
    //             MV_CC_ConvertPixelType(camera_handle_, &convert_param_); // 转换像素类型

    //             image_msg_.header.stamp = this->now(); // 设置时间戳
    //             image_msg_.height = out_frame.stFrameInfo.nHeight; // 设置高度
    //             image_msg_.width = out_frame.stFrameInfo.nWidth; // 设置宽度
    //             image_msg_.step = out_frame.stFrameInfo.nWidth * 3; // 设置步长
    //             image_msg_.data.resize(image_msg_.width * image_msg_.height * 3); // 设置数据大小

    //             camera_info_msg_.header = image_msg_.header; // 设置相机信息头
    //             camera_pub_.publish(image_msg_, camera_info_msg_); // 发布图像

    //             MV_CC_FreeImageBuffer(camera_handle_, &out_frame); // 释放图像缓冲区
    //             fail_conut_ = 0;
    //         } else {
    //             RCLCPP_WARN(this->get_logger(), "Get buffer failed! nRet: [%x]", nRet); // 打印错误信息
    //             MV_CC_StopGrabbing(camera_handle_); // 停止采集图像
    //             MV_CC_StartGrabbing(camera_handle_); // 开始采集图像
    //             fail_conut_++; // 失败次数加1
    //         }

    //         if (fail_conut_ > 5) {
    //             RCLCPP_FATAL(this->get_logger(), "Camera failed!"); // 打印错误信息
    //             rclcpp::shutdown(); // 关闭节点
    //         }
    //     }
    // });
    return true;
}

HikCameraNode::~HikCameraNode()
{
    if (capture_thread_.joinable()) {
        capture_thread_.join();
    }
    if (camera_handle_) {
        MV_CC_StopGrabbing(camera_handle_);
        MV_CC_CloseDevice(camera_handle_);
        MV_CC_DestroyHandle(&camera_handle_);
    }
    RCLCPP_INFO(this->get_logger(), "HikCameraNode destroyed!");
}

void HikCameraNode::declareParameters()
{
    rcl_interfaces::msg::ParameterDescriptor param_desc; // 参数描述
    // MVCC_FLOATVALUE f_value;                              // 浮点值
    param_desc.integer_range.resize(1); // 设置整数范围
    param_desc.integer_range[0].step = 1; // 设置步长

    // Exposure time
    auto exposure_auto = this->declare_parameter("Exposure_Auto", 0);
    if (exposure_auto == 0) {
        MV_CC_SetExposureAutoMode(camera_handle_, 0);
        auto exposure_time = this->declare_parameter("exposure_time", 1000);
        MV_CC_SetExposureTime(camera_handle_, exposure_time);
        RCLCPP_INFO(this->get_logger(), "Exposure auto mode: off");
    } else {
        MV_CC_SetExposureAutoMode(camera_handle_, 1);
        RCLCPP_INFO(this->get_logger(), "Exposure auto mode: on");
    }

    // Gain
    param_desc.description = "Gain mode"; // 设置参数描述
    auto gain_mode = this->declare_parameter("gain_mode", 0);
    if (gain_mode == 0) {
        MV_CC_SetGainMode(camera_handle_, 0);
        float gain = this->declare_parameter("gain", 0.0f); // 设置增益

        MV_CC_SetGain(camera_handle_, gain); // 设置增益

        RCLCPP_INFO(this->get_logger(), "Gain: %f", gain); // 打印增益
        RCLCPP_INFO(this->get_logger(), "Gain mode: off");
    } else if (gain_mode == 1) {

        MV_CC_SetGainMode(camera_handle_, 1);
        RCLCPP_INFO(this->get_logger(), "Gain mode: once");

    }
    // Trigger mode
    param_desc.description = "trigger_mode";
    
    auto trigger_mode = this->declare_parameter("trigger_mode", 0);
    RCLCPP_INFO(this->get_logger(), "Trigger mode: %ld", trigger_mode);
    if (trigger_mode == 0) {
        MV_CC_SetTriggerMode(camera_handle_, 0);
        RCLCPP_INFO(this->get_logger(), "Trigger mode: off");

    } else if (trigger_mode == 1) {
        MV_CC_SetTriggerMode(camera_handle_, 1);
        RCLCPP_INFO(this->get_logger(), "Trigger mode: on (trigger)");
        auto h_value = this->declare_parameter("trigger_source", 0);
        if (h_value == 0) 
        {
            MV_CC_SetTriggerSource(camera_handle_, 0);
            RCLCPP_INFO(this->get_logger(), "Trigger source: RisingEdge");
        } 
        else if (h_value == 1) 
        {
            MV_CC_SetTriggerSource(camera_handle_, 2);
            RCLCPP_INFO(this->get_logger(), "Trigger source: FaillingEdge");
        }
        else if (h_value == 2 ) {
            MV_CC_SetTriggerSource(camera_handle_, 3);
            RCLCPP_INFO(this->get_logger(), "Trigger source: LevelHigh");
        }
        else if (h_value == 3 ) {
            MV_CC_SetTriggerSource(camera_handle_, 4);
            RCLCPP_INFO(this->get_logger(), "Trigger source: LevelLow");
        }
        else if (h_value == 4 ) {
            MV_CC_SetTriggerSource(camera_handle_, 4);
            RCLCPP_INFO(this->get_logger(), "Trigger source: Counter0");
        } 
        else if (h_value == 7 ) {
            MV_CC_SetTriggerSource(camera_handle_, 7);

            RCLCPP_INFO(this->get_logger(), "Trigger source: Software");
        }
        else if (h_value == 8 ) {
            MV_CC_SetTriggerSource(camera_handle_, 8);
            RCLCPP_INFO(this->get_logger(), "Trigger source: FrequencyConverter");
        }
    }
    else {
        RCLCPP_ERROR(this->get_logger(), "Trigger source: Invalid");
    }
}
}




// namespace hik_camera

#include "rclcpp_components/register_node_macro.hpp"

RCLCPP_COMPONENTS_REGISTER_NODE(hik_camera::HikCameraNode)

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions options;
    auto node = std::make_shared<hik_camera::HikCameraNode>(options);
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
