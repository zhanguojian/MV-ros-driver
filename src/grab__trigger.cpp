#include "MvCameraControl.h"
#include <bits/types/FILE.h>
#include <bits/types/struct_timespec.h>
#include <cstdint>
#include <fstream>
#include <ratio>
#include <rclcpp/rclcpp.hpp>
#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/header.hpp>
#include <opencv2/opencv.hpp>
#include <sys/mman.h>
#include <fcntl.h>
#include <unistd.h>
#include <thread>
#include <vector>
#include <memory>

struct time_stamp{                         //时间戳结构体
    uint64_t sec;
    uint64_t nsec;
};

class GrabTrigger : public rclcpp::Node {

public:
    GrabTrigger(const std::string & config_path) : Node("grab_trigger") , config_path_(config_path) {
        RCLCPP_INFO(this->get_logger(), "Grab Trigger node initialized");
    };
    void init();

    ~GrabTrigger() ;


private:
    void setParameters( cv::FileStorage & fs);
    // void signal_handler(int signal);
    void initSharedMemory();
    bool initCamera(std::string serial , int format_dex ,cv::FileStorage & fs);
    void *WorkerThread(void *pUser);

    std::string config_path ;
    void *handle = nullptr;
    image_transport::Publisher::shared_ptr pub_ = nullptr;
    std::thread capture_thread_;
    bool exit_flag = false;
    int image_scale = 1.0;
    int trigger_enable = 0;
    time_stamp *pointt_ = (time_stamp *)MAP_FAILED;


};


GrabTrigger::void init() {

    if(config_path.empty()) {
        RCLCPP_ERROR(this->get_logger(), "config_path is empty");
        return false;
    }

    cv::FileStorage fs(config_path, cv::FileStorage::READ); //读取配置文件

    if(!fs.isOpened()) {
        RCLCPP_ERROR(this->get_logger(), "Failed to open config file: %s", config_path.c_str());
        return false;
    }


    //读取参数
    string pub_topic = fs["pub_topic"];
    trigger_enable = fs["trigger_enable"];
    image_scale = fs["image_scale"];
    std::string serial_number = fs["serial_number"];
    int pixel_format_idx = fs["pixelformat"];
    image_transport::ImageTransport it(shared_from_this());
    pub_ = it.advertise(pub_topic, 10);

    initSignalHandler();
   

       //初始化相机
    if(initCamera(serial_number, pixel_format_idx, fs)) {
        exit_flag = false;
        capture_thread_ = std::thread(&MvsCameraNode::WorkerThread, this);
        RCLCPP_INFO(this->get_logger(), "Failed to initialize camera,topic:%s", pub_topic.c_str());
        return;
    }
}


GrabTrigger::~GrabTrigger() {
    exit_flag = true;
    if(capture_thread_.joinable()) {
        capture_thread_.join();
    }
    if(handle) {
        MV_CC_StopGrabbing(handle);
        MV_CC_CloseDevice(handle);
        MV_CC_DestroyHandle(handle);
    }
    if(pointt_) {
        munmap(pointt_, sizeof(time_stamp));
        pointt_ = nullptr;
    }
}

GrabTrigger::void setParameters( cv::FileStorage & fs) { //设置参数
   
     // 曝光模式
    int ExposureAutoMode = fs["ExposureAutoMode"];
    MC_CC_SetExposureAutoMode(handle, ExposureAutoMode);
    if(ExposureAutoMode == 0) {
        int ExposureTime = fs["ExposureTime"];
        MV_CC_SetExposureTime(handle, ExposureTime);
    }
    if(ExposureAutoMode == 2) {
        int ExposureTimeLower = fs["ExposureTimeLower"];
        int ExposureTimeUpper = fs["ExposureTimeUpper"];
        MV_CC_SetExposureTimeLower(handle, ExposureTimeLower);
        MV_CC_SetExposureTimeUpper(handle, ExposureTimeUpper);
        RCLCPP_INFO(this->get_logger(), "set ExposureTimeLower and ExposureTimeUpper: %d, %d", ExposureTimeLower, ExposureTimeUpper);
    }

    // 增益模式
    int GainMode = fs["GainMode"];
    MV_CC_SetGainMode(handle, GainMode);
    if(GainMode == 0) {
        int Gain = fs["Gain"];
        MV_CC_SetGain(handle, Gain);
    }
    if(GainMode == 1) {
        int GainAuto = fs["GainAuto"];
        MV_CC_SetGainAuto(handle, GainAuto);
    }
    if(GainMode == 2) {
        int GainOnce = fs["GainOnce"];
        MV_CC_SetGainOnce(handle, GainOnce);
    }

   
    // 帧率
    int FrameRate = fs["FrameRate"];
    MV_CC_SetFrameRate(handle, FrameRate);
    RCLCPP_INFO(this->get_logger(), "set FrameRate: %d", FrameRate);
   

    //Gmama设置
    int GmamaSelector = fs["GmamaSelector"];
    MV_CC_SetGmamaSelector(handle, GmamaSelector);
    if(GmamaSelector == 0) {
        int Gmama = fs["Gmama"];
        MV_CC_SetGmama(handle, Gmama);
    }
    if(GmamaSelector == 1) {
        int GmamaAuto = fs["GmamaAuto"];
        MV_CC_SetGmamaAuto(handle, GmamaAuto);
    }
   

    //白平衡模式
    int BalanceWhiteMode = fs["BalanceWhiteMode"];
    MV_CC_SetBalanceWhiteAuto(handle, BalanceWhiteMode);
    if(BalanceWhiteMode == 0) {
        int BalanceWhite = fs["BalanceWhite"];
        MV_CC_SetBalanceWhite(handle, BalanceWhite);
    }
    if(BalanceWhiteMode == 1) {
        int BalanceWhiteAuto = fs["BalanceWhiteAuto"];
        MV_CC_SetBalanceWhiteAuto(handle, BalanceWhiteAuto);
    }
    if(BalanceWhiteMode == 2) {
        int BalanceWhiteOnce = fs["BalanceWhiteOnce"];
        MV_CC_SetBalanceWhiteOnce(handle, BalanceWhiteOnce);
    }



    //触发模式
    MV_CC_SetEnumValue(handle_, "TriggerMode", trigger_enable_ ? 1 : 0);
    MV_CC_SetEnumValue(handle_, "TriggerSource", 0); // Line0
    RCLCPP_INFO(this->get_logger(), "Set TriggerMode: %s", trigger_enable_ ? "ON" : "OFF");


}

GrabTrigger::bool initSharedMemory() {

    const char *user_name = getlogin();
    if(!username) username =  getenv("USER");
    std::string shared_path = "/home/" + std::string(user_name ? user_name : "root") + "timeshare";
    int shm_fd = shm_open(shared_path.c_str(), O_CREAT | O_RDWR, 0666);
    if(shm_fd != -1){
        pointt_ = (time_stamp *)mmap(nullptr, sizeof(time_stamp), PROT_READ | PROT_WRITE, MAP_SHARED, shm_fd, 0);
        close(shm_fd);
        return true;
    }else{
        pointt_ = (time_stamp *)MAP_FAILED;
    }

 }


 GrabTrigger::bool initCamera(std::string serial , int format_dex ,cv::FileStorage & fs) {

     MV_CC_DEVICE_INFO_LIST device_list;             //声明设备列表结构体

     memset(&device_list, 0, sizeof(MV_CC_DEVICE_INFO_LIST));   // 初始哈u结构体

     int nRet = MV_CC_EnumDevices(MV_GIGE_DEVICE, &device_list);  // 枚举设备 ，搜索Gien和usb3的设备，输出存储找到的设备列表

     if(nRet != MV_OK) {
        RCLCPP_ERROR(this->get_logger(), "Failed to enumerate devices: %d", nRet);
        return false;
     }
     
     unsigned int nIndex = 0;     // 设备索引
     if(stDeviceList.nDeviceCount > 0 && !serial.empty()) {                    // 如果设备列表不为空且序列号不为空
        for(nIndex = 0; nIndex < stDeviceList.nDeviceCount; nIndex++) {         // 遍历设备列表
            std::string sn;                                                       // 序列号
            auto sDev = device_list.pDeviceInfo[i];                             // 设备信息
            if(dev->nTLayerType == MV_GIGE_DEVICE) {                           // 如果设备类型为GIGE设备
                sn = dev->SpecialInfo.stGigEInfo.chSerialNumber;              // 获取序列号
            }else{                                                          // 如果设备类型为USB3设备
                sn = dev->SpecialInfo.stUsb3VInfo.chSerialNumber;            // 获取序列号
            }
            if(sn == serial) {                                                // 如果序列号与传入的序列号相同
                nIndex = i;                                                   // 设置设备索引
                break;                                                        // 跳出循环
            }
        }   
     }
        nRet = MV_CC_CreateHandle(handle, device_list.pDeviceInfo[nIndex]);            // 创建设备句柄
        if(nRet != MV_OK) {
            RCLCPP_ERROR(this->get_logger(), "Failed to create handle: %d", nRet);
            return false;
        }
    
        nRet = MV_CC_OpenDevice(handle, MV_ACCESS_Exclusive, 0);                    // 打开设备
        if(nRet != MV_OK) {
           RCLCPP_ERROR(this->get_logger(), "Failed to open device: %d", nRet);
           return false;
        }

        MV_CC_SetBoolValue(handle_, "AcquisitionFrameRateEnable", false);          // 禁用帧率设置

        unsigned int formats[] = {0x02180014, 0x01080009, 0x010C002B, 0x010C002C, 0x0108000A};   // 像素格式

        if (format_idx >= 0 && format_idx < 5) {
            MV_CC_SetEnumValue(handle_, "PixelFormat", formats[format_idx]);            // 设置像素格式
        }
        // 设置参数
        setParameters(fs);

        if (MV_CC_StartGrabbing(handle_) != MV_OK) return false;
        return true;
    
    return true;
}


GrabTrigger::void *WorkerThread(void *pUser) {
    MV_CC_INTVALUE stParam;                  // 声明结构体
    memset(&stParam, 0, sizeof(MV_CC_INTVALUE)); // 初始化结构体

    MV_CC_GetIntValue(handle_, "PayloadSize", &stParam); // 获取PayloadSize

    unsigned int data_size = stParam.nCurValue * 3; // 获取数据大小
    vector<unsigned char> pData(data_size); // 声明结构体

    vector<unsigned char> pBGR(data_size); // 声明结构体

    MV_FRAME_OUT_INFO_EX stInfo; // 声明结构体

    memset(&stInfo, 0, sizeof(MV_FRAME_OUT_INFO_EX)); // 初始化结构体

    MV_CC_PIXEL_CONVERT_PARAM stConvert; // 声明结构体
    memset(&stConvert, 0, sizeof(MV_CC_PIXEL_CONVERT_PARAM)); // 初始化结构体

    while (!exit_flag_ && rclcpp::ok()) {
        int nRet = MV_CC_GetOneFrameTimeout(handle_, pData.data(), data_size, &stInfo, 1000);
        if (nRet == MV_OK) {
            rclcpp::Time stamp = (trigger_enable_ && pointt_ != MAP_FAILED && pointt_->low != 0) 
                                 ? rclcpp::Time(pointt_->low) : this->now();

            stConvert.nWidth = stInfo.nWidth;
            stConvert.nHeight = stInfo.nHeight;
            stConvert.pSrcData = pData.data();
            stConvert.nSrcDataLen = stInfo.nFrameLen;
            stConvert.enSrcPixelType = stInfo.enPixelType;
            stConvert.enDstPixelType = PixelType_Gvsp_RGB8_Packed;
            stConvert.pDstBuffer = pBGR.data();
            stConvert.nDstBufferSize = data_size;
            
            if (MV_CC_ConvertPixelType(handle_, &stConvert) == MV_OK) {
                cv::Mat img(stInfo.nHeight, stInfo.nWidth, CV_8UC3, pBGR.data());
                if (image_scale_ > 0.0 && image_scale_ != 1.0) {
                    cv::resize(img, img, cv::Size(), image_scale_, image_scale_);
                }
                auto msg = cv_bridge::CvImage(std_msgs::msg::Header(), "rgb8", img).toImageMsg();
                msg->header.stamp = stamp;
                msg->header.frame_id = "camera_link";
                pub_.publish(*msg);
            }
        } else if (nRet == 0x80000007 || nRet == 0x80000107) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Waiting for image... (TriggerMode: %s)", trigger_enable_?"ON":"OFF");
        }
    }
}

 int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<GrabTrigger>();
    if(!node->init()) {
        return -1;
    }
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}