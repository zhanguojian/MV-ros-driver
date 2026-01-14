#include "MvCameraControl.h"
#include <camera_info_manager/camera_info_manager.hpp>
#include <cstdint>
#include <cv_bridge/cv_bridge.h>
#include <fcntl.h>
#include <image_transport/image_transport.hpp>
#include <memory>
#include <opencv2/opencv.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <signal.h>
#include <std_msgs/msg/header.hpp>
#include <sys/mman.h>
#include <thread>
#include <unistd.h>
#include <vector>

struct time_stamp {
    uint64_t sec;
    uint64_t nsec;
};

class GrabTrigger : public rclcpp::Node {
public:
    GrabTrigger(const std::string& config_path)
        : Node("grab_trigger")
        , config_path_(config_path)
    {
        RCLCPP_INFO(this->get_logger(), "Grab Trigger node initialized");
    }

    bool init();
    ~GrabTrigger();

private:
    void setParameters(cv::FileStorage& fs);
    bool initSharedMemory();
    bool initCamera(std::string serial, int format_idx, cv::FileStorage& fs);
    void WorkerThread();

    std::string config_path_;
    void* handle_ = nullptr;
    image_transport::Publisher pub_;
    rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_pub;
    std::unique_ptr<camera_info_manager::CameraInfoManager> camera_info_manager_;
    sensor_msgs::msg::CameraInfo camera_info_msg;
    std::thread capture_thread_;
    bool exit_flag_ = false;
    float image_scale_ = 1.0;
    int trigger_enable_ = 0;
    time_stamp* pointt_ = (time_stamp*)MAP_FAILED;
};

bool GrabTrigger::init()
{
    if (config_path_.empty()) {
        RCLCPP_ERROR(this->get_logger(), "config_path is empty");
        return false;
    }

    cv::FileStorage fs(config_path_, cv::FileStorage::READ);
    if (!fs.isOpened()) {
        RCLCPP_ERROR(this->get_logger(), "Failed to open config file: %s", config_path_.c_str());
        return false;
    }

    std::string TopicName;
    std::string pub_topic;
    fs["TopicName"] >> pub_topic;
    fs["trigger_enable"] >> trigger_enable_;
    fs["image_scale"] >> image_scale_;
    std::string serial_number;
    fs["serial_number"] >> serial_number;
    int pixel_format_idx;
    fs["pixelformat"] >> pixel_format_idx;

    std::string camera_info_url = this->declare_parameter("camera_info_url", "package://hik_camera/config/config.yaml");
    camera_info_manager_ = std::make_unique<camera_info_manager::CameraInfoManager>(this, "hik_camera");
    if (camera_info_manager_->validateURL(camera_info_url)) {
        camera_info_manager_->loadCameraInfo(camera_info_url);
        camera_info_msg = camera_info_manager_->getCameraInfo();
    } else {
        RCLCPP_WARN(this->get_logger(), "Invalid camera info URL: %s", camera_info_url.c_str());
    }

    std::string camera_info_topic = pub_topic + "/camera_info";

    camera_info_pub = this->create_publisher<sensor_msgs::msg::CameraInfo>(camera_info_topic, 10);
    RCLCPP_INFO(this->get_logger(), "Created camera info publisher: %s", camera_info_topic.c_str());

    image_transport::ImageTransport it(shared_from_this());
    pub_ = it.advertise(pub_topic, 10);

    initSharedMemory();

    if (!initCamera(serial_number, pixel_format_idx, fs)) {
        RCLCPP_ERROR(this->get_logger(), "Failed to initialize camera");
        return false;
    }

    exit_flag_ = false;
    capture_thread_ = std::thread(&GrabTrigger::WorkerThread, this);
    return true;
}

GrabTrigger::~GrabTrigger()
{
    exit_flag_ = true;
    if (capture_thread_.joinable()) {
        capture_thread_.join();
    }
    if (handle_) {
        MV_CC_StopGrabbing(handle_);
        MV_CC_CloseDevice(handle_);
        MV_CC_DestroyHandle(handle_);
    }
    if (pointt_ != MAP_FAILED) {
        munmap(pointt_, sizeof(time_stamp));
        pointt_ = (time_stamp*)MAP_FAILED;
    }
}

void GrabTrigger::setParameters(cv::FileStorage& fs)
{
    int ExposureAutoMode;
    fs["ExposureAutoMode"] >> ExposureAutoMode;
    MV_CC_SetExposureAutoMode(handle_, ExposureAutoMode);
    if (ExposureAutoMode == 0) {
        float ExposureTime;
        fs["ExposureTime"] >> ExposureTime;
        MV_CC_SetExposureTime(handle_, ExposureTime);
    } else if (ExposureAutoMode == 2) {
        int ExposureTimeLower, ExposureTimeUpper;
        fs["ExposureTimeLower"] >> ExposureTimeLower;
        fs["ExposureTimeUpper"] >> ExposureTimeUpper;
        MV_CC_SetAutoExposureTimeLower(handle_, (unsigned int)ExposureTimeLower);
        MV_CC_SetAutoExposureTimeUpper(handle_, (unsigned int)ExposureTimeUpper);
    }

    int GainMode;
    fs["GainMode"] >> GainMode;
    MV_CC_SetGainMode(handle_, GainMode);
    if (GainMode == 0) {
        float Gain;
        fs["Gain"] >> Gain;
        MV_CC_SetGain(handle_, Gain);
    }

    float FrameRate;
    fs["FrameRate"] >> FrameRate;
    MV_CC_SetFrameRate(handle_, FrameRate);

    int GammaSelector;
    fs["GammaSelector"] >> GammaSelector;
    MV_CC_SetGammaSelector(handle_, GammaSelector);
    if (GammaSelector == 0) {
        float Gamma;
        fs["Gamma"] >> Gamma;
        MV_CC_SetGamma(handle_, Gamma);
    }

    int BalanceWhiteMode;
    fs["BalanceWhiteMode"] >> BalanceWhiteMode;
    MV_CC_SetBalanceWhiteAuto(handle_, BalanceWhiteMode);

    MV_CC_SetEnumValue(handle_, "TriggerMode", trigger_enable_ ? 1 : 0);
    MV_CC_SetEnumValue(handle_, "TriggerSource", 0); // Line0
    RCLCPP_INFO(this->get_logger(), "Set TriggerMode: %s", trigger_enable_ ? "ON" : "OFF");
}

bool GrabTrigger::initSharedMemory()
{
    // 1. 获取共享内存名称参数（返回 std::string 以保证兼容性）
    std::string shm_name = this->declare_parameter("shm_name", "/timeshare");

    // 2. 尝试打开共享内存（使用 .c_str() 转换，并改为只读模式 O_RDONLY）
    int shm_fd = shm_open(shm_name.c_str(), O_RDONLY, 0666);
    if (shm_fd == -1) {
        RCLCPP_WARN(this->get_logger(), "无法打开共享内存 '%s': %s. 如果不使用硬件触发高精度时间戳，可忽略此警告。",
            shm_name.c_str(), strerror(errno));
        pointt_ = (time_stamp*)MAP_FAILED;
        return false;
    }

    // 3. 映射共享内存到进程空间
    void* ptr = mmap(nullptr, sizeof(time_stamp), PROT_READ, MAP_SHARED, shm_fd, 0);

    // 映射完成后即可关闭文件描述符
    close(shm_fd);

    if (ptr == MAP_FAILED) {
        RCLCPP_ERROR(this->get_logger(), "共享内存 mmap 失败: %s", strerror(errno));
        pointt_ = (time_stamp*)MAP_FAILED;
        return false;
    }

    // 4. 成功后赋值给类成员
    pointt_ = static_cast<time_stamp*>(ptr);
    RCLCPP_INFO(this->get_logger(), "成功连接到共享内存: %s", shm_name.c_str());
    return true;
}

bool GrabTrigger::initCamera(std::string serial, int format_idx, cv::FileStorage& fs)
{
    MV_CC_DEVICE_INFO_LIST device_list;
    memset(&device_list, 0, sizeof(MV_CC_DEVICE_INFO_LIST));

    int nRet = MV_CC_EnumDevices(MV_GIGE_DEVICE | MV_USB_DEVICE, &device_list);
    if (nRet != MV_OK) {
        RCLCPP_ERROR(this->get_logger(), "Failed to enumerate devices: %d", nRet);
        return false;
    }

    unsigned int nIndex = 0;
    bool found = false;
    if (device_list.nDeviceNum > 0) {
        if (serial.empty()) {
            found = true;
            nIndex = 0;
        } else {
            for (unsigned int i = 0; i < device_list.nDeviceNum; i++) {
                std::string sn;
                MV_CC_DEVICE_INFO* dev = device_list.pDeviceInfo[i];
                if (dev->nTLayerType == MV_GIGE_DEVICE) {
                    sn = (char*)dev->SpecialInfo.stGigEInfo.chSerialNumber;
                } else {
                    sn = (char*)dev->SpecialInfo.stUsb3VInfo.chSerialNumber;
                }
                if (sn == serial) {
                    nIndex = i;
                    found = true;
                    break;
                }
            }
        }
    }

    if (!found) {
        RCLCPP_ERROR(this->get_logger(), "Device with serial %s not found", serial.c_str());
        return false;
    }

    nRet = MV_CC_CreateHandle(&handle_, device_list.pDeviceInfo[nIndex]);
    if (nRet != MV_OK) {
        RCLCPP_ERROR(this->get_logger(), "Failed to create handle: %d", nRet);
        return false;
    }

    nRet = MV_CC_OpenDevice(handle_, MV_ACCESS_Exclusive, 0);
    if (nRet != MV_OK) {
        RCLCPP_ERROR(this->get_logger(), "Failed to open device: %d", nRet);
        return false;
    }

    setParameters(fs);

    nRet = MV_CC_StartGrabbing(handle_);
    if (nRet != MV_OK) {
        RCLCPP_ERROR(this->get_logger(), "Failed to start grabbing: %d", nRet);
        return false;
    }

    return true;
}

void GrabTrigger::WorkerThread()
{
    MVCC_INTVALUE stParam;
    memset(&stParam, 0, sizeof(MVCC_INTVALUE));
    MV_CC_GetIntValue(handle_, "PayloadSize", &stParam);

    unsigned int data_size = stParam.nCurValue;
    std::vector<unsigned char> pData(data_size);
    std::vector<unsigned char> pBGR(data_size * 3);

    MV_FRAME_OUT_INFO_EX stInfo;
    memset(&stInfo, 0, sizeof(MV_FRAME_OUT_INFO_EX));

    MV_CC_PIXEL_CONVERT_PARAM stConvert;
    memset(&stConvert, 0, sizeof(MV_CC_PIXEL_CONVERT_PARAM));

    while (!exit_flag_ && rclcpp::ok()) {
        int nRet = MV_CC_GetOneFrameTimeout(handle_, pData.data(), data_size, &stInfo, 1000);
        if (nRet == MV_OK) {
            rclcpp::Time stamp = (trigger_enable_ && pointt_ != MAP_FAILED && pointt_->nsec != 0)
                ? rclcpp::Time(pointt_->sec, pointt_->nsec)
                : this->now();

            stConvert.nWidth = stInfo.nWidth;
            stConvert.nHeight = stInfo.nHeight;
            stConvert.pSrcData = pData.data();
            stConvert.nSrcDataLen = stInfo.nFrameLen;
            stConvert.enSrcPixelType = stInfo.enPixelType;
            stConvert.enDstPixelType = PixelType_Gvsp_BGR8_Packed;
            stConvert.pDstBuffer = pBGR.data();
            stConvert.nDstBufferSize = data_size * 3;

            if (MV_CC_ConvertPixelType(handle_, &stConvert) == MV_OK) {
                cv::Mat img(stInfo.nHeight, stInfo.nWidth, CV_8UC3, pBGR.data());
                if (image_scale_ > 0.0 && image_scale_ != 1.0) {
                    cv::resize(img, img, cv::Size(), image_scale_, image_scale_);
                }
                auto msg = cv_bridge::CvImage(std_msgs::msg::Header(), "bgr8", img).toImageMsg();
                camera_info_msg.header = msg->header;
                msg->header.stamp = stamp;
                msg->header.frame_id = "camera_link";
                pub_.publish(*msg);
                camera_info_pub->publish(camera_info_msg);
            }
        } else if ((unsigned int)nRet != MV_E_NODATA && (unsigned int)nRet != MV_E_GC_TIMEOUT) {
            RCLCPP_DEBUG(this->get_logger(), "GetOneFrameTimeout failed: nRet [0x%x]", nRet);
        }
    }
}

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);

    // Default config path, can be overridden by parameters if needed
    std::string config_path = argv[1];
    RCLCPP_INFO(rclcpp::get_logger("hik_camera"), "Config path: %s", config_path.c_str());
    auto node = std::make_shared<GrabTrigger>(config_path);
    if (!node->init()) {
        RCLCPP_ERROR(node->get_logger(), "Node initialization failed");
        return -1;
    }

    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
