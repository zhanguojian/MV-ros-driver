#include "MvCameraControl.h"

#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.hpp>

#include <iostream>
#include <opencv2/opencv.hpp>

#include <pthread.h>
#include <chrono>

#include <stdio.h>
#include <unistd.h>
#include <fcntl.h>

#include <sys/ipc.h>
#include <sys/mman.h>
#include <sys/stat.h>

#include <signal.h>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/header.hpp>

#include <cstdlib>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <sstream>
#include <iomanip>
#include <string>
#include <vector>
#include <algorithm>

#include "include/tcpdump_capture.hpp"

using namespace std;

struct time_stamp {
  int64_t high;
  int64_t low;
};

time_stamp *pointt = 
                  reinterpret_cast<time_stamp *>(MAP_FAILED);


enum PixelFormat : unsigned int 
{
    RGB8 = 0x02180014,
    BayerRG8 = 0x01080009,
    BayerRG12Packed = 0x010C002B,
    BayerGB12Packed = 0x010C002C,
    BayerGB8 = 0x0108000A
};


// 引入全局的 Node 指针，便于工作线程和辅助函数使用 ROS 2 的日志和时间功能
rclcpp::Node::SharedPtr g_node = nullptr; 


// unsigned int g_nPayloadSize = 0;
bool is_undistorted = true;

bool exit_flag = false;

int width, height;

image_transport::Publisher pub;


std::vector<PixelFormat> PIXEL_FORMAT = 
              {
                  RGB8, 
                  BayerRG8,
                  BayerRG12Packed, 
                  BayerGB12Packed, 
                  BayerGB8 
                };

std::string ExposureAutoStr[3] =
                            {"Off", "Once", "Continues"};

std::string GammaSlectorStr[3] = 
                            {"User", "sRGB", "Off"};
std::string GainAutoStr[3] =  
                            {"Off", "Once", "Continues"};

float image_scale = 1.0;

int trigger_enable = 1;


bool download_img = false;

std::string image_save_dir_;

std::string image_save_format = "png"

// PNG压缩等级
//
// 0：最快
int image_png_compression = 1;

// JPEG保存质量
//
// 0~100
int image_jpeg_quality = 95;

static inline time_stamp *InvalidTimeStampPtr()
{
  return reinterpret_cast<time_stamp *>(MAP_FAILED);
}

static inline bool IsValidTimeStampPtr()
{
  return pointt != nullptr && pointt != InvalidTimeStampPtr();
}



static bool PrepareImageSaveDirectory()
{
  if(iamge_save_dir.empty())
  {
    cerr<< "imageSaveDir is empty" << endl
  }

  error_code ec;

  std::filesystem::create_directories(image_save_dir,ec);

  if(ec)
  {
    cerr<< "Create Image directory  failed :" 
        << image_save_dir_.c_str()
        << ec.message().c_str()
        <<endl; 
  }

  cout  << "camera iamge save directory: "
        << iamge_save_dir_.c_str()
        << endl;

  return true;
}



bool PrintDeviceInfo(MV_CC_DEVICE_INFO* pstMVDevInfo)
{

  //打印设备信息
  if (NULL == pstMVDevInfo)
  {
    printf("The Pointer of pstMVDevInfo is NULL!\n");
    return false;
  }


  if (pstMVDevInfo->nTLayerType == MV_GIGE_DEVICE)
  {
    int nIp1 = ((pstMVDevInfo->SpecialInfo.stGigEInfo.nCurrentIp & 0xff000000) >> 24);
    int nIp2 = ((pstMVDevInfo->SpecialInfo.stGigEInfo.nCurrentIp & 0x00ff0000) >> 16);
    int nIp3 = ((pstMVDevInfo->SpecialInfo.stGigEInfo.nCurrentIp & 0x0000ff00) >> 8);
    int nIp4 = (pstMVDevInfo->SpecialInfo.stGigEInfo.nCurrentIp & 0x000000ff);

    printf("Device Model Name: %s\n", pstMVDevInfo->SpecialInfo.stGigEInfo.chModelName);
    printf("CurrentIp: %d.%d.%d.%d\n", nIp1, nIp2, nIp3, nIp4);
    printf("SerialNumber: %s\n", pstMVDevInfo->SpecialInfo.stGigEInfo.chSerialNumber);
  }
  else if (pstMVDevInfo->nTLayerType == MV_USB_DEVICE)
  {
    printf("Device Model Name: %s\n", pstMVDevInfo->SpecialInfo.stUsb3VInfo.chModelName);
    printf("SerialNumber: %s\n", pstMVDevInfo->SpecialInfo.stUsb3VInfo.chSerialNumber);
  }
  else
  {
    printf("Not support.\n");
  }
  return true;
}


//设置相机参数
void setParams(void *handle, const std::string &params_file) 
{
  cv::FileStorage Params(params_file, cv::FileStorage::READ);

  if (!Params.isOpened())
  {
    string msg = "Failed to open settings file at:" + params_file;

    RCLCPP_ERROR_STREAM(g_node->get_logger(), msg.c_str());

    exit(-1);
  }


  image_scale = Params["image_scale"];   

  if (image_scale < 0.1) image_scale = 1;

  int ExposureTimeLower = Params["AutoExposureTimeLower"];
  int ExposureTimeUpper = Params["AutoExposureTimeUpper"];
  int ExposureTime = Params["ExposureTime"];
  int ExposureAutoMode = Params["ExposureAutoMode"];
  int GainAuto = Params["GainAuto"];
  float Gain = Params["Gain"];
  float Gamma = Params["Gamma"];
  int GammaSlector = Params["GammaSelector"];
  int nRet;

  // 设置曝光模式
  nRet = MV_CC_SetExposureAutoMode(handle, ExposureAutoMode);
      std::string msg = "Set ExposureAutoMode: " + ExposureAutoStr[ExposureAutoMode];

  if (MV_OK == nRet) {
    RCLCPP_INFO_STREAM(g_node->get_logger(), msg.c_str());
  } else {
    if(ExposureAutoMode == 2) {
      RCLCPP_WARN_STREAM(g_node->get_logger(), "Fail to set Exposure Auto Mode to Continues");
    }
    else {
      RCLCPP_INFO_STREAM(g_node->get_logger(), msg.c_str());
    }
  }

  // 如果是自动曝光
  if (ExposureAutoMode == 2) {
    nRet = MV_CC_SetAutoExposureTimeLower(handle, ExposureTimeLower);
    if (MV_OK == nRet) {
      std::string msg =
          "Set Exposure Time Lower: " + std::to_string(ExposureTimeLower) +
          "us";
      RCLCPP_INFO_STREAM(g_node->get_logger(), msg.c_str());
    } else {
      RCLCPP_ERROR_STREAM(g_node->get_logger(), "Fail to set Exposure Time Lower");
    }
    nRet = MV_CC_SetAutoExposureTimeUpper(handle, ExposureTimeUpper);
    if (MV_OK == nRet) {
      std::string msg =
          "Set Exposure Time Upper: " + std::to_string(ExposureTimeUpper) +
          "us";
      RCLCPP_INFO_STREAM(g_node->get_logger(), msg.c_str());
    } else {
      RCLCPP_ERROR_STREAM(g_node->get_logger(), "Fail to set Exposure Time Upper");
    }
  }

  // 如果是固定曝光
  if (ExposureAutoMode == 0) {
    nRet = MV_CC_SetExposureTime(handle, ExposureTime);
    if (MV_OK == nRet) {
      std::string msg =
          "Set Exposure Time: " + std::to_string(ExposureTime) + "us";
      RCLCPP_INFO_STREAM(g_node->get_logger(), msg.c_str());
    } else {
      RCLCPP_ERROR_STREAM(g_node->get_logger(), "Fail to set Exposure Time");
    }
  }

  nRet = MV_CC_SetEnumValue(handle, "GainAuto", GainAuto);

  if (MV_OK == nRet) {
    std::string msg = "Set Gain Auto: " + GainAutoStr[GainAuto];
    RCLCPP_INFO_STREAM(g_node->get_logger(), msg.c_str());
  } else {
    RCLCPP_ERROR_STREAM(g_node->get_logger(), "Fail to set Gain auto mode");
  }

  if (GainAuto == 0) {
    nRet = MV_CC_SetGain(handle, Gain);
    if (MV_OK == nRet) {
      std::string msg = "Set Gain: " + std::to_string(Gain);
      RCLCPP_INFO_STREAM(g_node->get_logger(), msg.c_str());
    } else {
      RCLCPP_ERROR_STREAM(g_node->get_logger(), "Fail to set Gain");
    }
  }

  nRet = MV_CC_SetGammaSelector(handle, GammaSlector);
  if (MV_OK == nRet) {
    std::string msg = "Set GammaSlector: " + GammaSlectorStr[GammaSlector];
    RCLCPP_INFO_STREAM(g_node->get_logger(), msg.c_str());
  } else {
    RCLCPP_ERROR_STREAM(g_node->get_logger(), "Fail to set GammaSlector");
  }

  nRet = MV_CC_SetGamma(handle, Gamma);
  if (MV_OK == nRet) {
    std::string msg = "Set Gamma: " + std::to_string(Gamma);
    RCLCPP_INFO_STREAM(g_node->get_logger(), msg.c_str());
  } else {
    RCLCPP_ERROR_STREAM(g_node->get_logger(), "Fail to set Gamma");
  }
}

void SignalHandler(int signal) {
  if (signal == SIGINT) {  // 捕捉 Ctrl + C 触发的 SIGINT 信号
    fprintf(stderr, "\nReceived Ctrl+C, exiting...\n");
    exit_flag = true;    // 设置退出标志
  }
}

void SetupSignalHandler() {
  struct sigaction sigIntHandler;
  sigIntHandler.sa_handler = SignalHandler; // 设置处理函数
  sigemptyset(&sigIntHandler.sa_mask);      // 清空信号屏蔽集
  sigIntHandler.sa_flags = 0;
  sigaction(SIGINT, &sigIntHandler, NULL);
}


static bool InitCameraForContinuousGrab(void *handle, int &pixel_format_index, int trigger_mode)
{
  int nRet = MV_OK;

  // 2. 设置触发模式。连续自由采集时必须关闭 TriggerMode。
  if (trigger_mode) 
  {
    nRet = MV_CC_SetEnumValue(handle, "TriggerMode", 1);


    if (MV_OK != nRet) {
      RCLCPP_ERROR(g_node->get_logger(),
                   "Set TriggerMode ON failed, nRet = 0x%x",
                   nRet);
      return false;
    }

    nRet = MV_CC_SetEnumValue(handle, "TriggerSource", MV_TRIGGER_SOURCE_LINE0);

    if (MV_OK != nRet) {
      RCLCPP_ERROR(g_node->get_logger(),
                   "Set TriggerSource Line0 failed, nRet = 0x%x",
                   nRet);
      return false;
    }

    RCLCPP_INFO(g_node->get_logger(),
                "Set TriggerMode ON, TriggerSource Line0 success");
  } else {
    nRet = MV_CC_SetEnumValue(handle, "TriggerMode", 0);
    if (MV_OK != nRet) {
      RCLCPP_ERROR(g_node->get_logger(),
                   "Set TriggerMode OFF failed, nRet = 0x%x",
                   nRet);
      return false;
    }

    RCLCPP_INFO(g_node->get_logger(),
                "Set TriggerMode OFF success");
  }

  // 3. 检查 PixelFormat 下标，非法时强制使用 BayerGB8。
  if (pixel_format_index < 0 ||
      pixel_format_index >= static_cast<int>(PIXEL_FORMAT.size())) 
  {
    RCLCPP_WARN(g_node->get_logger(),
                "Invalid PixelFormat index: %d, force use BayerGB8 index 4",
                pixel_format_index);
    pixel_format_index = 4;
  }

  nRet = MV_CC_SetEnumValue(handle,
                            "PixelFormat",
                            static_cast<unsigned int>(PIXEL_FORMAT[pixel_format_index]));
  if (MV_OK != nRet) {
    RCLCPP_ERROR(g_node->get_logger(),
                 "Set PixelFormat failed, index = %d, value = 0x%x, nRet = 0x%x",
                 pixel_format_index,
                 static_cast<unsigned int>(PIXEL_FORMAT[pixel_format_index]),
                 nRet);
    return false;
  }

  RCLCPP_INFO(g_node->get_logger(),
              "Set PixelFormat success, index = %d, value = 0x%x",
              pixel_format_index,
              static_cast<unsigned int>(PIXEL_FORMAT[pixel_format_index]));


  return true;
}

// ============================================================
// 相机工作线程
//
// download_img == false:
//
//     保持原ROS发布逻辑
//
// download_img == true:
//
//     Camera
//       ↓
//     GetOneFrame
//       ↓
//     RGB转换
//       ↓
//     原始分辨率图片保存本地
//       ↓
//     continue
//
//     不执行ROS发布。
// ============================================================
static void *WorkThread(void *pUser) 
{
  RCLCPP_INFO(g_node->get_logger(), "WorkThread started.");

  int nRet = MV_OK;

  MVCC_INTVALUE stParam;

  memset(&stParam, 0, sizeof(MVCC_INTVALUE));
  
  nRet = MV_CC_GetIntValue(pUser, "PayloadSize", &stParam);

  
  if (MV_OK != nRet) {
    RCLCPP_ERROR(g_node->get_logger(),
                 "Get PayloadSize failed, nRet = 0x%x",
                 nRet);
    return nullptr;
  }

  RCLCPP_INFO(g_node->get_logger(),
              "PayloadSize = %d",
              stParam.nCurValue);

  MV_FRAME_OUT_INFO_EX stImageInfo = {0};
  MV_CC_PIXEL_CONVERT_PARAM stConvertParam = {0};

  const unsigned int src_buffer_size = stParam.nCurValue * 3;
  const unsigned int rgb_buffer_size = stParam.nCurValue * 3;

  unsigned char *pData = static_cast<unsigned char *>(malloc(src_buffer_size));
  unsigned char *pDataForRGB = static_cast<unsigned char *>(malloc(rgb_buffer_size));

  if (pData == nullptr || pDataForRGB == nullptr) {
    RCLCPP_ERROR(g_node->get_logger(), "Image buffer malloc failed.");
    if (pData) {
      free(pData);
    }
    if (pDataForRGB) {
      free(pDataForRGB);
    }
    return nullptr;
  }

  int frame_count = 0;
  int timeout_count = 0;

  while (!exit_flag && rclcpp::ok()) {
    memset(&stImageInfo, 0, sizeof(MV_FRAME_OUT_INFO_EX));

    nRet = MV_CC_GetOneFrameTimeout(
        pUser,
        pData,
        src_buffer_size,
        &stImageInfo,
        1000);

    if (nRet != MV_OK) {
      timeout_count++;

      RCLCPP_WARN_THROTTLE(
          g_node->get_logger(),
          *g_node->get_clock(),
          2000,
          "MV_CC_GetOneFrameTimeout failed, nRet = 0x%x, timeout_count = %d, frame_count = %d",
          nRet,
          timeout_count,
          frame_count);

      continue;
    }

    frame_count++;
    timeout_count = 0;

    RCLCPP_INFO_THROTTLE(
        g_node->get_logger(),
        *g_node->get_clock(),
        2000,
        "Get frame success, frame_count = %d, width = %d, height = %d, frame_len = %d, pixel_type = 0x%lx",
        frame_count,
        stImageInfo.nWidth,
        stImageInfo.nHeight,
        stImageInfo.nFrameLen,
        static_cast<unsigned long>(stImageInfo.enPixelType));


    rclcpp::Time rcv_time;
    if (trigger_enable && IsValidTimeStampPtr() && pointt->low != 0) {
      rcv_time = rclcpp::Time(pointt->low, RCL_ROS_TIME);
    } else {
      rcv_time = g_node->now();
      RCLCPP_INFO_THROTTLE(
           g_node->get_logger(),
          *g_node->get_clock(),
           2000,
           "use ros time");    }

    const unsigned int dst_buffer_size =
        stImageInfo.nWidth * stImageInfo.nHeight * 3;

    if (dst_buffer_size > rgb_buffer_size) {
      RCLCPP_ERROR_THROTTLE(
          g_node->get_logger(),
          *g_node->get_clock(),
          2000,
          "RGB buffer too small, need = %u, have = %u",
          dst_buffer_size,
          rgb_buffer_size);
      continue;
    }

    memset(&stConvertParam, 0, sizeof(MV_CC_PIXEL_CONVERT_PARAM));
    stConvertParam.nWidth = stImageInfo.nWidth;
    stConvertParam.nHeight = stImageInfo.nHeight;
    stConvertParam.pSrcData = pData;
    stConvertParam.nSrcDataLen = stImageInfo.nFrameLen;
    stConvertParam.enSrcPixelType = stImageInfo.enPixelType;
    stConvertParam.enDstPixelType = PixelType_Gvsp_RGB8_Packed;
    stConvertParam.pDstBuffer = pDataForRGB;
    stConvertParam.nDstBufferSize = dst_buffer_size;

    nRet = MV_CC_ConvertPixelType(pUser, &stConvertParam);
    if (MV_OK != nRet) {
      RCLCPP_ERROR_THROTTLE(
          g_node->get_logger(),
          *g_node->get_clock(),
          2000,
          "MV_CC_ConvertPixelType failed, nRet = 0x%x, src_pixel_type = 0x%lx",
          nRet,
          static_cast<unsigned long>(stImageInfo.enPixelType));
	  continue;
    }

    cv::Mat srcImage(stImageInfo.nHeight,
                     stImageInfo.nWidth,
                     CV_8UC3,
                     pDataForRGB);

    cv::Mat publishImage;
    if (image_scale > 0.0 && std::abs(image_scale - 1.0) > 1e-6) {
      cv::resize(srcImage,
                 publishImage,
                 cv::Size(static_cast<int>(srcImage.cols * image_scale),
                          static_cast<int>(srcImage.rows * image_scale)),
                 0,
                 0,
                 cv::INTER_LINEAR);
    } else {
      publishImage = srcImage;
    }

    std_msgs::msg::Header header;
    header.stamp = rcv_time;
    header.frame_id = "camera_frame";

    auto msg = cv_bridge::CvImage(header, "rgb8", publishImage).toImageMsg();
    pub.publish(msg);

    RCLCPP_INFO_THROTTLE(
        g_node->get_logger(),
        *g_node->get_clock(),
        2000,
        "Published /image_raw, width = %u, height = %u",
        msg->width,
        msg->height);
  }

  free(pData);
  free(pDataForRGB);

  RCLCPP_INFO(g_node->get_logger(), "WorkThread exited.");
  return nullptr;
}

int main(int argc, char **argv) {

  
  // ROS 2 初始化
  rclcpp::init(argc, argv);
  g_node = rclcpp::Node::make_shared("mvs_trigger");

  // ros::init(argc, argv, "mvs_trigger");


  std::string params_file ;
  if(argc > 1)
  {
    params_file = std::string(argv[1]);
  }
  else
  {
    params_file = std::string(CMAKE_CURRENT_SOURCE_DIR) + "/config/params.yaml";
  }


  // ros::NodeHandle nh;
  // image_transport::ImageTransport it(nh);
  int nRet = MV_OK;
  void *handle = NULL;
  rclcpp::Rate loop_rate(10);
  cv::FileStorage Params(params_file, cv::FileStorage::READ);
  if (!Params.isOpened()) {
    string msg = "Failed to open settings file at:" + params_file;
    RCLCPP_ERROR_STREAM(g_node->get_logger(), msg.c_str());
    exit(-1);
  }
  trigger_enable = Params["TriggerEnable"];
  std::string expect_serial_number = Params["SerialNumber"];
  std::string pub_topic = Params["TopicName"];
  int PixelFormat = Params["PixelFormat"];

  // pub = it.ad  pub = image_transport::create_publisher(g_node.get(), pub_topic);
  pub = image_transport::create_publisher(g_node.get(), pub_topic);
  
  const char *user_name = getenv("USER");
  if(user_name == nullptr){
	  user_name = getenv("LOGNAME");
  }

  if(user_name == nullptr){
         RCLCPP_WARN(g_node->get_logger(),
         "Can not get USER/LOGNAME, disable timeshare timestamp.");
         pointt = InvalidTimeStampPtr();
  }else{

  std::string path_for_time_stamp = "/home/" + std::string(user_name) + "/timeshare";
  const char *shared_file_name = path_for_time_stamp.c_str();

  int fd = open(shared_file_name, O_RDWR);
  
  if (fd < 0) {
    RCLCPP_WARN(g_node->get_logger(),
                "Open timeshare failed: %s, disable timeshare timestamp.",
                path_for_time_stamp.c_str());
          pointt = InvalidTimeStampPtr();
  }else{
  pointt = reinterpret_cast<time_stamp *>(
      mmap(NULL,
           sizeof(time_stamp),
           PROT_READ | PROT_WRITE,
           MAP_SHARED,
           fd,
           0));
 
    if (pointt == InvalidTimeStampPtr()) {
      RCLCPP_WARN(g_node->get_logger(),
                  "mmap timeshare failed, disable timeshare timestamp.");
  }

      close(fd);
  }
  }
  
  SetupSignalHandler();
 
  MV_CC_DEVICE_INFO_LIST stDeviceList;
  memset(&stDeviceList, 0, sizeof(MV_CC_DEVICE_INFO_LIST));

  nRet = MV_CC_EnumDevices(MV_GIGE_DEVICE | MV_USB_DEVICE, &stDeviceList);
  if (MV_OK != nRet) {
    printf("MV_CC_EnumDevices fail! nRet [%x]\n", nRet);
    return -1;
  }

  if (stDeviceList.nDeviceNum > 0)
  {
    for (unsigned int i = 0; i < stDeviceList.nDeviceNum; i++)
    {
      printf("[device %d]:\n", i);
      MV_CC_DEVICE_INFO* pDeviceInfo = stDeviceList.pDeviceInfo[i];
      if (pDeviceInfo == NULL)
      {
        printf("Device info is NULL for device %d\n", i);
        return -1;
      } 
      PrintDeviceInfo(pDeviceInfo);            
    }  
  } 
  else
  {
    printf("Find No Devices!\n");
    return -1;
  }

  bool find_expect_camera = false;
  unsigned int nIndex = 0;

  if (stDeviceList.nDeviceNum > 1) 
  {
    if (expect_serial_number.empty()) 
    {
      RCLCPP_ERROR(g_node->get_logger(), "Expected serial number is empty!");
      return -1;
    }
    for (unsigned int i = 0; i < stDeviceList.nDeviceNum; i++) 
    {
      if (stDeviceList.pDeviceInfo[i] == NULL) 
      {
        printf("Device info is NULL for device %d\n", i);
        continue;
      }
      
      std::string serial_number;
      if (stDeviceList.pDeviceInfo[i]->nTLayerType == MV_USB_DEVICE)
      {
        serial_number = 
            std::string((char *)stDeviceList.pDeviceInfo[i]->SpecialInfo.stUsb3VInfo.chSerialNumber);
      }
      else if (stDeviceList.pDeviceInfo[i]->nTLayerType == MV_GIGE_DEVICE)
      {
        serial_number = 
            std::string((char *)stDeviceList.pDeviceInfo[i]->SpecialInfo.stGigEInfo.chSerialNumber);
      }
      else
      {
        printf("Unknown device type!\n");
        continue;
      }
      if (serial_number.empty()) 
      {
        printf("Serial number is empty for device %d\n", i);
        continue;
      }
      if (expect_serial_number == serial_number) 
      {
        find_expect_camera = true;
        nIndex = i;
        break;
      }
    }
    if (!find_expect_camera) 
    {
      std::string msg =
          "Can not find the camera with serial number " + expect_serial_number;
      RCLCPP_ERROR_STREAM(g_node->get_logger(), msg.c_str());
      return -1;
    }
  }
  else
  {
    nIndex = 0;
  }
  
  // select device and create handle
  nRet = MV_CC_CreateHandle(&handle, stDeviceList.pDeviceInfo[nIndex]);
  if (MV_OK != nRet)
  {
    printf("MV_CC_CreateHandle fail! nRet [%x]\n", nRet);
    return -1;
  }

  // open device
  nRet = MV_CC_OpenDevice(handle);
  if (MV_OK != nRet)
  {
    printf("MV_CC_OpenDevice fail! nRet [%x]\n", nRet);
    MV_CC_DestroyHandle(handle);
    handle = NULL;
    return -1;
  }

  // 相机基础初始化：连续采集、触发模式、像素格式、低帧率
  if (!InitCameraForContinuousGrab(handle, PixelFormat, trigger_enable)) {
    RCLCPP_ERROR(g_node->get_logger(), "InitCameraForContinuousGrab failed.");
    MV_CC_CloseDevice(handle);
    MV_CC_DestroyHandle(handle);
    handle = NULL;
    return -1;
  }

  // 设置曝光、增益、Gamma 等参数
  setParams(handle, params_file);

  RCLCPP_INFO(g_node->get_logger(), "Finish all params set! Start grabbing...");
  nRet = MV_CC_StartGrabbing(handle);
  if (MV_OK != nRet) {
    RCLCPP_ERROR(g_node->get_logger(),
                 "MV_CC_StartGrabbing failed, nRet = 0x%x",
                 nRet);
    MV_CC_CloseDevice(handle);
    MV_CC_DestroyHandle(handle);
    handle = NULL;
    return -1;
  }

  RCLCPP_INFO(g_node->get_logger(), "MV_CC_StartGrabbing success");

  pthread_t nThreadID = 0;
  nRet = pthread_create(&nThreadID, NULL, WorkThread, handle);
  if (nRet != 0) {
    printf("thread create failed.ret = %d\n", nRet);
    return -1;
  }

  while (!exit_flag && rclcpp::ok()) {
    rclcpp::spin_some(g_node);
    loop_rate.sleep();
  }
  
  exit_flag = true;

  if (handle != NULL) {
    RCLCPP_INFO(g_node->get_logger(), "Before MV_CC_StopGrabbing");
    nRet = MV_CC_StopGrabbing(handle);
    RCLCPP_INFO(g_node->get_logger(),
                "After MV_CC_StopGrabbing, nRet = 0x%x",
                nRet);
  }

  if (nThreadID) {
    pthread_join(nThreadID, NULL);
    RCLCPP_INFO_STREAM(g_node->get_logger(), "Worker thread joined.");
  }

  if (handle != NULL) {
    RCLCPP_INFO(g_node->get_logger(), "Before MV_CC_CloseDevice");
    nRet = MV_CC_CloseDevice(handle);
    RCLCPP_INFO(g_node->get_logger(),
                "After MV_CC_CloseDevice, nRet = 0x%x",
                nRet);

    RCLCPP_INFO(g_node->get_logger(), "Before MV_CC_DestroyHandle");
    nRet = MV_CC_DestroyHandle(handle);
    RCLCPP_INFO(g_node->get_logger(),
                "After MV_CC_DestroyHandle, nRet = 0x%x",
                nRet);
    handle = NULL;
  }

  if (IsValidTimeStampPtr()) {
    munmap(pointt, sizeof(time_stamp));
    pointt = InvalidTimeStampPtr();
  }

  rclcpp::shutdown();
  return 0;
}