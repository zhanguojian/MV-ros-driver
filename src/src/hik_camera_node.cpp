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
#include <string>
#include <fstream>
#include <vector>
#include <algorithm>
#include <sstream>
#include <iomanip>

#include "tcpdump_capture.hpp"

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


static inline time_stamp *InvalidTimeStampPtr()
{
  return reinterpret_cast<time_stamp *>(MAP_FAILED);
}

static inline bool IsValidTimeStampPtr()
{
  return pointt != nullptr && pointt != InvalidTimeStampPtr();
}

static bool PrepareCameraRawSaveDirectory()
{
    if (image_save_dir_.empty())
    {
        RCLCPP_ERROR( g_node->get_logger(), "CameraRawSavePath is empty.");

        return false;
    }


    std::error_code ec;


    std::filesystem::create_directories( image_save_dir_, ec);


    if (ec)
    {
        RCLCPP_ERROR( g_node->get_logger(), "Create camera raw directory failed: %s, error=%s", image_save_dir_.c_str(), ec.message().c_str());

        return false;
    }


    RCLCPP_INFO(
        g_node->get_logger(), "Camera raw save directory: %s", image_save_dir_.c_str());

    return true;
}

// static bool PrepareImageSaveDirectory()
// {
//   if(image_save_dir_.empty())
//   {
//     cerr<< "imageSaveDir is empty" << endl;
//   }

//   error_code ec;

//   std::filesystem::create_directories(image_save_dir_,ec);

//   if(ec)
//   {
//     cerr<< "Create Image directory  failed :" 
//         << image_save_dir_.c_str()
//         << ec.message().c_str()
//         <<endl; 
//   }

//   cout  << "camera iamge save directory: "
//         << image_save_dir_.c_str()
//         << endl;

//   return true;
// }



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
void setParams(void *handle, const std::string &Params_file) 
{
  cv::FileStorage Params(Params_file, cv::FileStorage::READ);

  if (!Params.isOpened())
  {
    string msg = "Failed to open settings file at:" + Params_file;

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

  //设置相机输出格式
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
// download_img == true:
//
// MV_CC_GetOneFrameTimeout
//          ↓
//        pData
//          ↓
//   原始二进制直接写.raw
//
// 不进行任何图像转换。
//
//
// download_img == false:
//
// MV_CC_GetOneFrameTimeout
//          ↓
// MV_CC_ConvertPixelType
//          ↓
//         RGB
//          ↓
//        resize
//          ↓
//      cv_bridge
//          ↓
//      ROS publish
// ============================================================
static void *WorkThread(void *pUser) 
{
  RCLCPP_INFO(g_node->get_logger(), "WorkThread started.");

  int nRet = MV_OK;

  //参数结构体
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

  //相机一帧的信息

  // //pixelformat转换参数
  // MV_CC_PIXEL_CONVERT_PARAM stConvertParam = {0};

  //图像缓存，src_buffer_size用于存储原始图像数据缓冲区大下，rgb_buffer是用于存储转换后的图像数据缓冲区
  const unsigned int src_buffer_size = stParam.nCurValue ;
  unsigned int rgb_buffer_size = 0;

  //分配缓冲区的内存
  unsigned char *pData = static_cast<unsigned char *>(malloc(src_buffer_size));
  unsigned char *pDataForRGB = nullptr; 

  if (pData == nullptr ) 
  {
    RCLCPP_ERROR(g_node->get_logger(), "Image buffer malloc failed.");
    if (pData) {
      free(pData);
    }
    // if (pDataForRGB) {
    //   free(pDataForRGB);
    // }
    return nullptr;
  }
  
  if(!download_img)
  {
    rgb_buffer_size = stParam.nCurValue * 3;
    pDataForRGB = static_cast<unsigned char *> (malloc(rgb_buffer_size));

    if(pDataForRGB == nullptr)
      {
        std::cerr<< "RGB buffer malloc failed" << std::endl;

        free(pData);

        return nullptr;
      }
  }

  //raw帧metadata文件
  std::ofstream frame_info_file;

  if(download_img)
  {
    const std::string frame_info_path = ( 
                          std::filesystem::path(image_save_dir_)/"frame_info.csv"
                        ).string();
    frame_info_file.open(frame_info_path,std::ios::out | std::ios::trunc);

    if(!frame_info_file.is_open())
      {
        std::cout << "OPen frame_info.csv failed :" << frame_info_path.c_str();

        free(pData);

        if(pDataForRGB != nullptr)
          {
            free(pDataForRGB);
          }
      
        return nullptr;
      }

      frame_info_file << "frame_count," << "sdk_frame," << "width," <<"height," <<"frame_len," <<"pixel_type" <<"\n";
      
      frame_info_file.flush();

      std::cout<<"frame info file :" << frame_info_path.c_str();

  }

  MV_FRAME_OUT_INFO_EX stImageInfo = {0};

  //当前图像成功获取到的图片数量
  int frame_count = 0;

  //连续获取超时的数量
  int timeout_count = 0;

  //camera 相机主循环
  while (!exit_flag && rclcpp::ok()) {

    //清空上一帧的数据
    memset(&stImageInfo, 0, sizeof(MV_FRAME_OUT_INFO_EX));

    //获取当前一帧的数据，1000是超时时间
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
          *g_node->get_clock(),  //节点的时间函数，在这里是2000毫秒打印一次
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

    if(download_img)
    {
      std::ostringstream file_name_stream;

      file_name_stream << "frame_" << std::setw(8) << std::setfill('0') << frame_count << "_sdk_" << std::setw(10) << std::setfill('0') 
                                                                                      <<stImageInfo.nFrameNum <<".raw";
                                                                              
      const std::string raw_file_path = (std::filesystem::path(image_save_dir_)/ file_name_stream.str()).string();
    
      std::ofstream raw_file(raw_file_path,std::ios::binary | std::ios::out | std::ios::trunc );

      if(!raw_file.is_open())
        {
          std::cerr<< "open raw file failed" << raw_file_path.c_str() << std::endl;

          continue;
        }
    
      

            // =================================================
            // 最核心的一行
            //
            // 直接把Camera SDK给出的pData写入文件。
            //
            // 不转换任何格式。
            //
            // 必须使用：
            //
            // stImageInfo.nFrameLen
            //
            // 因为：
            //
            // src_buffer_size
            //
            // 是buffer容量，
            //
            // nFrameLen
            //
            // 才是这一帧真正有效数据长度。
            // =================================================

      raw_file.write( reinterpret_cast<const char *>(pData),static_cast<std::streamsize>(stImageInfo.nFrameLen));

      if(!raw_file.good())
      {
        std::cerr<<"write raw frame failed" << raw_file_path.c_str() <<std::endl;
        raw_file.close();
        continue;
      }

      raw_file.close();

      if (frame_info_file.is_open())
          {
              frame_info_file << frame_count << "," << stImageInfo.nFrameNum << ","
                  << stImageInfo.nWidth << "," << stImageInfo.nHeight << ","
                  << stImageInfo.nFrameLen << "," << "0x" << std::hex
                  << static_cast<unsigned long>( stImageInfo.enPixelType) << std::dec << "\n";


              // 每一帧马上flush
              //
              // 即使程序异常退出，
              // 前面metadata也基本不会丢失。
              frame_info_file.flush();
          }

      RCLCPP_INFO_THROTTLE(
            g_node->get_logger(), *g_node->get_clock(), 2000,
            "RAW saved, frame=%d, sdk_frame=%u, bytes=%u",
            frame_count, stImageInfo.nFrameNum, stImageInfo.nFrameLen);
      continue;
    }
      
    rclcpp::Time rcv_time = g_node->now();


    if (trigger_enable && IsValidTimeStampPtr() && pointt->low != 0) 
    {
      //使用雷达保存在本地的共享时间
      rcv_time = rclcpp::Time(pointt->low, RCL_ROS_TIME);
    } else 
    {
      //赋予当前的ros2时间
      rcv_time = g_node->now();

      RCLCPP_INFO_THROTTLE( g_node->get_logger(), *g_node->get_clock(),
          2000, "use ros time"); 
    }
    

    //当前这一帧实际需要的字节数
    const unsigned int dst_buffer_size =
        stImageInfo.nWidth * stImageInfo.nHeight * 3;

    //如果当前帧的图像大小处理大于分配的缓存，则报错无存储缓存空间
    if (dst_buffer_size > rgb_buffer_size) 
    {
      RCLCPP_ERROR_THROTTLE( g_node->get_logger(), *g_node->get_clock(), 2000,
          "RGB buffer too small, need = %u, have = %u",
          dst_buffer_size, rgb_buffer_size);
      continue;
    }

    MV_CC_PIXEL_CONVERT_PARAM stConvertParam;

    //重置转换参数，这一段是为了像素格式的转换函数准备参数
    memset( 
          &stConvertParam, 0, sizeof(MV_CC_PIXEL_CONVERT_PARAM)
          );

    //告诉图像当前的原始参数
    stConvertParam.nWidth = stImageInfo.nWidth;
    stConvertParam.nHeight = stImageInfo.nHeight;

    //原始数据的缓存地址，放在哪里，即从 pData 指向的内存中读取原始图像。
    stConvertParam.pSrcData = pData;

    //原始数据的字节大小，即缓存中这一帧的有效原始数据长度
    stConvertParam.nSrcDataLen = stImageInfo.nFrameLen;

    //告诉SDK原始图像是什么格式
    stConvertParam.enSrcPixelType = stImageInfo.enPixelType;

    //告诉sdk我要转换成什么格式
    stConvertParam.enDstPixelType = PixelType_Gvsp_RGB8_Packed;

    //转换后的图像数据放哪里
    stConvertParam.pDstBuffer = pDataForRGB;
    
    //告诉sdk目标缓冲区的大小
    stConvertParam.nDstBufferSize = dst_buffer_size;

    //执行图像的转换
    nRet = MV_CC_ConvertPixelType(pUser, &stConvertParam);

    if (MV_OK != nRet)
     {
      RCLCPP_ERROR_THROTTLE(
          g_node->get_logger(), *g_node->get_clock(),
          2000,
          "MV_CC_ConvertPixelType failed, nRet = 0x%x, src_pixel_type = 0x%lx",
          nRet, static_cast<unsigned long>(stImageInfo.enPixelType));
	    continue;
     }



        // ====================================================
        // 构造OpenCV RGB图像
        //
        // srcImage保持Camera原始分辨率。
        // ====================================================

    //用 pDataForRGB 这块已经存在的 RGB 图像内存，创建一个 OpenCV 的 cv::Mat 图像对象。
    cv::Mat srcImage(stImageInfo.nHeight, //图像的高度
                     stImageInfo.nWidth,  //图像的宽度
                     CV_8UC3,            //像素的格式
                     pDataForRGB);       //图像数据作所在的内存地址


    cv::Mat publishImage;


    if (image_scale > 0.0 && std::abs(image_scale - 1.0) > 1e-6) {
      cv::resize(
                 srcImage, publishImage,
                 cv::Size(static_cast<int>(srcImage.cols * image_scale),
                          static_cast<int>(srcImage.rows * image_scale)),
                 0, 0, cv::INTER_LINEAR);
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

      // ========================================================
    // 释放RAW buffer
    // ========================================================
  if(frame_info_file.is_open())
    {
      frame_info_file.flush();

      frame_info_file.close();
    }


  if (pData != nullptr)
  {
      free(
          pData);


      pData =
          nullptr;
  }


    // ========================================================
    // 释放RGB buffer
    // ========================================================

  if (pDataForRGB != nullptr)
  {
      free(
          pDataForRGB);


      pDataForRGB =
          nullptr;
  }
  
  RCLCPP_INFO(g_node->get_logger(), "WorkThread exited.");
  return nullptr;
}

int main(int argc, char **argv) {

  
  // ROS 2 初始化
  rclcpp::init(argc, argv);
  g_node = rclcpp::Node::make_shared("mvs_trigger");

  // ros::init(argc, argv, "mvs_trigger");
 
  int nRet = MV_OK; 
  //创建tcpdummp管理对象
  TcpdumpCapture tcpdump;
  //参数文件
  std::string Params_file ;

  if(argc > 1)
  {
    Params_file = std::string(argv[1]);
  }
  else
  {
    Params_file = std::string(CMAKE_CURRENT_SOURCE_DIR) + "/config/Params.yaml";
  }
    

  //打开参数文件
  cv::FileStorage Params(Params_file, cv::FileStorage::READ);

  if (!Params.isOpened()) {
    string msg = "Failed to open settings file at:" + Params_file;

    RCLCPP_ERROR_STREAM(g_node->get_logger(), msg.c_str());

    rclcpp::shutdown();

    exit(-1);
  }

  trigger_enable = 
                Params["TriggerEnable"];

  std::string expect_serial_number = 
                Params["SerialNumber"];

  std::string pub_topic = 
                Params["TopicName"];

  int PixelFormat = 
                Params["PixelFormat"];



  int download_img_value = 0;

  if(!Params["download_img"].empty())
    {
      Params["download_img"] >> download_img_value;
    }
    
  download_img = (download_img_value != 0);

  if(download_img)
    {
      if(!Params["CameraRawSavePath"].empty())
        {
          Params["ImageSaveDir"] >> image_save_dir_;
        }

      if(image_save_dir_.empty())
        {
          std::cout<< "IamgeSaveDir is empty" << std::endl;
          rclcpp::shutdown();
          return -1;
        }

      if(!PrepareCameraRawSaveDirectory())
        {
          rclcpp::shutdown();
          return -1;
        }

        std::cout << "use tcpdump capture pcap and download img"<< std::endl;
    }else
      {
        std::cout<<"use ros publisb img"<<std::endl;
      }


    if(!download_img)
      {
        pub = image_transport::create_publisher(g_node.get(),pub_topic);
        std::cout<< "ros image publisher created, topic is : " << pub_topic.c_str(); 
      }else
      {
        std::cout << "ros image publisher disabled" << std::endl;
      }


    
    
    // ========================================================
    // timeshare
    //
    // download_img=false：
    //
    //      完全使用原来的timeshare逻辑
    //
    // download_img=true：
    //
    //      不发布ROS Header，
    //      所以不需要timeshare。
    // ========================================================
    
    


    if(!download_img)
      {
        const char *user_name = getenv("USER");

        if(user_name == nullptr)
          {
            user_name = getenv("LOGNAME");
          }

        if(user_name == nullptr)
          {
            std::cout << "can't get USER/LOGNAME , disable timeshare timetamp" << std::endl;
            pointt = InvalidTimeStampPtr();
          }else
          {
            std::string path_for_time_stamp = "/home/" + std::string(user_name) + "/timeshare";
            
            int fd = open( path_for_time_stamp.c_str(), O_RDWR);

            if (fd < 0)
              {
                std::cerr<<"open timeshared failed"<<std::endl;

                pointt = InvalidTimeStampPtr();
              }else
              {
                pointt = reinterpret_cast<time_stamp *>(
                      mmap(NULL,sizeof(time_stamp),PROT_READ | PROT_WRITE,MAP_SHARED,fd,0));
                
                if (pointt == InvalidTimeStampPtr())
                  {
                    std::cerr<<"mmap timeshared faild" << std::endl;
                  }
                  close(fd);
              }
          }
      }

    SetupSignalHandler();

    MV_CC_DEVICE_INFO_LIST stDeviceList;

    memset(&stDeviceList,0,sizeof(MV_CC_DEVICE_INFO_LIST));
    nRet = MV_CC_EnumDevices(MV_GIGE_DEVICE | MV_USB_DEVICE, &stDeviceList);

    if(MV_OK !=nRet)
      {
        std::cerr<<"MV_CC_EnumDevices fail! nRet is :" << nRet << std::endl; 
        rclcpp::shutdown();
        return -1;
      }

    // ========================================================
    // 打印找到的Camera
    // ========================================================


    if (stDeviceList.nDeviceNum > 0)
    {
        for (unsigned int i = 0;i <stDeviceList.nDeviceNum; i++)
          {
              printf( "[device %d]:\n",i);


              MV_CC_DEVICE_INFO *pDeviceInfo =  stDeviceList.pDeviceInfo[i];

              if (pDeviceInfo == NULL)
              {
                  printf( "Device info is NULL for device %d\n", i);

                  rclcpp::shutdown();

                  return -1;
              }

              PrintDeviceInfo( pDeviceInfo);
          }
    }else
    {
        printf( "Find No Devices!\n");

        rclcpp::shutdown();

        return -1;
    }

    bool find_expect_camera = false;

    unsigned int nIndex = 0;

        // 多个相机时按SerialNumber选择
    if (stDeviceList.nDeviceNum > 1)
    {
        if (expect_serial_number.empty())
        {
            RCLCPP_ERROR(  g_node->get_logger(),  "Expected serial number is empty!");

            rclcpp::shutdown();

            return -1;
        }

        for (  unsigned int i = 0;i < stDeviceList.nDeviceNum; i++)
          {
            if (stDeviceList.pDeviceInfo[i] == NULL)
              {
                printf("Device info is NULL for device %d\n",i);

                continue;
              }

            std::string serial_number;

            // USB Camera
            if (stDeviceList.pDeviceInfo[i]->nTLayerType == MV_USB_DEVICE)
              {
                serial_number = std::string( reinterpret_cast<char *>( stDeviceList.pDeviceInfo[i]->SpecialInfo.stUsb3VInfo.chSerialNumber));
              }

            // GigE Camera
            else if ( stDeviceList.pDeviceInfo[i]->nTLayerType == MV_GIGE_DEVICE)
            {
                serial_number = std::string( reinterpret_cast<char *>( stDeviceList.pDeviceInfo[i]->SpecialInfo.stGigEInfo.chSerialNumber));
            }
            else
            {
                printf( "Unknown device type!\n");

                continue;
            }

            if (serial_number.empty())
            {
                printf( "Serial number is empty for device %d\n", i);

                continue;
            }

            //如果获取的序列号是指定的序列号则标记找到相机
            if ( expect_serial_number == serial_number)
            {
                find_expect_camera = true;

                nIndex = i;

                break;
            }
        }

        if (!find_expect_camera)
        {
            std::string msg = "Can not find the camera with serial number " + expect_serial_number;

            RCLCPP_ERROR_STREAM( g_node->get_logger(), msg.c_str());
            
            rclcpp::shutdown();

            return -1;
        }
    }
    else
    {
        // 只有一个Camera时直接选择
        nIndex = 0;
    }


    // ========================================================
    // 创建Camera Handle
    // ========================================================

    void *handle = nullptr;
    nRet =
        MV_CC_CreateHandle( &handle, stDeviceList.pDeviceInfo[ nIndex]);


    if (MV_OK != nRet)
    {
        printf( "MV_CC_CreateHandle fail! nRet [%x]\n", nRet);

        rclcpp::shutdown();

        return -1;
    }

        // ========================================================
    // 打开Camera
    // ========================================================

    nRet = MV_CC_OpenDevice(handle);

    if (MV_OK != nRet)
    {
        printf( "MV_CC_OpenDevice fail! nRet [%x]\n", nRet);

        MV_CC_DestroyHandle(handle);

        handle = NULL;

        rclcpp::shutdown();

        return -1;
    }
    // ========================================================
    // 初始化Camera触发模式和PixelFormat
    // ========================================================

    if (
        !InitCameraForContinuousGrab( handle, PixelFormat, trigger_enable))
      {
        RCLCPP_ERROR( g_node->get_logger(), "InitCameraForContinuousGrab failed.");

        MV_CC_CloseDevice( handle);

        MV_CC_DestroyHandle( handle);

        handle = NULL;

        rclcpp::shutdown();

        return -1;
    }

    // ========================================================
    // 设置曝光、Gain、Gamma等Camera参数
    // ========================================================

    setParams( handle, Params_file);

   // ========================================================
    //
    // download_img == true
    //
    // 先启动tcpdump
    //
    // tcpdump参数：
    //
    // TcpdumpInterface
    // TcpdumpPcapPath
    // TcpdumpPcapName
    // TcpdumpFilter
    //
    // 全部在tcpdump_capture.hpp中从相同YAML读取。
    //
    // ========================================================

    if (download_img)
    {
        // 读取tcpdump参数
        if (!tcpdump.loadParams(Params))
        {
            RCLCPP_ERROR( g_node->get_logger(), "Load tcpdump Params failed.");

            MV_CC_CloseDevice( handle);

            MV_CC_DestroyHandle( handle);

            handle = NULL;

            rclcpp::shutdown();

            return -1;
        }

      if (!tcpdump.start())
        {
            RCLCPP_ERROR( g_node->get_logger(), "Start tcpdump failed.");

            MV_CC_CloseDevice( handle);

            MV_CC_DestroyHandle( handle);

            handle = NULL;

            rclcpp::shutdown();

            return -1;
        }

        RCLCPP_INFO( g_node->get_logger(), "tcpdump started successfully, " "now start camera grabbing.");
    }

    RCLCPP_INFO( g_node->get_logger(), "Finish all Params set! Start grabbing...");


    nRet = MV_CC_StartGrabbing( handle);

    // ========================================================
    // Camera启动失败
    // ========================================================

    if (MV_OK != nRet)
    {
        RCLCPP_ERROR( g_node->get_logger(), "MV_CC_StartGrabbing failed, nRet = 0x%x", nRet);

        // 下载模式下停止tcpdump
        if (download_img)
        {
            tcpdump.stop();

            tcpdump.join();
        }


        MV_CC_CloseDevice( handle);

        MV_CC_DestroyHandle( handle);

        handle = NULL;

        rclcpp::shutdown();

        return -1;
    }

    RCLCPP_INFO( g_node->get_logger(), "MV_CC_StartGrabbing success");

    // ========================================================
    // 创建Camera WorkThread
    // ========================================================

    pthread_t nThreadID = 0;


    nRet = pthread_create( &nThreadID, NULL, WorkThread, handle);

                // ========================================================
    // Camera线程创建失败
    // ========================================================

    if (nRet != 0)
    {
        RCLCPP_ERROR( g_node->get_logger(), "Camera WorkThread create failed, ret=%d", nRet);

        // 停止Camera SDK
        MV_CC_StopGrabbing( handle);

        // 下载模式同时停止tcpdump
        if (download_img)
        {
            tcpdump.stop();

            tcpdump.join();
        }


        MV_CC_CloseDevice( handle);


        MV_CC_DestroyHandle( handle);


        handle = NULL;

        rclcpp::shutdown();

        return -1;
    }

        // ========================================================
    // 主线程循环
    // ========================================================

    rclcpp::Rate loop_rate (10);

    while ( !exit_flag && rclcpp::ok())
    {
        // ====================================================
        // 原ROS模式保持原来的spin_some()
        // ====================================================

        if (!download_img)
        {
            rclcpp::spin_some(
                g_node);
        }

        // download_img=true时没有Image Topic需要spin，
        // 主线程只保持程序运行。
        loop_rate.sleep();
    }


    // ========================================================
    // Ctrl+C以后开始退出
    // ========================================================

    exit_flag = true;


      // ========================================================
    // 先停止Camera
    // ========================================================

    if (handle != NULL)
    {
        RCLCPP_INFO( g_node->get_logger(), "Before MV_CC_StopGrabbing");

        nRet = MV_CC_StopGrabbing( handle);

        RCLCPP_INFO( g_node->get_logger(), "After MV_CC_StopGrabbing, nRet = 0x%x", nRet);
    }


    // ========================================================
    // 等待Camera WorkThread退出
    // ========================================================

    if (nThreadID)
    {
        pthread_join( nThreadID, NULL);

        RCLCPP_INFO( g_node->get_logger(), "Camera worker thread joined.");
    }


    // ========================================================
    // download_img=true
    //
    // Camera完全停止以后再停止tcpdump。
    //
    // 这样PCAP开始时间早于Camera，
    // PCAP结束时间晚于Camera。
    // ========================================================

    if (download_img)
    {
        // 给tcpdump发送SIGINT
        tcpdump.stop();


        // 等待tcpdump正常flush并关闭PCAP
        tcpdump.join();


        RCLCPP_INFO( g_node->get_logger(), "Tcpdump stopped.");


        RCLCPP_INFO( g_node->get_logger(), "Camera images saved in: %s", image_save_dir_.c_str());


        RCLCPP_INFO( g_node->get_logger(), "LiDAR PCAP saved in: %s", tcpdump.pcapFile().c_str());
    }

    // ========================================================
    // 关闭Camera设备
    // ========================================================

    if (handle != NULL)
    {
        RCLCPP_INFO( g_node->get_logger(), "Before MV_CC_CloseDevice");


        nRet = MV_CC_CloseDevice( handle);


        RCLCPP_INFO( g_node->get_logger(), "After MV_CC_CloseDevice, nRet = 0x%x", nRet);


        RCLCPP_INFO( g_node->get_logger(), "Before MV_CC_DestroyHandle");


        nRet = MV_CC_DestroyHandle( handle);


        RCLCPP_INFO( g_node->get_logger(), "After MV_CC_DestroyHandle, nRet = 0x%x", nRet);


        handle = NULL;
    }
    // ========================================================
    // 释放timeshare
    //
    // download_img=true时pointt无效，
    // 所以不会进入。
    // ========================================================

    if (IsValidTimeStampPtr())
    {
        munmap( pointt, sizeof( time_stamp));

        pointt = InvalidTimeStampPtr();
    }


    // ========================================================
    // 关闭ROS2
    // ========================================================

    rclcpp::shutdown();


    return 0;
}