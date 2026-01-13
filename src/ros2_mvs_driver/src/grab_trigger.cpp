#include "MvCameraControl.h"
#include <bits/types/FILE.h>
#include <bits/types/struct_timespec.h>
#include <cstdint>
#include <ctime>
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

time_stamp *point = nullptr;         //时间戳指针

enum PixelFormal : unsigned int {
    RGB8 = 0x02180014,
    BayerRG8 = 0x01080009,
    BayerRG12Packed = 0x010C002B,
    BayerGB12Packed = 0x010C002C,
    BayerGB8 = 0x0108000A
};

bool is_undistorted = true;     //是否进行畸变矫正
bool exit_flag = false;         //退出标志  

int width ,height;              //图像宽度，高度
image_transport::Publisher::shared_ptr pub_ = nullptr;  //图像发布器

std::vector<PixelFormal> PIXEL_FORMAL = {RGB8, BayerRG8, BayerRG12Packed, BayerGB12Packed, BayerGB8};

std::string ExposureAutostr[3] = {"Off", "Once", "Continuous"};
std::string GainModeStr[3] = {"Manual", "Auto", "One-Push"};
std::string GammaSelectorStr[3] = {"User", "SRGB", "Linear"};
std::string BalanceWhiteAutoStr[3] = {"Off", "Once", "Continuous"};

float image_scale = 0.0;
int trigger_enable = 0;

bool printDeviceInfo(MV_CC_DEVICE_INFO* pstDevInfo) {
    if(NULL == pstDevInfo) {
        printf("NULL pointer\n");
        return false;
    }

    if(pstDevInfo->nTLayerType == MV_GIGE_DEVICE) {
        int nIp1 = ((pstDevInfo->SpecialInfo.stGigEInfo.nCurrentIp & 0xff000000) >> 24);
        int nIp2 = ((pstDevInfo->SpecialInfo.stGigEInfo.nCurrentIp & 0x00ff0000) >> 16);
        int nIp3 = ((pstDevInfo->SpecialInfo.stGigEInfo.nCurrentIp & 0x0000ff00) >> 8);
        int nIp4 = (pstDevInfo->SpecialInfo.stGigEInfo.nCurrentIp & 0x000000ff);
        printf("GigE device, IP address: %d.%d.%d.%d\n", nIp1, nIp2, nIp3, nIp4);
        printf("Device model: %s\n", pstDevInfo->SpecialInfo.stGigEInfo.chModelName);
        printf("Device serial number: %s\n", pstDevInfo->SpecialInfo.stGigEInfo.chSerialNumber);
        printf("Device firmware version: %s\n", pstDevInfo->SpecialInfo.stGigEInfo.chDeviceVersion);
        printf("Device hardware version: %s\n", pstDevInfo->SpecialInfo.stGigEInfo.chHardwareVersion);
    } 
    else if(pstDevInfo->nTLayerType == MV_USB3_DEVICE) {
        printf("not support \n");
    }
    return true;
}

void setParameters(void* handle , const std::string& config_path) {
   cv::FileStorage fs(config_path, cv::FileStorage::READ);

   if(!fs.isOpened()) {
    std::string error_message = "Failed to open config file: " + config_path;
    throw std::runtime_error(error_message);
   }

   fs["image_scale"] >> image_scale;

   int ExposureTimeLower = fs["AutoExposureTimeLower"] ;
   int ExposureTimeUpper = fs["AutoExposureTimeUpper"] ;   // 曝光参数读取
   int ExposureTime = fs["ExposureTime"] ;
   int ExposureAutoMode = fs["ExposureAutoMode"] ;

   int GainMode = fs["GainMode"] ;
   int Gain = fs["Gain"] ;              //  增益参数读取
   int Gamma = fs["Gamma"] ;
   int GammaSelector = fs["GammaSelector"] ;

   int BalanceWhiteAuto = fs["BalanceWhiteAuto"] ;   //白平衡模式

   int nret;

   //设置曝光模式
   nret = MV_CC_SetExposureAutoMode(handle, ExposureAutoMode);

   std::string msg = "ExposureAutoMode: " + ExposureAutostr[ExposureAutoMode];
  
   if(nret == MV_OK) {
    RCLCPP_INFO(rclcpp::get_logger("set ExposureAutoMode" + msg), msg.c_str());
   }
   else {
      if(ExposureAutoMode == 2) {
        RCLCPP_INFO(rclcpp::get_logger("failed to set ExposureAutoMode" + msg), msg.c_str());
   }
   };
   //自动曝光模式

   if(ExposureAutoMode == 2) {
    nret = MV_CC_SetExposureAutoTime(handle, ExposureTimeLower, ExposureTimeUpper);
    std::string msg_1 = "ExposureTimeLower: " + std::to_string(ExposureTimeLower) + " ExposureTimeUpper: " + std::to_string(ExposureTimeUpper);
    if(nret == MV_OK) {
      RCLCPP_INFO(rclcpp::get_logger("set ExposureTimeLower and ExposureTimeUpper" + msg_1.c_str()), msg.c_str());
    }
    else {
      RCLCPP_ERROR(rclcpp::get_logger("failed to set ExposureTimeLower and ExposureTimeUpper" + msg_1.c_str()), msg_1.c_str());
    }
   };

    if(ExposureAutoMode == 1) {
      nret = MV_CC_SetExposureTime(handle, ExposureTime);
      std::string msg_2 = "ExposureTime: " + std::to_string(ExposureTime);
      if(nret == MV_OK) {
        RCLCPP_INFO(rclcpp::get_logger("set ExposureTime" + msg_2.c_str()), msg_2.c_str());
      }
      else {
        RCLCPP_ERROR(rclcpp::get_logger("failed to set ExposureTime" + msg_2.c_str()), msg_2.c_str());
      }
    };

                                 //设置增益模式
    nret = MV_CC_SetGainMode(handle, GainMode);
    std::string msg_3 = "GainMode: " + GainModeStr[GainMode];
    if(nret == MV_OK) {
      RCLCPP_INFO(rclcpp::get_logger("set GainMode" + msg_3.c_str()), msg_3.c_str());
    }
    else {
      RCLCPP_ERROR(rclcpp::get_logger("failed to set GainMode" + msg_3.c_str()), msg_3.c_str());
    }
    };

    if(GainMode == 0) {
      nret = MV_CC_SetGain(handle, Gain);
      std::string msg_4 = "Gain: " + std::to_string(Gain);
      if(nret == MV_OK) {
        RCLCPP_INFO(rclcpp::get_logger("set Gain" + msg_4.c_str()), msg_4.c_str());
      }
      else {
        RCLCPP_ERROR(rclcpp::get_logger("failed to set Gain" + msg_4.c_str()), msg_4.c_str());
      }
    };
    if(GainMode == 1) {
      nret = MV_CC_SetGainAuto(handle, GainAuto);
      std::string msg_5 = "GainAuto: " + std::to_string(GainAuto);
      if(nret == MV_OK) {
        RCLCPP_INFO(rclcpp::get_logger("set GainAuto" + msg_5.c_str()), msg_5.c_str());
      }
      else {
        RCLCPP_ERROR(rclcpp::get_logger("failed to set GainAuto" + msg_5.c_str()), msg_5.c_str());
      }
    };

    if(GainMode == 2) {
      nret = MV_CC_SetGainOnce(handle, GainOnce);
      std::string msg_6 = "GainOnce: " + std::to_string(GainOnce);
      if(nret == MV_OK) {
        RCLCPP_INFO(rclcpp::get_logger("set GainOnce" + msg_6.c_str()), msg_6.c_str());
      }
      else {
        RCLCPP_ERROR(rclcpp::get_logger("failed to set GainOnce" + msg_6.c_str()), msg_6.c_str());
      }
    };


    
                                   //设置伽马模式
      nret = MV_CC_SetGammaSelector(handle, GammaSelector);
      std::string msg_7 = "GammaSelector: " + GammaSelectorStr[GammaSelector];
      if(nret == MV_OK) {
        RCLCPP_INFO(rclcpp::get_logger("set GammaSelector" + msg_7.c_str()), msg_7.c_str());
      }
      else {
        RCLCPP_ERROR(rclcpp::get_logger("failed to set GammaSelector" + msg_7.c_str()), msg_7.c_str());
      };
    
    if(GammaSelector == 0) {        
      nret = MV_CC_SetGamma(handle, Gamma);
      std::string msg_8 = "Gamma: " + std::to_string(Gamma);
      if(nret == MV_OK) {
        RCLCPP_INFO(rclcpp::get_logger("set Gamma" + msg_8.c_str()), msg_8.c_str());
      }
      else {
        RCLCPP_ERROR(rclcpp::get_logger("failed to set Gamma" + msg_8.c_str()), msg_8.c_str());
      }
    };
    
    if(GammaSelector == 1) {
      nret = MV_CC_SetGammaSRGB(handle, GammaSRGB);
      std::string msg_9 = "GammaSRGB: " + std::to_string(GammaSRGB);
      if(nret == MV_OK) {
        RCLCPP_INFO(rclcpp::get_logger("set GammaSRGB" + msg_9.c_str()), msg_9.c_str());
      }
      else {
        RCLCPP_ERROR(rclcpp::get_logger("failed to set GammaSRGB" + msg_9.c_str()), msg_9.c_str());
      }
    };
    
    if(GammaSelector == 2) {
      nret = MV_CC_SetGammaLinear(handle, GammaLinear);
      std::string msg_10 = "GammaLinear: " + std::to_string(GammaLinear);
      if(nret == MV_OK) {
        RCLCPP_INFO(rclcpp::get_logger("set GammaLinear" + msg_10.c_str()), msg_10.c_str());
      }
      else {
        RCLCPP_ERROR(rclcpp::get_logger("failed to set GammaLinear" + msg_10.c_str()), msg_10.c_str());
      }
    };
    




                                     //设置白平衡模式
    nret = MV_CC_SetBalanceWhiteAuto(handle, BalanceWhiteMode);
    std::string msg_11 = "BalanceWhiteAuto: " + BalanceWhiteAutoStr[BalanceWhiteAuto];
    if(nret == MV_OK) {
      RCLCPP_INFO(rclcpp::get_logger("set BalanceWhiteAuto" + msg_11.c_str()), msg_11.c_str());
    }
    else {
      RCLCPP_ERROR(rclcpp::get_logger("failed to set BalanceWhiteAuto" + msg_11.c_str()), msg_11.c_str());
    };
    
    if(BalanceWhiteMode == 0) {
      nret = MV_CC_SetBalanceWhiteOff(handle, BalanceWhiteOff);
      std::string msg_12 = "BalanceWhiteAuto: " + BalanceWhiteAutoStr[BalanceWhiteAuto];
      if(nret == MV_OK) {
        RCLCPP_INFO(rclcpp::get_logger("set BalanceWhiteAuto" + msg_12.c_str()), msg_12.c_str());
      }
      else {
        RCLCPP_ERROR(rclcpp::get_logger("failed to set BalanceWhiteAuto" + msg_12.c_str()), msg_12.c_str());
      }
    };
    if(BalanceWhiteMode == 1) {
      nret = MV_CC_SetBalanceWhiteOnce(handle, BalanceWhiteOnce);
      std::string msg_13 = "BalanceWhiteAuto: " + BalanceWhiteAutoStr[BalanceWhiteAuto];
      if(nret == MV_OK) {
        RCLCPP_INFO(rclcpp::get_logger("set BalanceWhiteAuto" + msg_13.c_str()), msg_13.c_str());
      }
      else {
        RCLCPP_ERROR(rclcpp::get_logger("failed to set BalanceWhiteAuto" + msg_13.c_str()), msg_13.c_str());
      }
    };
    if(BalanceWhiteMode == 2) {   
      nret = MV_CC_SetBalanceWhiteContinuous(handle, BalanceWhiteContinuous);
      std::string msg_14 = "BalanceWhiteAuto: " + BalanceWhiteAutoStr[BalanceWhiteAuto];
      if(nret == MV_OK) {
        RCLCPP_INFO(rclcpp::get_logger("set BalanceWhiteAuto" + msg_14.c_str()), msg_14.c_str());
      }
      else {
        RCLCPP_ERROR(rclcpp::get_logger("failed to set BalanceWhiteAuto" + msg_14.c_str()), msg_14.c_str());
      }
    };


    void signal_handler(int signal) {       //信号处理函数 ,获取ctrl + C 信号  ，
        if(signal == SIGINT) {
            RCLCPP_INFO(rclcpp::get_logger("SIGINT signal received"), "SIGINT signal received");
            exit_flag = true;
        }
    }

    void SetupSignalHandler() {
        struct sigaction sa;
        sa.sa_handler = signal_handler;                // 设置处理函数
        sigemptyset(&sa.sa_mask);                       // 清空信号掩码
        sa.sa_flags = 0;                                // 设置信号处理标志
        sigaction(SIGINT, &sa, NULL);                // 设置信号处理
    }

    static void *WorkerThread(void *pUser) {
        int nRet = MV_OK;

        MVCC_INTVALUE stparam;
        memRet = MV_CC_GetIntValue( &stParam , pUser ,"PayloadSize");
        if (MV_OK != nRet) {
          RCLPCPP_INFO(rclcpp::get_logger("Get PayloadSize fail! nRet [0x%x]\n"), nRet);
          return NULL;
        }

     
       MV_FRAME_OUT_INFO_EX stImageInfo = {0};                     //结构体函数清零   存储每一帧图像输出信息   = {0}结构体每个成员初始化
       MV_CC_PIXEL_CONVERT_PARAM stConvertParam = {0};             // 结构体函数清零    设置像素格式转换参数

       std::shared_ptr<unsigned char> pData = std::make_shared<unsigned char>(stParam.nCurValue * 3);
       std::shared_ptr<unsigned char> pDataForBGR = std::make_shared<unsigned char>(stParam.nCurValue * 3);

    }
while(!exit_flag ) {
    nRet = MV_CC_GetOneFrameTimeout(pUser, pData.get(), stParam.nCurValue * 3, &stImageInfo, 1000);  //获取一帧图像数据
    if (nRet == MV_OK) {
       rclcpp::Time rcv_time = rclcpp::Clock().now();
       if(trigger_enable && point != MAP_FAILED && point->low != 0) {          // 触发模式下，获取时间戳
        int64_t low = point->low;
        double trigger_time = low / 1000000000.0;
        rcv_time = rcv_time - rclcpp::Duration(trigger_time);
       }else {
        rcv_time = rcv_time - rclcpp::Duration(0.001);
       };

       // 像素格式转换
       stConvertParam.nWidth = stImageInfo.nWidth;
       stConvertParam.nHeight = stImageInfo.nHeight;
       stConvertParam.enSrcPixelType = stImageInfo.enPixelType;
       stConvertParam.pSrcData = pData.get();
       stConvertParam.nSrcDataLen = stParam.nCurValue * 3;
       stConvertParam.enDstPixelType = PixelFormal::RGB8;
       stConvertParam.pDstBuffer = pDataForBGR.get();
       stConvertParam.nDstLen = stParam.nCurValue * 3;
       stConvertParam.nDstBufferSize = stParam.nCurValue * 3;

       nRet = MV_CC_ConvertPixelType(pUser, &stConvertParam);  // 像素格式转换
       if (MV_OK != nRet) {
        RCLCPP_INFO(rclcpp::get_logger("Convert Pixel Type fail! nRet [0x%x]\n"), nRet);
        continue;
       }

       cv::Mat cv_image(stImageInfo.nHeight, stImageInfo.nWidth, CV_8UC3, pDataForBGR.get());   // 转换后的图像
       cv_image = cv_image.clone();                                                      // 复制图像  
       sensor_msgs::msg::Image::SharedPtr msg = cv_bridge::CvImage(std_msgs::msg::Header(), "bgr8", cv_image).toImageMsg();     
       msg->header.stamp = rcv_time;
       pub_->publish(msg);
    }
    else {
        RCLCPP_INFO(rclcpp::get_logger("Get One Frame Timeout fail! nRet [0x%x]\n"), nRet);
        continue;
    }

   };
    

 int main(int argc, char **argv) {
    rclcpp::init(argc, argv);   
    std::string config_path = argv[1];
    auto node = std::make_shared<rclcpp::Node>("grab_trigger");
    SetupSignalHandler();
    pub_ = node->create_publisher<sensor_msgs::msg::Image>("image_raw", 10);
    void* pUser = nullptr;
    int nRet = MV_CC_OpenDevice(MV_USB3_DEVICE, 0, &pUser);
    if (MV_OK != nRet) {
        RCLCPP_INFO(rclcpp::get_logger("Open Device fail! nRet [0x%x]\n"), nRet);
        return -1;
    }
    nRet = MV_CC_SetDeviceHandle(pUser);
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;       
 }
   