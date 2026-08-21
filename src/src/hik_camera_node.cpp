#include "MvCameraControl.h"

#include "tcpdump_capture.hpp"

#include <opencv2/opencv.hpp>

#include <signal.h>

#include <cstdlib>
#include <cstring>

#include <iostream>
#include <string>
#include <vector>

#include <filesystem>
#include <fstream>
#include <chrono>


// ============================================================
// Ctrl+C退出标志
//
// sig_atomic_t适合在signal handler中修改。
// ============================================================

volatile sig_atomic_t exit_flag =
    0;


enum PixelFormat : unsigned int
{
    // 0
    RGB8 =
        0x02180014,

    // 1
    BayerRG8 =
        0x01080009,

    // 2
    BayerRG12Packed =
        0x010C002B,

    // 3
    BayerGB12Packed =
        0x010C002C,

    // 4
    BayerGB8 =
        0x0108000A
};


const std::vector<PixelFormat> PIXEL_FORMAT =
{
    RGB8,

    BayerRG8,

    BayerRG12Packed,

    BayerGB12Packed,

    BayerGB8
};


// ============================================================
// 获取当前主机系统时间
//
// 单位：ns
//
// 这个时间不是Camera硬件触发时间，
// 只是主机成功收到这一帧之后记录的系统时间。
//
// 可以用于后期诊断和辅助分析。
// ============================================================

static int64_t GetSystemTimeNs()
{
    return
        std::chrono::duration_cast<
            std::chrono::nanoseconds>(
                std::chrono::system_clock::now()
                    .time_since_epoch())
            .count();
}

static void SignalHandler(
    int signal)
{
    if (signal == SIGINT)
    {
        exit_flag =
            1;
    }
}



static void SetupSignalHandler()
{
    struct sigaction handler;


    memset(
        &handler,
        0,
        sizeof(handler));


    handler.sa_handler =
        SignalHandler;


    sigemptyset(
        &handler.sa_mask);


    handler.sa_flags =
        0;


    sigaction(
        SIGINT,
        &handler,
        nullptr);
}


// ============================================================
// 创建Camera RAW保存目录
// ============================================================

static bool PrepareRawDirectory(
    const std::string &path)
{
    if (path.empty())
    {
        std::cerr
            << "CameraRawSavePath is empty."
            << std::endl;

        return false;
    }


    std::error_code ec;


    std::filesystem::create_directories(
        path,
        ec);


    if (ec)
    {
        std::cerr
            << "Create camera raw directory failed: "
            << path
            << ", error="
            << ec.message()
            << std::endl;

        return false;
    }


    return true;
}

static bool PrintDeviceInfo(
    MV_CC_DEVICE_INFO *device)
{
    if (device == nullptr)
    {
        return false;
    }



    if (
        device->nTLayerType
        ==
        MV_GIGE_DEVICE)
    {
        const int ip1 =
            (
                device
                    ->SpecialInfo
                    .stGigEInfo
                    .nCurrentIp
                &
                0xff000000)
            >>
            24;


        const int ip2 =
            (
                device
                    ->SpecialInfo
                    .stGigEInfo
                    .nCurrentIp
                &
                0x00ff0000)
            >>
            16;


        const int ip3 =
            (
                device
                    ->SpecialInfo
                    .stGigEInfo
                    .nCurrentIp
                &
                0x0000ff00)
            >>
            8;


        const int ip4 =
            device
                ->SpecialInfo
                .stGigEInfo
                .nCurrentIp
            &
            0x000000ff;


        std::cout
            << "Device Model Name: "
            << device
                   ->SpecialInfo
                   .stGigEInfo
                   .chModelName
            << std::endl;


        std::cout
            << "IP: "
            << ip1
            << "."
            << ip2
            << "."
            << ip3
            << "."
            << ip4
            << std::endl;


        std::cout
            << "Serial Number: "
            << device
                   ->SpecialInfo
                   .stGigEInfo
                   .chSerialNumber
            << std::endl;
    }
    else if (
        device->nTLayerType
        ==
        MV_USB_DEVICE)
    {
        std::cout
            << "Device Model Name: "
            << device
                   ->SpecialInfo
                   .stUsb3VInfo
                   .chModelName
            << std::endl;


        std::cout
            << "Serial Number: "
            << device
                   ->SpecialInfo
                   .stUsb3VInfo
                   .chSerialNumber
            << std::endl;
    }
    else
    {
        return false;
    }


    return true;
}



static std::string GetSerialNumber(
    MV_CC_DEVICE_INFO *device)
{
    if (device == nullptr)
    {
        return "";
    }


    if (
        device->nTLayerType
        ==
        MV_USB_DEVICE)
    {
        return std::string(
            reinterpret_cast<char *>(
                device
                    ->SpecialInfo
                    .stUsb3VInfo
                    .chSerialNumber));
    }


    if (
        device->nTLayerType
        ==
        MV_GIGE_DEVICE)
    {
        return std::string(
            reinterpret_cast<char *>(
                device
                    ->SpecialInfo
                    .stGigEInfo
                    .chSerialNumber));
    }


    return "";
}


static bool ConfigureCameraFormat(
    void *handle,
    int &pixel_format_index,
    int trigger_enable)
{
    int ret = MV_OK;

    if (trigger_enable)
    {
        ret =
            MV_CC_SetEnumValue(
                handle,
                "TriggerMode",
                1);


        if (ret != MV_OK)
        {
            std::cerr
                << "Set TriggerMode ON failed: 0x"
                << std::hex
                << ret
                << std::dec
                << std::endl;

            return false;
        }


        // STM32外部脉冲接Line0
        ret =
            MV_CC_SetEnumValue(
                handle,
                "TriggerSource",
                MV_TRIGGER_SOURCE_LINE0);


        if (ret != MV_OK)
        {
            std::cerr
                << "Set TriggerSource Line0 failed: 0x"
                << std::hex
                << ret
                << std::dec
                << std::endl;

            return false;
        }


        std::cout
            << "TriggerMode ON, source Line0."
            << std::endl;
    }
    else
    {
        ret =
            MV_CC_SetEnumValue(
                handle,
                "TriggerMode",
                0);


        if (ret != MV_OK)
        {
            std::cerr
                << "Set TriggerMode OFF failed: 0x"
                << std::hex
                << ret
                << std::dec
                << std::endl;

            return false;
        }


        std::cout
            << "TriggerMode OFF."
            << std::endl;
    }

    if (
        pixel_format_index < 0
        ||
        pixel_format_index >=
            static_cast<int>(
                PIXEL_FORMAT.size()))
    {
        std::cerr
            << "Invalid PixelFormat index="
            << pixel_format_index
            << ", use BayerGB8(index=4)."
            << std::endl;


        pixel_format_index =
            4;
    }


    // ========================================================
    // 设置Camera真正输出的数据格式
    //
    // 以后camera.raw保存的就是这里输出的原始字节。
    // ========================================================

    ret =
        MV_CC_SetEnumValue(
            handle,
            "PixelFormat",
            static_cast<unsigned int>(
                PIXEL_FORMAT[
                    pixel_format_index]));


    if (ret != MV_OK)
    {
        std::cerr
            << "Set PixelFormat failed: 0x"
            << std::hex
            << ret
            << std::dec
            << std::endl;

        return false;
    }


    std::cout
        << "PixelFormat index="
        << pixel_format_index
        << ", value=0x"
        << std::hex
        << static_cast<unsigned int>(
               PIXEL_FORMAT[
                   pixel_format_index])
        << std::dec
        << std::endl;


    return true;
}


// ============================================================
// 设置曝光/Gain/Gamma
// ============================================================

static bool ConfigureCameraParams(
    void *handle,
    const cv::FileStorage &params)
{
    const int exposure_auto_mode =
        params["ExposureAutoMode"];


    const int exposure_time =
        params["ExposureTime"];


    const int exposure_lower =
        params["AutoExposureTimeLower"];


    const int exposure_upper =
        params["AutoExposureTimeUpper"];


    const int gain_auto =
        params["GainAuto"];


    const float gain =
        params["Gain"];


    const int gamma_selector =
        params["GammaSelector"];


    const float gamma =
        params["Gamma"];


    int ret =
        MV_OK;


    // ========================================================
    // Exposure
    // ========================================================

    ret =
        MV_CC_SetExposureAutoMode(
            handle,
            exposure_auto_mode);


    if (ret != MV_OK)
    {
        std::cerr
            << "Set ExposureAutoMode failed: 0x"
            << std::hex
            << ret
            << std::dec
            << std::endl;
    }


    // 自动曝光
    if (exposure_auto_mode == 2)
    {
        ret =
            MV_CC_SetAutoExposureTimeLower(
                handle,
                exposure_lower);


        if (ret != MV_OK)
        {
            std::cerr
                << "Set AutoExposureTimeLower failed."
                << std::endl;
        }


        ret =
            MV_CC_SetAutoExposureTimeUpper(
                handle,
                exposure_upper);


        if (ret != MV_OK)
        {
            std::cerr
                << "Set AutoExposureTimeUpper failed."
                << std::endl;
        }
    }

    // 固定曝光
    else if (exposure_auto_mode == 0)
    {
        ret =
            MV_CC_SetExposureTime(
                handle,
                exposure_time);


        if (ret != MV_OK)
        {
            std::cerr
                << "Set ExposureTime failed."
                << std::endl;
        }
    }


    // ========================================================
    // Gain
    // ========================================================

    ret =
        MV_CC_SetEnumValue(
            handle,
            "GainAuto",
            gain_auto);


    if (ret != MV_OK)
    {
        std::cerr
            << "Set GainAuto failed."
            << std::endl;
    }


    if (gain_auto == 0)
    {
        ret =
            MV_CC_SetGain(
                handle,
                gain);


        if (ret != MV_OK)
        {
            std::cerr
                << "Set Gain failed."
                << std::endl;
        }
    }


    // ========================================================
    // Gamma
    // ========================================================

    ret =
        MV_CC_SetGammaSelector(
            handle,
            gamma_selector);


    if (ret != MV_OK)
    {
        std::cerr
            << "Set GammaSelector failed."
            << std::endl;
    }


    ret =
        MV_CC_SetGamma(
            handle,
            gamma);


    if (ret != MV_OK)
    {
        std::cerr
            << "Set Gamma failed."
            << std::endl;
    }


    return true;
}


// ============================================================
// main
// ============================================================

int main(
    int argc,
    char **argv)
{
    SetupSignalHandler();


    int ret = MV_OK;
    
    std::string params_file;


    if (argc > 1)
    {
        params_file =
            argv[1];
    }
    else
    {
        params_file =
            std::string(
                CMAKE_CURRENT_SOURCE_DIR)
            +
            "/config/params_2.yaml";
    }


    cv::FileStorage params(
        params_file,
        cv::FileStorage::READ);


    if (!params.isOpened())
    {
        std::cerr
            << "Open params failed: "
            << params_file
            << std::endl;

        return -1;
    }


    // ========================================================
    // Camera参数
    // ========================================================

    std::string serial_number;


    if (!params["SerialNumber"].empty())
    {
        params["SerialNumber"]
            >>
            serial_number;
    }


    int trigger_enable =
        params["TriggerEnable"];


    int pixel_format_index =
        params["PixelFormat"];


    // ========================================================
    // Camera RAW保存路径
    // ========================================================

    std::string camera_raw_path;


    if (!params["CameraRawSavePath"].empty())
    {
        params["CameraRawSavePath"]
            >>
            camera_raw_path;
    }


    if (!PrepareRawDirectory(
            camera_raw_path))
    {
        return -1;
    }


    // RAW主文件名
    std::string camera_raw_name =
        "camera.raw";


    if (!params["CameraRawFileName"].empty())
    {
        params["CameraRawFileName"]
            >>
            camera_raw_name;
    }


    // metadata文件
    std::string frame_info_name =
        "frame_info.csv";


    if (!params["CameraFrameInfoName"].empty())
    {
        params["CameraFrameInfoName"]
            >>
            frame_info_name;
    }


    // ========================================================
    // 每多少帧flush一次
    //
    // 1：
    //      每帧flush，安全性最高
    //
    // 10：
    //      磁盘效率更好
    // ========================================================

    int flush_every_n_frames =
        10;


    if (!params["CameraFlushEveryNFrames"].empty())
    {
        params["CameraFlushEveryNFrames"]
            >>
            flush_every_n_frames;
    }


    if (flush_every_n_frames <= 0)
    {
        flush_every_n_frames =
            10;
    }


    // ========================================================
    // 完整RAW和CSV路径
    // ========================================================

    const std::string camera_raw_file_path =
        (
            std::filesystem::path(
                camera_raw_path)
            /
            camera_raw_name
        ).string();


    const std::string frame_info_file_path =
        (
            std::filesystem::path(
                camera_raw_path)
            /
            frame_info_name
        ).string();


    // ========================================================
    // 先打开Camera RAW文件
    //
    // 整个采集过程中只open一次。
    //
    // 不再每帧创建文件。
    // ========================================================

    std::ofstream camera_raw_file(
        camera_raw_file_path,
        std::ios::binary
        |
        std::ios::out
        |
        std::ios::trunc);


    if (!camera_raw_file.is_open())
    {
        std::cerr
            << "Open camera raw file failed: "
            << camera_raw_file_path
            << std::endl;

        return -1;
    }


    // ========================================================
    // metadata
    // ========================================================

    std::ofstream frame_info_file(
        frame_info_file_path,
        std::ios::out
        |
        std::ios::trunc);


    if (!frame_info_file.is_open())
    {
        std::cerr
            << "Open frame info failed: "
            << frame_info_file_path
            << std::endl;

        return -1;
    }


    // ========================================================
    // CSV：
    //
    // frame_count:
    //      本程序成功接收到的第几帧
    //
    // sdk_frame:
    //      海康SDK nFrameNum
    //
    // file_offset:
    //      当前帧在camera.raw中的起始位置
    //
    // frame_len:
    //      从file_offset开始需要读取多少字节
    //
    // host_receive_ns:
    //      主机成功收到这一帧后的系统时间
    // ========================================================

    frame_info_file
        << "frame_count,"
        << "sdk_frame,"
        << "width,"
        << "height,"
        << "frame_len,"
        << "pixel_type,"
        << "file_offset,"
        << "host_receive_ns"
        << "\n";


    // ========================================================
    // 枚举Camera
    // ========================================================

    MV_CC_DEVICE_INFO_LIST device_list;


    memset(
        &device_list,
        0,
        sizeof(device_list));


    ret = MV_CC_EnumDevices(
            MV_USB_DEVICE,
            &device_list);


    if (ret != MV_OK)
    {
        std::cerr
            << "EnumDevices failed."
            << std::endl;


        return -1;
    }

    std::cout
        << "USB camera count = "
        << device_list.nDeviceNum
        << std::endl;

    // 打印所有Camera
    for (
        unsigned int i = 0; i < device_list.nDeviceNum; ++i)
    {
        MV_CC_DEVICE_INFO *device =
            device_list.pDeviceInfo[i];


        if (device == nullptr)
        {
            continue;
        }      
        
        std::cout
                << "\n[Camera "
                << i
                << "]"
                << std::endl;


        if (
            device->nTLayerType
            ==
            MV_USB_DEVICE)
        {
            std::cout
                << "Model        : "
                << device
                    ->SpecialInfo
                    .stUsb3VInfo
                    .chModelName
                << std::endl;


            std::cout
                << "SerialNumber : "
                << device
                    ->SpecialInfo
                    .stUsb3VInfo
                    .chSerialNumber
                << std::endl;


            std::cout
                << "UserName     : "
                << device
                    ->SpecialInfo
                    .stUsb3VInfo
                    .chUserDefinedName
                << std::endl;
        }
        
    }


    // ========================================================
    // Camera选择
    // ========================================================

    unsigned int camera_index =
        0;


    if (device_list.nDeviceNum > 1)
    {
        bool found =
            false;


        for (
            unsigned int i = 0;
            i < device_list.nDeviceNum;
            ++i)
        {

            std::cout
                << "\n[Camera "
                << i
                << "]"
                << std::endl;


            PrintDeviceInfo(
                device_list.pDeviceInfo[i]);
        }


        if (!found)
        {
            std::cerr
                << "Cannot find camera serial: "
                << serial_number
                << std::endl;

            return -1;
        }
    }


    // ========================================================
    // Create Handle
    // ========================================================

    void *handle =
        nullptr;


    ret =
        MV_CC_CreateHandle(
            &handle,
            device_list.pDeviceInfo[
                camera_index]);


    if (ret != MV_OK)
    {
        std::cerr
            << "CreateHandle failed."
            << std::endl;

        return -1;
    }


    // ========================================================
    // Open Camera
    // ========================================================

    ret =
        MV_CC_OpenDevice(
            handle);


    if (ret != MV_OK)
    {
        std::cerr
            << "OpenDevice failed."
            << std::endl;


        MV_CC_DestroyHandle(
            handle);


        return -1;
    }


    // ========================================================
    // Camera格式和触发
    // ========================================================

    if (!ConfigureCameraFormat(
            handle,
            pixel_format_index,
            trigger_enable))
    {
        MV_CC_CloseDevice(
            handle);


        MV_CC_DestroyHandle(
            handle);


        return -1;
    }


    ConfigureCameraParams(
        handle,
        params);


    // ========================================================
    // PayloadSize
    // ========================================================

    MVCC_INTVALUE payload;


    memset(
        &payload,
        0,
        sizeof(payload));


    ret =
        MV_CC_GetIntValue(
            handle,
            "PayloadSize",
            &payload);


    if (ret != MV_OK)
    {
        std::cerr
            << "Get PayloadSize failed."
            << std::endl;


        MV_CC_CloseDevice(
            handle);


        MV_CC_DestroyHandle(
            handle);


        return -1;
    }


    // ========================================================
    // 整个程序只创建一次RAW接收buffer
    // ========================================================

    std::vector<unsigned char> raw_buffer(
        static_cast<std::size_t>(
            payload.nCurValue));


    std::cout
        << "PayloadSize="
        << payload.nCurValue
        << " bytes"
        << std::endl;


    // ========================================================
    // TCPDUMP
    //
    // 无pthread。
    // ========================================================

    TcpdumpCapture tcpdump;


    if (!tcpdump.loadParams(
            params))
    {
        std::cerr
            << "Load tcpdump params failed."
            << std::endl;


        MV_CC_CloseDevice(
            handle);


        MV_CC_DestroyHandle(
            handle);


        return -1;
    }


    // ========================================================
    // 先启动LiDAR PCAP
    // ========================================================

    if (!tcpdump.start())
    {
        std::cerr
            << "Start tcpdump failed."
            << std::endl;


        MV_CC_CloseDevice(
            handle);


        MV_CC_DestroyHandle(
            handle);


        return -1;
    }


    // ========================================================
    // tcpdump运行后，
    // 再启动Camera。
    // ========================================================

    ret =
        MV_CC_StartGrabbing(
            handle);


    if (ret != MV_OK)
    {
        std::cerr
            << "Start Camera failed."
            << std::endl;


        tcpdump.stop();

        tcpdump.wait();


        MV_CC_CloseDevice(
            handle);


        MV_CC_DestroyHandle(
            handle);


        return -1;
    }


    std::cout
        << "\n======================================"
        << std::endl;


    std::cout
        << "LiDAR PCAP + Camera RAW capture started"
        << std::endl;


    std::cout
        << "Camera RAW : "
        << camera_raw_file_path
        << std::endl;


    std::cout
        << "Frame Info : "
        << frame_info_file_path
        << std::endl;


    std::cout
        << "LiDAR PCAP : "
        << tcpdump.pcapFile()
        << std::endl;


    std::cout
        << "Press Ctrl+C to stop"
        << std::endl;


    std::cout
        << "======================================\n"
        << std::endl;


    // ========================================================
    // Camera采集
    // ========================================================

    uint64_t frame_count =
        0;


    uint32_t last_sdk_frame =
        0;


    bool have_last_sdk_frame =
        false;


    MV_FRAME_OUT_INFO_EX frame_info;


    while (!exit_flag)
    {
        // ====================================================
        // 如果tcpdump异常退出，
        //
        // Camera也停止记录。
        //
        // 避免最后生成一段只有Camera、
        // 没有LiDAR PCAP的数据。
        // ====================================================

        if (!tcpdump.isRunning())
        {
            std::cerr
                << "tcpdump exited unexpectedly, "
                << "stop camera capture."
                << std::endl;

            break;
        }


        memset(
            &frame_info,
            0,
            sizeof(frame_info));


        // ====================================================
        // Camera RAW
        //
        // ====================================================

        ret =
            MV_CC_GetOneFrameTimeout(
                handle,
                raw_buffer.data(),
                static_cast<unsigned int>(
                    raw_buffer.size()),
                &frame_info,
                1000);


        if (ret != MV_OK)
        {
            // 外部触发模式下没有触发时，
            // timeout并不一定代表严重错误。
            continue;
        }


        // 获取到数据后的主机时间
        const int64_t host_receive_ns =
            GetSystemTimeNs();


        frame_count++;


        // ====================================================
        // 检查SDK帧号是否连续
        // ========================================================

        if (have_last_sdk_frame)
        {
            const uint32_t expected =
                last_sdk_frame
                +
                1;


            if (
                frame_info.nFrameNum
                !=
                expected)
            {
                std::cerr
                    << "[WARN] Camera SDK frame discontinuity: "
                    << "previous="
                    << last_sdk_frame
                    << ", current="
                    << frame_info.nFrameNum
                    << std::endl;
            }
        }


        last_sdk_frame =
            frame_info.nFrameNum;


        have_last_sdk_frame =
            true;


        // ====================================================
        // 安全检查
        // ========================================================

        if (
            frame_info.nFrameLen
            >
            raw_buffer.size())
        {
            std::cerr
                << "Invalid frame length: "
                << frame_info.nFrameLen
                << " > buffer "
                << raw_buffer.size()
                << std::endl;

            break;
        }


        // ====================================================
        // 当前帧在camera.raw中的开始位置
        // ========================================================

        const std::streamoff file_offset =
            static_cast<std::streamoff>(
                camera_raw_file.tellp());


        if (file_offset < 0)
        {
            std::cerr
                << "camera.raw tellp() failed."
                << std::endl;

            break;
        }


        // ====================================================
        // 直接写Camera SDK原始数据
        //
        // 核心只有这一层：
        //
        // raw_buffer.data()
        // +
        // frame_info.nFrameLen
        // ========================================================

        camera_raw_file.write(
            reinterpret_cast<const char *>(
                raw_buffer.data()),
            static_cast<std::streamsize>(
                frame_info.nFrameLen));


        if (!camera_raw_file.good())
        {
            std::cerr
                << "Write camera.raw failed."
                << std::endl;

            break;
        }


        // ====================================================
        // 保存帧索引
        // ========================================================

        frame_info_file
            << frame_count
            << ","

            << frame_info.nFrameNum
            << ","

            << frame_info.nWidth
            << ","

            << frame_info.nHeight
            << ","

            << frame_info.nFrameLen
            << ","

            << "0x"
            << std::hex
            << static_cast<unsigned long>(
                   frame_info.enPixelType)
            << std::dec
            << ","

            << file_offset
            << ","

            << host_receive_ns

            << "\n";


        // ====================================================
        // 定期flush
        //
        // 避免每帧都flush造成过多系统调用。
        // ========================================================

        if (
            frame_count
            %
            static_cast<uint64_t>(
                flush_every_n_frames)
            ==
            0)
        {
            camera_raw_file.flush();

            frame_info_file.flush();
        }


        // ====================================================
        // 降低终端打印开销
        //
        // 每10帧打印一次。
        // ========================================================

        if (
            frame_count
            %
            10
            ==
            0)
        {
            std::cout
                << "Camera frame="
                << frame_count

                << ", sdk="
                << frame_info.nFrameNum

                << ", bytes="
                << frame_info.nFrameLen

                << ", offset="
                << file_offset

                << std::endl;
        }
    }


    // ========================================================
    // 停止顺序
    //
    // 1 Camera
    // 2 flush RAW
    // 3 tcpdump SIGINT
    // 4 waitpid
    // ========================================================

    std::cout
        << "\nStopping capture..."
        << std::endl;


    // Camera先停
    MV_CC_StopGrabbing(
        handle);


    // RAW完整落盘
    camera_raw_file.flush();

    frame_info_file.flush();


    camera_raw_file.close();

    frame_info_file.close();


    // LiDAR最后停止
    tcpdump.stop();

    tcpdump.wait();


    // Camera关闭
    MV_CC_CloseDevice(
        handle);


    MV_CC_DestroyHandle(
        handle);


    handle =
        nullptr;


    std::cout
        << "\nCapture finished."
        << std::endl;


    std::cout
        << "Camera frames : "
        << frame_count
        << std::endl;


    std::cout
        << "Camera RAW    : "
        << camera_raw_file_path
        << std::endl;


    std::cout
        << "Frame index   : "
        << frame_info_file_path
        << std::endl;


    std::cout
        << "LiDAR PCAP    : "
        << tcpdump.pcapFile()
        << std::endl;


    return 0;
}