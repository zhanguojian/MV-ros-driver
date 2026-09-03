#include "sync_io.h"

#include "opencv2/opencv.hpp"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>


namespace
{

// ============================================================
// 配置文件中的相对路径：
//
// data/lidar/mid360.pcap
//
// 转换成：
//
// /home/leoz/mvs_ros2_driver/data/lidar/mid360.pcap
//
// 当前：
//
// CMAKE_CURRENT_SOURCE_DIR
// =
// /home/leoz/mvs_ros2_driver/src
// ============================================================

std::string resolveProjectPath(
    const std::string& path)
{
    const std::filesystem::path input(
        path);


    // 已经是绝对路径
    if (input.is_absolute())
    {
        return input
            .lexically_normal()
            .string();
    }


    // CMAKE_CURRENT_SOURCE_DIR:
    //
    // /home/leoz/mvs_ros2_driver/src
    //
    // parent_path():
    //
    // /home/leoz/mvs_ros2_driver

    const std::filesystem::path
        project_root =
            std::filesystem::path(
                CMAKE_CURRENT_SOURCE_DIR)
            .parent_path();


    return
        (
            project_root /
            input
        )
        .lexically_normal()
        .string();
}

} // namespace


int main(
    int argc,
    char** argv)
{
    (void)argc;
    (void)argv;


    // ========================================================
    // 日志
    // ========================================================

    const std::filesystem::path
        project_root =
            std::filesystem::path(
                CMAKE_CURRENT_SOURCE_DIR)
            .parent_path();


    const std::filesystem::path
        log_directory =
            project_root /
            "log";


    std::error_code ec;


    std::filesystem::create_directories(
        log_directory,
        ec);


    if (ec)
    {
        std::cerr
            << "无法创建log目录: "
            << log_directory.string()
            << ", "
            << ec.message()
            << std::endl;

        return 1;
    }


    const std::filesystem::path
        log_path =
            log_directory /
            "sync.log";


    static std::ofstream log_file;


    log_file.open(
        log_path,
        std::ios::out |
        std::ios::app);


    if (!log_file.is_open())
    {
        std::cerr
            << "无法打开日志文件: "
            << log_path.string()
            << std::endl;

        return 1;
    }


    // 所有cout/cerr写入日志
    std::cout.rdbuf(
        log_file.rdbuf());


    std::cerr.rdbuf(
        log_file.rdbuf());


    std::cout
        << "\n\n"
        << "=============================================="
        << std::endl;


    std::cout
        << "Start PCAP / Camera synchronization"
        << std::endl;


    std::cout
        << "=============================================="
        << std::endl;


    // ========================================================
    // 参数文件
    // ========================================================

    const std::string params_file =
        std::string(
            CMAKE_CURRENT_SOURCE_DIR)
        +
        "/config/params.yaml";


    cv::FileStorage params(
        params_file,
        cv::FileStorage::READ);


    if (!params.isOpened())
    {
        std::cerr
            << "open params failed: "
            << params_file
            << std::endl;

        return 1;
    }


    // ========================================================
    // 读取路径参数
    // ========================================================

    std::string pcap_path_raw;

    std::string input_csv_raw;

    std::string output_csv_raw;


    if (params["pcap_path"].empty())
    {
        std::cerr
            << "params缺少 pcap_path"
            << std::endl;

        return 1;
    }


    if (params["img_info_path"].empty())
    {
        std::cerr
            << "params缺少 img_info_path"
            << std::endl;

        return 1;
    }


    if (params["sync_csv_path"].empty())
    {
        std::cerr
            << "params缺少 sync_csv_path"
            << std::endl;

        return 1;
    }


    params["pcap_path"] >>
        pcap_path_raw;


    params["img_info_path"] >>
        input_csv_raw;


    params["sync_csv_path"] >>
        output_csv_raw;


    const std::string pcap_path =
        resolveProjectPath(
            pcap_path_raw);


    const std::string input_csv =
        resolveProjectPath(
            input_csv_raw);


    const std::string output_csv =
        resolveProjectPath(
            output_csv_raw);


    // ========================================================
    // 相机固定延迟
    // ========================================================

    double camera_time_delay_ms =
        0.0;


    if (!params[
            "camera_time_delay_ms"]
            .empty())
    {
        params[
            "camera_time_delay_ms"]
            >>
            camera_time_delay_ms;
    }


    // ms -> ns
    //
    // 1ms = 1e6 ns
    const int64_t
        camera_time_delay_ns =
            static_cast<int64_t>(
                std::llround(
                    camera_time_delay_ms
                    *
                    1000000.0));


    // ========================================================
    // 输出配置
    // ========================================================

    std::cout
        << "params       : "
        << params_file
        << std::endl;


    std::cout
        << "pcap         : "
        << pcap_path
        << std::endl;


    std::cout
        << "camera csv   : "
        << input_csv
        << std::endl;


    std::cout
        << "sync csv     : "
        << output_csv
        << std::endl;


    std::cout
        << "camera delay : "
        << camera_time_delay_ms
        << " ms"
        << std::endl;


    // ========================================================
    // 检查输入文件是否存在
    // ========================================================

    if (!std::filesystem::exists(
            pcap_path))
    {
        std::cerr
            << "PCAP不存在: "
            << pcap_path
            << std::endl;

        return 1;
    }


    if (!std::filesystem::exists(
            input_csv))
    {
        std::cerr
            << "相机CSV不存在: "
            << input_csv
            << std::endl;

        return 1;
    }


    // ========================================================
    // 创建同步器
    // ========================================================

    PcapImageTimeSync sync(
        pcap_path,
        input_csv,
        output_csv,
        camera_time_delay_ns);


    // ========================================================
    // 开始同步
    // ========================================================

    if (!sync.run())
    {
        std::cerr
            << "同步失败"
            << std::endl;

        return 1;
    }


    std::cout
        << "同步完成"
        << std::endl;


    std::cout
        << "=============================================="
        << std::endl;


    return 0;
}