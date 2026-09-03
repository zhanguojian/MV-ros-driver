#include "sync_io.h"
#include "opencv2/opencv.hpp"
#include <iostream>


int main(int argc, char** argv)
{
    static std::ofstream log_file("sync.log",
                            std::ios::out | std::ios::app);

    if (!log_file.is_open())
    {
        std::cerr
            << "无法打开日志文件"
            << std::endl;

        return 1;
    }

    std::cout.rdbuf(log_file.rdbuf());
    std::cerr.rdbuf(log_file.rdbuf());

    std::string params_file;
    params_file = std::string(CMAKE_CURRENT_SOURCE_DIR) 
                        + "/config/params.yaml";
    
    cv::FileStorage params( params_file, cv::FileStorage::READ);

    if(!params.isOpened())
    {
        std::cerr<<"open params failed:"<< params_file << std::endl;
    }

    const std::string pcap_path = params["pcap_path"];

    const std::string input_csv = params["img_info_path"];

    const std::string output_csv = params["sync_csv_path"];


    PcapImageTimeSync sync(
        pcap_path,
        input_csv,
        output_csv);
        
    if (!sync.run())
    {
        std::cerr << "同步失败" << std::endl;
        return 1;
    }

    std::cout << "同步完成" << std::endl;
    return 0;
}
