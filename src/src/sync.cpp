#include "io_utils.h"
#include "opencv2/opencv.hpp

#include <filesystem>
#include <fstream>
#include <chrono>

int mian(int argc, char** argv)
{
    std::string params_file;
    params_file = std::string(CMAKE_CURRENT_SOURCE_SIR) 
                        + "/comfig/params_2.yaml";
    
    cv::FileStorage params( params_file, cv::FileStorage::READ);

    if(!params.isOpened())
    {
        std::cerr<<"open params failed:"<< params_file << std::endl;
    }

    PcapIO Pacpio;

    static uint64_t anchor_timestamp= = Pcapio.firstHostTimens();

    int start_compose = Pcapio.findAnchorUdp(anchor_timestamp);

    Pcapio.go();




    


}