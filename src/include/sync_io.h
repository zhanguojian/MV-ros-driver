#pragma once

#include <cstddef>
#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include <pcap.h>

#include "udp_convert.h"


class PcapImageTimeSync
{
public:

    PcapImageTimeSync(
        const std::string& pcap_path,
        const std::string& input_csv_path,
        const std::string& output_csv_path,
        int64_t camera_time_delay_ns = 0);


    bool run();


private:

    struct CsvRow
    {
        std::vector<std::string> columns;

        // 相机SDK帧号
        uint64_t sdk_frame = 0;

        // 原始CSV第8列：
        // 相机在主机侧收到这一帧的时间
        uint64_t host_receive_ns = 0;

        size_t line_number = 0;
    };


    // 10Hz
    // 100ms = 100000000ns
    static constexpr uint64_t FRAME_PERIOD_NS =
        100000000ULL;


private:

    // ========================================================
    // 读取相机CSV
    // ========================================================

    bool loadCsv();


    // ========================================================
    // 找PCAP中的第一个有效LiDAR UDP。
    //
    // 得到：
    //
    // reference_pcap_host_ns_
    //          ↕
    // reference_lidar_timestamp_ns_
    //
    // 相机不参与LiDAR组帧起点。
    // ========================================================

    bool findReferenceUdp();


    // ========================================================
    // 从PCAP第一个LiDAR UDP开始，
    // 按100ms划分所有LiDAR frame。
    //
    // map中保存的是：
    //
    // frame index
    //      ->
    // 该frame实际遇到的第一颗LiDAR点时间
    // ========================================================

    bool buildLidarFrameTimestamps();


    // ========================================================
    // 只对第一张图片进行一次时间换算。
    //
    // camera host
    //      ↓
    // lidar time
    //      ↓
    // first_matched_lidar_frame_index_
    //
    // 后续图片不再做host->LiDAR转换。
    // ========================================================

    bool findFirstCameraLidarFrame();


    // ========================================================
    // 根据：
    //
    // first_matched_lidar_frame_index_
    // +
    // sdk_frame差值
    //
    // 给每张图写LiDAR时间。
    // ========================================================

    bool writeOutputCsv();


    // ========================================================
    // 检查并解析一个LiDAR点云UDP。
    // ========================================================

    bool parseLidarPacket(
        const pcap_pkthdr* header,
        const uint8_t* data,
        const LivoxHeader*& livox_header) const;


    // PCAP host timestamp -> epoch ns
    static uint64_t pcapEpochNs(
        const pcap_pkthdr* header);


private:

    // ========================================================
    // 文件路径
    // ========================================================

    std::string pcap_path_;

    std::string input_csv_path_;

    std::string output_csv_path_;


    // 原始CSV表头
    std::string csv_header_;


    std::vector<CsvRow> rows_;


    // ========================================================
    // Camera
    // ========================================================

    // 第一张有效相机图片sdk_frame
    uint64_t first_sdk_frame_ = 0;


    // 第一张相机原始host_receive_ns
    uint64_t first_camera_host_ns_ = 0;


    // 相机时间固定补偿
    //
    // > 0:
    //   camera host时间向后移动
    //
    // < 0:
    //   camera host时间向前移动
    int64_t camera_time_delay_ns_ = 0;


    // ========================================================
    // PCAP / LiDAR统一reference
    //
    // 注意：
    //
    // 这不是以前的camera anchor。
    //
    // 它永远是：
    // PCAP中的第一个有效LiDAR UDP。
    // ========================================================

    // 第一个LiDAR UDP的PCAP主机接收时间
    uint64_t reference_pcap_host_ns_ = 0;


    // 第一个LiDAR UDP自己的Livox同步时间
    uint64_t reference_lidar_timestamp_ns_ = 0;


    // 仅用于调试/校验
    uint16_t reference_udp_cnt_ = 0;


    // ========================================================
    // 第一张相机最终匹配到哪个LiDAR frame
    // ========================================================

    uint64_t first_matched_lidar_frame_index_ = 0;


    // 第一张相机最终被赋的LiDAR frame实际时间
    uint64_t first_matched_lidar_timestamp_ns_ = 0;


    // ========================================================
    // LiDAR frame时间表
    //
    // key:
    //      0,1,2,3...
    //
    // value:
    //      对应100ms frame中实际遇到的
    //      第一颗LiDAR点timestamp
    // ========================================================

    std::map<uint64_t, uint64_t>
        lidar_frame_timestamps_;
};