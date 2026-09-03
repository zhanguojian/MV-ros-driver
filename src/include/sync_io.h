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
    PcapImageTimeSync(const std::string& pcap_path,
                      const std::string& input_csv_path,
                      const std::string& output_csv_path);

    bool run();

private:
    struct CsvRow
    {
        std::vector<std::string> columns;
        uint64_t sdk_frame = 0;
        uint64_t host_receive_ns = 0;
        size_t line_number = 0;
    };

    static constexpr uint64_t FRAME_PERIOD_NS = 100000000ULL; // 10 Hz

private:
    bool loadCsv();
    bool findAnchorUdp();
    bool buildLidarFrameTimestamps();
    bool writeOutputCsv();

    bool parseLidarPacket(const pcap_pkthdr* header,
                          const uint8_t* data,
                          const LivoxHeader*& livox_header) const;

    static uint64_t pcapEpochNs(const pcap_pkthdr* header);
    static uint64_t absDiffNs(uint64_t a, uint64_t b);

private:
    std::string pcap_path_;
    std::string input_csv_path_;
    std::string output_csv_path_;

    std::string csv_header_;
    std::vector<CsvRow> rows_;

    // 第一张相机图像原始 host_receive_ns，只用于在 PCAP 中找 anchor UDP。
    uint64_t image_anchor_host_ns_ = 0;
    uint64_t first_sdk_frame_ = 0;

    // 匹配到的 anchor UDP 信息。
    uint64_t anchor_pcap_host_ns_ = 0;
    uint64_t anchor_lidar_timestamp_ns_ = 0;
    uint16_t anchor_udp_cnt_ = 0;

    // key: 相对第几帧(0,1,2,...)
    // value: 该 100ms 帧中实际遇到的第一颗 LiDAR 点的同步时间。
    std::map<uint64_t, uint64_t> lidar_frame_timestamps_;
};