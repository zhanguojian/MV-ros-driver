/* read and write utils */

#pragma once

#include <cassert>
#include <cstdint>
#include <fstream>
#include <functional>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "udp_convert.h"



class PcapIO  {
public:
    /**

     * LiDAR ：
     *   PcapIO("data/mid360.pcap",
     *          "point_port",
     *          "imu_port");
     */
    explicit PcapIO(const std::string &filename,
                    const int32_t &pointcloud_port,
                    const int32_t &imu_port);


    int64_t findanchorTime()


    int findAnchorUdp( const uint64_t & time ) const

    int32_t checkPacket(const pcap_pkthdr *header, const uint8_t *data);

    PacketType parsePacket(const pcap_pkthdr *header, const uint8_t *data);

    void go( const int start_compose) ;

    void resetRuntimeState() {};


private:
    static constexpr uint64_t FRAME_PERIOD_NS = 100000000ULL;  // 10 Hz
    static constexpr uint64_t INVALID_FRAME_INDEX =
    
    std::numeric_limits<uint64_t>::max();

    
    uint64_t completed_frame_index_ = INVALID_FRAME_INDEX;

    uint16_t last_imu_cnt_ = 0;

    ImuMsgPtr imu_msg_;

    uint16_t last_lidar_cnt_ = 0;

    uint64_t last_packet_timestamp_ns_ = 0;

    std::vector<PointCloudXYZIRT> frame_points_;

    PointCloud2MsgPtr lidar_msg_;

    std::string pcap_file_path_;
    std::string file_csv;

    bool start_compose = false;

    int start_udp;

};
