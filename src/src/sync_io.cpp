#include "sync_io.h"

#include <arpa/inet.h>

#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>
#include <utility>

namespace
{

// Ethernet + IPv4 + UDP -> UDP payload
bool getUdpPayload(const pcap_pkthdr* header,
                   const uint8_t* data,
                   const UDPHeader*& udp,
                   const uint8_t*& payload,
                   size_t& payload_size)
{
    if (header == nullptr || data == nullptr ||
        header->caplen < sizeof(EthernetHeader) + sizeof(IPHeader))
    {
        return false;
    }

    const auto* eth = reinterpret_cast<const EthernetHeader*>(data);
    if (ntohs(eth->type) != 0x0800)
    {
        return false;
    }

    const auto* ip = reinterpret_cast<const IPHeader*>(
        data + sizeof(EthernetHeader));

    const size_t ip_header_size =
        static_cast<size_t>(ip->version_header_length & 0x0F) * 4U;

    if (ip_header_size < sizeof(IPHeader) || ip->protocol != 17)
    {
        return false;
    }

    const uint8_t* udp_data =
        reinterpret_cast<const uint8_t*>(ip) + ip_header_size;

    if (udp_data + sizeof(UDPHeader) > data + header->caplen)
    {
        return false;
    }

    udp = reinterpret_cast<const UDPHeader*>(udp_data);

    const size_t udp_size = ntohs(udp->length);
    if (udp_size < sizeof(UDPHeader) ||
        udp_data + udp_size > data + header->caplen)
    {
        return false;
    }

    payload = udp_data + sizeof(UDPHeader);
    payload_size = udp_size - sizeof(UDPHeader);

    return true;
}

uint16_t getLivoxPort(const UDPHeader& udp)
{
    const uint16_t source_port = ntohs(udp.source_port);

    if (source_port == LIDAR_PORT || source_port == IMU_PORT)
    {
        return source_port;
    }

    return ntohs(udp.destination_port);
}

pcap_t* openPcapNano(const std::string& path,
                     char* error_buffer)
{
#ifdef PCAP_TSTAMP_PRECISION_NANO
    return pcap_open_offline_with_tstamp_precision(
        path.c_str(),
        PCAP_TSTAMP_PRECISION_NANO,
        error_buffer);
#else
    return pcap_open_offline(path.c_str(), error_buffer);
#endif
}

} // namespace

PcapImageTimeSync::PcapImageTimeSync(
    const std::string& pcap_path,
    const std::string& input_csv_path,
    const std::string& output_csv_path)
    : pcap_path_(pcap_path),
      input_csv_path_(input_csv_path),
      output_csv_path_(output_csv_path)
{
}

uint64_t PcapImageTimeSync::absDiffNs(uint64_t a,
                                      uint64_t b)
{
    return a >= b ? (a - b) : (b - a);
}

uint64_t PcapImageTimeSync::pcapEpochNs(
    const pcap_pkthdr* header)
{
    if (header == nullptr)
    {
        return 0;
    }

#ifdef PCAP_TSTAMP_PRECISION_NANO
    // 使用 pcap_open_offline_with_tstamp_precision(...NANO) 打开时，
    // tv_usec 实际表示 ns 小数部分。
    return static_cast<uint64_t>(header->ts.tv_sec) * 1000000000ULL +
           static_cast<uint64_t>(header->ts.tv_usec);
#else
    return static_cast<uint64_t>(header->ts.tv_sec) * 1000000000ULL +
           static_cast<uint64_t>(header->ts.tv_usec) * 1000ULL;
#endif
}

bool PcapImageTimeSync::parseLidarPacket(
    const pcap_pkthdr* header,
    const uint8_t* data,
    const LivoxHeader*& livox_header) const
{
    livox_header = nullptr;

    const UDPHeader* udp = nullptr;
    const uint8_t* payload = nullptr;
    size_t payload_size = 0;

    if (!getUdpPayload(header,
                       data,
                       udp,
                       payload,
                       payload_size))
    {
        return false;
    }

    if (getLivoxPort(*udp) != LIDAR_PORT)
    {
        return false;
    }

    if (payload_size < sizeof(LivoxHeader))
    {
        return false;
    }

    livox_header =
        reinterpret_cast<const LivoxHeader*>(payload);

    const size_t livox_size = livox_header->length;

    if (livox_size < sizeof(LivoxHeader) ||
        livox_size > payload_size)
    {
        return false;
    }

    // 这里只处理点云。
    if (livox_header->data_type != 1 ||
        livox_header->dot_num == 0)
    {
        return false;
    }

    // 虽然本程序不真正读取点坐标，仍校验 dot_num 没有超出 payload。
    const size_t data_size =
        livox_size - sizeof(LivoxHeader);

    const size_t max_points =
        data_size / sizeof(PointCloudData);

    if (livox_header->dot_num > max_points)
    {
        return false;
    }

    return true;
}

bool PcapImageTimeSync::loadCsv()
{
    std::ifstream input(input_csv_path_);

    if (!input.is_open())
    {
        std::cerr << "无法打开图像 CSV: "
                  << input_csv_path_ << std::endl;
        return false;
    }

    if (!std::getline(input, csv_header_))
    {
        std::cerr << "CSV 为空: "
                  << input_csv_path_ << std::endl;
        return false;
    }

    if (!csv_header_.empty() &&
        csv_header_.back() == '\r')
    {
        csv_header_.pop_back();
    }

    rows_.clear();

    std::string line;
    size_t line_number = 1;

    while (std::getline(input, line))
    {
        ++line_number;

        if (line.empty())
        {
            continue;
        }

        if (!line.empty() && line.back() == '\r')
        {
            line.pop_back();
        }

        CsvRow row;
        row.line_number = line_number;

        std::stringstream stream(line);
        std::string column;

        while (std::getline(stream, column, ','))
        {
            row.columns.push_back(column);
        }

        if (row.columns.size() < 8)
        {
            std::cerr << "CSV 第 " << line_number
                      << " 行不足 8 列" << std::endl;
            return false;
        }

        try
        {
            row.sdk_frame =
                std::stoull(row.columns[1]);

            row.host_receive_ns =
                std::stoull(row.columns[7]);
        }
        catch (const std::exception& e)
        {
            std::cerr << "CSV 第 " << line_number
                      << " 行解析失败: "
                      << e.what() << std::endl;
            return false;
        }

        rows_.push_back(std::move(row));
    }

    if (rows_.empty())
    {
        std::cerr << "CSV 没有有效图像数据"
                  << std::endl;
        return false;
    }

    // 第一张图像作为同步 anchor。
    first_sdk_frame_ = rows_.front().sdk_frame;
    image_anchor_host_ns_ =
        rows_.front().host_receive_ns;

    // 保证后面的 sdk_frame 不小于第一帧。
    for (const auto& row : rows_)
    {
        if (row.sdk_frame < first_sdk_frame_)
        {
            std::cerr << "CSV sdk_frame 顺序异常: "
                      << row.sdk_frame << " < "
                      << first_sdk_frame_ << std::endl;
            return false;
        }
    }

    std::cout << "================ CSV ================"
              << std::endl;
    std::cout << "image rows             : "
              << rows_.size() << std::endl;
    std::cout << "first sdk_frame         : "
              << first_sdk_frame_ << std::endl;
    std::cout << "first host_receive_ns   : "
              << image_anchor_host_ns_ << std::endl;
    std::cout << "====================================="
              << std::endl;

    return true;
}

bool PcapImageTimeSync::findAnchorUdp()
{
    char error_buffer[PCAP_ERRBUF_SIZE] = {};

    pcap_t* handle =
        openPcapNano(pcap_path_, error_buffer);

    if (handle == nullptr)
    {
        std::cerr << "无法打开 PCAP: "
                  << pcap_path_
                  << ", " << error_buffer
                  << std::endl;
        return false;
    }

    bool found = false;

    uint64_t best_diff_ns =
        std::numeric_limits<uint64_t>::max();

    pcap_pkthdr* header = nullptr;
    const u_char* data = nullptr;

    int status = 0;

    // 第一遍：只为了找到与第一张图 host_receive_ns
    // 最接近的 LiDAR UDP。
    while ((status = pcap_next_ex(
                handle,
                &header,
                &data)) >= 0)
    {
        if (status == 0)
        {
            continue;
        }

        const LivoxHeader* livox_header = nullptr;

        if (!parseLidarPacket(
                header,
                data,
                livox_header))
        {
            continue;
        }

        const uint64_t host_ns =
            pcapEpochNs(header);

        const uint64_t diff_ns =
            absDiffNs(host_ns,
                      image_anchor_host_ns_);

        if (!found || diff_ns < best_diff_ns)
        {
            found = true;
            best_diff_ns = diff_ns;

            anchor_pcap_host_ns_ = host_ns;
            anchor_udp_cnt_ = livox_header->udp_cnt;
            anchor_lidar_timestamp_ns_ =
                livox_header->timestamp;
        }
    }

    pcap_close(handle);

    if (!found)
    {
        std::cerr << "PCAP 中没有找到有效 LiDAR UDP"
                  << std::endl;
        return false;
    }

    std::cout << "============== ANCHOR ==============="
              << std::endl;
    std::cout << "camera host_receive_ns : "
              << image_anchor_host_ns_ << std::endl;
    std::cout << "matched pcap host ns   : "
              << anchor_pcap_host_ns_ << std::endl;
    std::cout << "host abs diff ns       : "
              << best_diff_ns << std::endl;
    std::cout << "matched udp_cnt        : "
              << anchor_udp_cnt_ << std::endl;
    std::cout << "matched lidar timestamp: "
              << anchor_lidar_timestamp_ns_ << std::endl;
    std::cout << "====================================="
              << std::endl;

    return true;
}

bool PcapImageTimeSync::buildLidarFrameTimestamps()
{
    char error_buffer[PCAP_ERRBUF_SIZE] = {};

    pcap_t* handle =
        openPcapNano(pcap_path_, error_buffer);

    if (handle == nullptr)
    {
        std::cerr << "第二遍无法打开 PCAP: "
                  << error_buffer << std::endl;
        return false;
    }

    lidar_frame_timestamps_.clear();

    bool reached_anchor_udp = false;
    bool frame_anchor_ready = false;

    uint64_t frame_anchor_ns = 0;
    uint64_t current_frame_index = 0;
    uint64_t last_point_timestamp_ns = 0;

    pcap_pkthdr* header = nullptr;
    const u_char* data = nullptr;

    int status = 0;

    while ((status = pcap_next_ex(
                handle,
                &header,
                &data)) >= 0)
    {
        if (status == 0)
        {
            continue;
        }

        const LivoxHeader* livox_header = nullptr;

        if (!parseLidarPacket(
                header,
                data,
                livox_header))
        {
            continue;
        }

        const uint64_t host_ns =
            pcapEpochNs(header);

        // ------------------------------------------------------------
        // 1. 第二遍遍历直到精确找到第一遍确定的 anchor UDP。
        // ------------------------------------------------------------
        if (!reached_anchor_udp)
        {
            if (host_ns == anchor_pcap_host_ns_ &&
                livox_header->udp_cnt == anchor_udp_cnt_ &&
                livox_header->timestamp ==
                    anchor_lidar_timestamp_ns_)
            {
                reached_anchor_udp = true;

                std::cout << "开始从 anchor UDP 组帧: udp_cnt="
                          << livox_header->udp_cnt
                          << ", lidar timestamp="
                          << livox_header->timestamp
                          << std::endl;
            }
            else
            {
                continue;
            }
        }

        // ------------------------------------------------------------
        // 2. 每进入一个新的 UDP，都重新读取这个 UDP 自己的同步时间。
        //
        //    非常重要：
        //    不使用上一 UDP 的最后一个点继续递推。
        // ------------------------------------------------------------
        const uint64_t udp_base_timestamp_ns =
            livox_header->timestamp;

        const uint16_t dot_num =
            livox_header->dot_num;

        // 你的协议定义：time_interval 单位 0.1 us = 100 ns。
        // 它表示该 UDP 第一颗点到最后一颗点覆盖的总时间。
        const uint64_t udp_total_interval_ns =
            static_cast<uint64_t>(
                livox_header->time_interval) * 100ULL;

        // N 个点的第一点到最后一点之间是 N-1 个间隔。
        const uint64_t denominator =
            dot_num >= 2
                ? static_cast<uint64_t>(dot_num - 1)
                : 1ULL;

        for (uint16_t i = 0;
             i < dot_num;
             ++i)
        {
            // --------------------------------------------------------
            // 3. 当前 UDP 内第 i 个点的时间偏移。
            //
            //    用整数四舍五入，避免 double 带来的精度问题。
            // --------------------------------------------------------
            const uint64_t point_offset_ns =
                dot_num >= 2
                    ? (udp_total_interval_ns *
                           static_cast<uint64_t>(i) +
                       denominator / 2ULL) /
                          denominator
                    : 0ULL;

            // --------------------------------------------------------
            // 4. 当前点的真实 LiDAR 同步时间。
            //
            //    注意 udp_base_timestamp_ns 每个 UDP 都会重新更新。
            // --------------------------------------------------------
            const uint64_t point_timestamp_ns =
                udp_base_timestamp_ns +
                point_offset_ns;

            if (last_point_timestamp_ns != 0 &&
                point_timestamp_ns <
                    last_point_timestamp_ns)
            {
                std::cerr
                    << "警告: LiDAR 点时间发生倒退: "
                    << last_point_timestamp_ns
                    << " -> "
                    << point_timestamp_ns
                    << ", udp_cnt="
                    << livox_header->udp_cnt
                    << std::endl;
            }

            last_point_timestamp_ns =
                point_timestamp_ns;

            // --------------------------------------------------------
            // 5. anchor UDP 的第一颗有效点，作为第 0 个 100ms
            //    时间窗的起点。
            // --------------------------------------------------------
            if (!frame_anchor_ready)
            {
                frame_anchor_ready = true;
                frame_anchor_ns =
                    point_timestamp_ns;

                current_frame_index = 0;

                // 真正写给第一张图的时间：
                // 第 0 帧实际第一颗点的 LiDAR 同步时间。
                lidar_frame_timestamps_[0] =
                    point_timestamp_ns;

                std::cout
                    << "LiDAR frame anchor(first point): "
                    << frame_anchor_ns
                    << std::endl;

                continue;
            }

            if (point_timestamp_ns < frame_anchor_ns)
            {
                continue;
            }

            // --------------------------------------------------------
            // 6. 100ms 只用于判断“属于第几帧”。
            //
            //    这里绝对不是拿它生成 frame 时间戳。
            // --------------------------------------------------------
            const uint64_t point_frame_index =
                (point_timestamp_ns -
                 frame_anchor_ns) /
                FRAME_PERIOD_NS;

            if (point_frame_index ==
                current_frame_index)
            {
                continue;
            }

            // 时间不应该倒着进入更小 frame。
            if (point_frame_index <
                current_frame_index)
            {
                std::cerr
                    << "警告: frame index 倒退: "
                    << current_frame_index
                    << " -> "
                    << point_frame_index
                    << std::endl;
                continue;
            }

            if (point_frame_index >
                current_frame_index + 1)
            {
                std::cerr
                    << "警告: LiDAR 出现跨帧: "
                    << current_frame_index
                    << " -> "
                    << point_frame_index
                    << ", 中间可能存在大段丢包"
                    << std::endl;
            }

            // --------------------------------------------------------
            // 7. 当前点是这个新 100ms frame 中实际遇到的第一颗点。
            //    所以它的真实 LiDAR 时间就是该帧写入 CSV 的时间。
            // --------------------------------------------------------
            current_frame_index =
                point_frame_index;

            if (lidar_frame_timestamps_.find(
                    current_frame_index) ==
                lidar_frame_timestamps_.end())
            {
                lidar_frame_timestamps_[
                    current_frame_index] =
                    point_timestamp_ns;
            }
        }
    }

    pcap_close(handle);

    if (!reached_anchor_udp)
    {
        std::cerr
            << "第二遍 PCAP 没有重新找到 anchor UDP"
            << std::endl;
        return false;
    }

    if (!frame_anchor_ready)
    {
        std::cerr
            << "anchor UDP 后没有得到有效 LiDAR 点"
            << std::endl;
        return false;
    }

    std::cout
        << "已恢复 LiDAR 实际帧时间: "
        << lidar_frame_timestamps_.size()
        << " 帧"
        << std::endl;

    return true;
}

bool PcapImageTimeSync::writeOutputCsv()
{
    // ------------------------------------------------------------
    // 先检查：CSV 中每一张图，都必须存在对应 LiDAR frame。
    // 不允许悄悄用理论时间补出来。
    // ------------------------------------------------------------
    for (const auto& row : rows_)
    {
        const uint64_t lidar_frame_index =
            row.sdk_frame - first_sdk_frame_;

        if (lidar_frame_timestamps_.find(
                lidar_frame_index) ==
            lidar_frame_timestamps_.end())
        {
            std::cerr
                << "没有找到对应 LiDAR 帧: "
                << "sdk_frame=" << row.sdk_frame
                << ", lidar_frame_index="
                << lidar_frame_index
                << std::endl;

            std::cerr
                << "为避免错误时间，停止生成 CSV。"
                << std::endl;

            return false;
        }
    }

    std::ofstream output(output_csv_path_);

    if (!output.is_open())
    {
        std::cerr
            << "无法创建输出 CSV: "
            << output_csv_path_
            << std::endl;
        return false;
    }

    // 保留原始表头。
    // 即第8列名字仍可以保持 host_receive_ns，
    // 但里面的值已经替换成 LiDAR 同步时间。
    output << csv_header_ << '\n';

    for (const auto& source_row : rows_)
    {
        CsvRow row = source_row;

        // sdk_frame 跳号时，LiDAR frame 也对应跳过，
        // 防止相机丢帧后全部错位。
        const uint64_t lidar_frame_index =
            row.sdk_frame - first_sdk_frame_;

        const uint64_t lidar_timestamp_ns =
            lidar_frame_timestamps_.at(
                lidar_frame_index);

        // ------------------------------------------------------------
        // 核心：覆盖 CSV 第 8 列 host_receive_ns。
        // ------------------------------------------------------------
        row.columns[7] =
            std::to_string(lidar_timestamp_ns);

        for (size_t i = 0;
             i < row.columns.size();
             ++i)
        {
            if (i != 0)
            {
                output << ',';
            }

            output << row.columns[i];
        }

        output << '\n';

        std::cout
            << "sdk_frame="
            << row.sdk_frame
            << " -> lidar_frame="
            << lidar_frame_index
            << " -> lidar_sync_ns="
            << lidar_timestamp_ns
            << std::endl;
    }

    if (!output.good())
    {
        std::cerr
            << "写 CSV 过程中发生错误"
            << std::endl;
        return false;
    }

    std::cout
        << "同步 CSV 已生成: "
        << output_csv_path_
        << std::endl;

    return true;
}

bool PcapImageTimeSync::run()
{
    // 1. 读取 CSV 第一张图的 host_receive_ns。
    if (!loadCsv())
    {
        return false;
    }

    // 2. 用第一张图 host 时间，在 PCAP host timestamp 中
    //    找最接近的 LiDAR UDP。
    if (!findAnchorUdp())
    {
        return false;
    }

    // 3. 第二遍从 anchor UDP 开始：
    //    每个 UDP 使用自己的 Livox timestamp 恢复点时间，
    //    再根据真实点时间划分 100ms frame。
    if (!buildLidarFrameTimestamps())
    {
        return false;
    }

    // 4. 用实际 frame 第一颗点的 LiDAR 时间覆盖 CSV 第8列。
    if (!writeOutputCsv())
    {
        return false;
    }

    return true;
}
