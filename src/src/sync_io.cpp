#include "sync_io.h"

#include <arpa/inet.h>

#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>
#include <utility>
#include <vector>


namespace
{

// ============================================================
// Ethernet + IPv4 + UDP
//
// 从PCAP原始网络数据中取出UDP payload。
// ============================================================

bool getUdpPayload(
    const pcap_pkthdr* header,
    const uint8_t* data,
    const UDPHeader*& udp,
    const uint8_t*& payload,
    size_t& payload_size)
{
    if (header == nullptr ||
        data == nullptr ||
        header->caplen <
            sizeof(EthernetHeader) +
            sizeof(IPHeader))
    {
        return false;
    }


    // --------------------------------------------------------
    // Ethernet
    // --------------------------------------------------------

    const auto* eth =
        reinterpret_cast<
            const EthernetHeader*>(
                data);


    // 0x0800 = IPv4
    if (ntohs(eth->type) != 0x0800)
    {
        return false;
    }


    // --------------------------------------------------------
    // IPv4
    // --------------------------------------------------------

    const auto* ip =
        reinterpret_cast<
            const IPHeader*>(
                data +
                sizeof(EthernetHeader));


    const size_t ip_header_size =
        static_cast<size_t>(
            ip->version_header_length &
            0x0F)
        *
        4U;


    if (ip_header_size <
            sizeof(IPHeader) ||
        ip->protocol != 17)
    {
        return false;
    }


    // --------------------------------------------------------
    // UDP起始地址
    // --------------------------------------------------------

    const uint8_t* udp_data =
        reinterpret_cast<
            const uint8_t*>(ip)
        +
        ip_header_size;


    if (udp_data +
            sizeof(UDPHeader)
        >
        data + header->caplen)
    {
        return false;
    }


    udp =
        reinterpret_cast<
            const UDPHeader*>(
                udp_data);


    // UDP总长度
    const size_t udp_size =
        ntohs(
            udp->length);


    if (udp_size <
            sizeof(UDPHeader) ||
        udp_data + udp_size >
            data + header->caplen)
    {
        return false;
    }


    // --------------------------------------------------------
    // UDP Payload
    // --------------------------------------------------------

    payload =
        udp_data +
        sizeof(UDPHeader);


    payload_size =
        udp_size -
        sizeof(UDPHeader);


    return true;
}


// ============================================================
// 根据UDP源/目标端口判断Livox数据类型
// ============================================================

uint16_t getLivoxPort(
    const UDPHeader& udp)
{
    const uint16_t source_port =
        ntohs(
            udp.source_port);


    const uint16_t destination_port =
        ntohs(
            udp.destination_port);


    // 优先源端口
    if (source_port == LIDAR_PORT ||
        source_port == IMU_PORT)
    {
        return source_port;
    }


    // 再判断目标端口
    if (destination_port == LIDAR_PORT ||
        destination_port == IMU_PORT)
    {
        return destination_port;
    }


    return 0;
}


// ============================================================
// 用纳秒精度打开PCAP
// ============================================================

pcap_t* openPcapNano(
    const std::string& path,
    char* error_buffer)
{
#ifdef PCAP_TSTAMP_PRECISION_NANO

    return
        pcap_open_offline_with_tstamp_precision(
            path.c_str(),
            PCAP_TSTAMP_PRECISION_NANO,
            error_buffer);

#else

    return
        pcap_open_offline(
            path.c_str(),
            error_buffer);

#endif
}


// ============================================================
// 带符号时间补偿
//
// input:
//      原始camera host时间
//
// offset:
//      >0 向后
//      <0 向前
//
// output:
//      corrected
// ============================================================

bool applySignedOffset(
    uint64_t input,
    int64_t offset,
    uint64_t& output)
{
    if (offset >= 0)
    {
        const uint64_t value =
            static_cast<uint64_t>(
                offset);


        if (input >
            std::numeric_limits<uint64_t>::max()
            -
            value)
        {
            return false;
        }


        output =
            input + value;


        return true;
    }


    // offset < 0
    const uint64_t value =
        static_cast<uint64_t>(
            -offset);


    if (input < value)
    {
        return false;
    }


    output =
        input - value;


    return true;
}

} // namespace


// ============================================================
// Constructor
// ============================================================

PcapImageTimeSync::PcapImageTimeSync(
    const std::string& pcap_path,
    const std::string& input_csv_path,
    const std::string& output_csv_path,
    int64_t camera_time_delay_ns)
    :
    pcap_path_(
        pcap_path),

    input_csv_path_(
        input_csv_path),

    output_csv_path_(
        output_csv_path),

    camera_time_delay_ns_(
        camera_time_delay_ns)
{
}


// ============================================================
// PCAP host timestamp -> epoch ns
// ============================================================

uint64_t PcapImageTimeSync::pcapEpochNs(
    const pcap_pkthdr* header)
{
    if (header == nullptr)
    {
        return 0;
    }


#ifdef PCAP_TSTAMP_PRECISION_NANO

    // pcap_open_offline_with_tstamp_precision(
    //      ...,
    //      PCAP_TSTAMP_PRECISION_NANO,
    //      ...)
    //
    // 此时tv_usec字段实际上是ns小数部分。

    return
        static_cast<uint64_t>(
            header->ts.tv_sec)
        *
        1000000000ULL
        +
        static_cast<uint64_t>(
            header->ts.tv_usec);

#else

    // 普通PCAP是us精度

    return
        static_cast<uint64_t>(
            header->ts.tv_sec)
        *
        1000000000ULL
        +
        static_cast<uint64_t>(
            header->ts.tv_usec)
        *
        1000ULL;

#endif
}


// ============================================================
// 判断一个PCAP packet是不是有效LiDAR点云UDP
// ============================================================

bool PcapImageTimeSync::parseLidarPacket(
    const pcap_pkthdr* header,
    const uint8_t* data,
    const LivoxHeader*& livox_header) const
{
    livox_header =
        nullptr;


    const UDPHeader* udp =
        nullptr;


    const uint8_t* payload =
        nullptr;


    size_t payload_size = 0;


    // --------------------------------------------------------
    // Ethernet/IP/UDP解析
    // --------------------------------------------------------

    if (!getUdpPayload(
            header,
            data,
            udp,
            payload,
            payload_size))
    {
        return false;
    }


    // --------------------------------------------------------
    // 必须是LiDAR端口
    // --------------------------------------------------------

    if (getLivoxPort(*udp) !=
        LIDAR_PORT)
    {
        return false;
    }


    // --------------------------------------------------------
    // 至少包含LivoxHeader
    // --------------------------------------------------------

    if (payload_size <
        sizeof(LivoxHeader))
    {
        return false;
    }


    livox_header =
        reinterpret_cast<
            const LivoxHeader*>(
                payload);


    const size_t livox_size =
        livox_header->length;


    // --------------------------------------------------------
    // Livox payload长度检查
    // --------------------------------------------------------

    if (livox_size <
            sizeof(LivoxHeader) ||
        livox_size >
            payload_size)
    {
        return false;
    }


    // --------------------------------------------------------
    // 只处理点云
    //
    // data_type:
    //
    // 0 = IMU
    // 1 = PointCloud
    // --------------------------------------------------------

    if (livox_header->data_type != 1 ||
        livox_header->dot_num == 0)
    {
        return false;
    }


    // --------------------------------------------------------
    // 检查dot_num不能超payload范围
    // --------------------------------------------------------

    const size_t data_size =
        livox_size -
        sizeof(LivoxHeader);


    const size_t max_points =
        data_size /
        sizeof(PointCloudData);


    if (livox_header->dot_num >
        max_points)
    {
        return false;
    }


    return true;
}


// ============================================================
// 读取相机CSV
// ============================================================

bool PcapImageTimeSync::loadCsv()
{
    std::ifstream input(
        input_csv_path_);


    if (!input.is_open())
    {
        std::cerr
            << "无法打开图像CSV: "
            << input_csv_path_
            << std::endl;

        return false;
    }


    // --------------------------------------------------------
    // 表头
    // --------------------------------------------------------

    if (!std::getline(
            input,
            csv_header_))
    {
        std::cerr
            << "CSV为空: "
            << input_csv_path_
            << std::endl;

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


    // --------------------------------------------------------
    // 数据行
    // --------------------------------------------------------

    while (std::getline(
        input,
        line))
    {
        ++line_number;


        if (line.empty())
        {
            continue;
        }


        if (!line.empty() &&
            line.back() == '\r')
        {
            line.pop_back();
        }


        CsvRow row;

        row.line_number =
            line_number;


        std::stringstream stream(
            line);


        std::string column;


        while (std::getline(
            stream,
            column,
            ','))
        {
            row.columns.push_back(
                column);
        }


        if (row.columns.size() < 8)
        {
            std::cerr
                << "CSV第 "
                << line_number
                << " 行不足8列"
                << std::endl;

            return false;
        }


        try
        {
            // sdk_frame
            row.sdk_frame =
                std::stoull(
                    row.columns[1]);


            // 原始host_receive_ns
            row.host_receive_ns =
                std::stoull(
                    row.columns[7]);
        }
        catch (
            const std::exception& e)
        {
            std::cerr
                << "CSV第 "
                << line_number
                << " 行解析失败: "
                << e.what()
                << std::endl;

            return false;
        }


        rows_.push_back(
            std::move(row));
    }


    if (rows_.empty())
    {
        std::cerr
            << "CSV没有有效图像数据"
            << std::endl;

        return false;
    }


    // ========================================================
    // 第一张相机
    // ========================================================

    first_sdk_frame_ =
        rows_.front().sdk_frame;


    first_camera_host_ns_ =
        rows_.front().host_receive_ns;


    // ========================================================
    // 检查SDK frame
    // ========================================================

    for (size_t i = 1;
         i < rows_.size();
         ++i)
    {
        const auto& previous =
            rows_[i - 1];


        const auto& current =
            rows_[i];


        // sdk_frame不能倒退或重复
        if (current.sdk_frame <=
            previous.sdk_frame)
        {
            std::cerr
                << "相机SDK frame顺序异常: "
                << previous.sdk_frame
                << " -> "
                << current.sdk_frame
                << std::endl;

            return false;
        }


        // 允许丢帧
        if (current.sdk_frame !=
            previous.sdk_frame + 1)
        {
            std::cerr
                << "警告: 相机SDK frame不连续: "
                << previous.sdk_frame
                << " -> "
                << current.sdk_frame
                << "，中间可能存在相机丢帧"
                << std::endl;
        }
    }


    std::cout
        << "================ CAMERA CSV ================"
        << std::endl;


    std::cout
        << "image count             : "
        << rows_.size()
        << std::endl;


    std::cout
        << "first sdk_frame         : "
        << first_sdk_frame_
        << std::endl;


    std::cout
        << "first host_receive_ns   : "
        << first_camera_host_ns_
        << std::endl;


    std::cout
        << "camera delay(ns)        : "
        << camera_time_delay_ns_
        << std::endl;


    std::cout
        << "============================================"
        << std::endl;


    return true;
}


// ============================================================
// 找PCAP第一个有效LiDAR UDP
//
// 这里完全不看camera。
// ============================================================

bool PcapImageTimeSync::findReferenceUdp()
{
    char error_buffer[
        PCAP_ERRBUF_SIZE] = {};


    pcap_t* handle =
        openPcapNano(
            pcap_path_,
            error_buffer);


    if (handle == nullptr)
    {
        std::cerr
            << "无法打开PCAP: "
            << pcap_path_
            << ", "
            << error_buffer
            << std::endl;

        return false;
    }


    pcap_pkthdr* header =
        nullptr;


    const u_char* data =
        nullptr;


    bool found =
        false;


    int status = 0;


    // ========================================================
    // 从PCAP最开头开始。
    //
    // 找到第一个有效LiDAR点云UDP立即结束。
    // ========================================================

    while (
        (
            status =
                pcap_next_ex(
                    handle,
                    &header,
                    &data)
        )
        >= 0)
    {
        if (status == 0)
        {
            continue;
        }


        const LivoxHeader*
            livox_header =
                nullptr;


        if (!parseLidarPacket(
                header,
                data,
                livox_header))
        {
            continue;
        }


        // ====================================================
        // 这就是整个数据集的LiDAR frame reference
        // ====================================================

        reference_pcap_host_ns_ =
            pcapEpochNs(
                header);


        reference_lidar_timestamp_ns_ =
            livox_header->timestamp;


        reference_udp_cnt_ =
            livox_header->udp_cnt;


        found =
            true;


        break;
    }


    pcap_close(
        handle);


    if (!found)
    {
        std::cerr
            << "PCAP中没有找到有效LiDAR UDP"
            << std::endl;

        return false;
    }


    std::cout
        << "=============== LIDAR REFERENCE ==============="
        << std::endl;


    std::cout
        << "first lidar udp_cnt       : "
        << reference_udp_cnt_
        << std::endl;


    std::cout
        << "reference pcap host(ns)   : "
        << reference_pcap_host_ns_
        << std::endl;


    std::cout
        << "reference lidar time(ns)  : "
        << reference_lidar_timestamp_ns_
        << std::endl;


    std::cout
        << "================================================"
        << std::endl;


    return true;
}


// ============================================================
// 从第一个LiDAR UDP开始恢复所有10Hz frame timestamp
// ============================================================

bool PcapImageTimeSync::buildLidarFrameTimestamps()
{
    char error_buffer[
        PCAP_ERRBUF_SIZE] = {};


    pcap_t* handle =
        openPcapNano(
            pcap_path_,
            error_buffer);


    if (handle == nullptr)
    {
        std::cerr
            << "无法再次打开PCAP: "
            << error_buffer
            << std::endl;

        return false;
    }


    lidar_frame_timestamps_.clear();


    bool started =
        false;


    bool have_frame =
        false;


    uint64_t last_frame_index =
        0;


    uint64_t last_point_timestamp_ns =
        0;


    pcap_pkthdr* header =
        nullptr;


    const u_char* data =
        nullptr;


    int status = 0;


    while (
        (
            status =
                pcap_next_ex(
                    handle,
                    &header,
                    &data)
        )
        >= 0)
    {
        if (status == 0)
        {
            continue;
        }


        const LivoxHeader*
            livox_header =
                nullptr;


        if (!parseLidarPacket(
                header,
                data,
                livox_header))
        {
            continue;
        }


        // ====================================================
        // 第二遍同样从第一个有效LiDAR UDP开始。
        // ====================================================

        if (!started)
        {
            const uint64_t host_ns =
                pcapEpochNs(
                    header);


            // 做一次严格确认
            if (host_ns !=
                    reference_pcap_host_ns_ ||
                livox_header->udp_cnt !=
                    reference_udp_cnt_ ||
                livox_header->timestamp !=
                    reference_lidar_timestamp_ns_)
            {
                continue;
            }


            started =
                true;


            std::cout
                << "开始LiDAR组帧: "
                << "udp_cnt="
                << livox_header->udp_cnt
                << ", lidar_time="
                << livox_header->timestamp
                << std::endl;
        }


        // ====================================================
        // 每个UDP都重新使用自己的timestamp。
        //
        // 不从上一个UDP递推。
        // ====================================================

        const uint64_t
            udp_base_timestamp_ns =
                livox_header->timestamp;


        const uint16_t dot_num =
            livox_header->dot_num;


        // time_interval:
        //
        // 0.1us
        // =
        // 100ns
        const uint64_t
            udp_total_interval_ns =
                static_cast<uint64_t>(
                    livox_header->time_interval)
                *
                100ULL;


        // N颗点有N-1个间隔
        const uint64_t denominator =
            dot_num >= 2
                ?
                static_cast<uint64_t>(
                    dot_num - 1)
                :
                1ULL;


        // ====================================================
        // UDP逐点恢复真实时间
        // ====================================================

        for (uint16_t i = 0;
             i < dot_num;
             ++i)
        {
            // -----------------------------------------------
            // 第i颗点相对于UDP timestamp的时间偏移
            // -----------------------------------------------

            const uint64_t
                point_offset_ns =
                    dot_num >= 2
                        ?
                        (
                            udp_total_interval_ns
                            *
                            static_cast<uint64_t>(i)
                            +
                            denominator / 2ULL
                        )
                        /
                        denominator
                        :
                        0ULL;


            // -----------------------------------------------
            // 当前点真实LiDAR时间
            // -----------------------------------------------

            const uint64_t
                point_timestamp_ns =
                    udp_base_timestamp_ns
                    +
                    point_offset_ns;


            // -----------------------------------------------
            // 点时间倒退检查
            // -----------------------------------------------

            if (last_point_timestamp_ns != 0 &&
                point_timestamp_ns <
                    last_point_timestamp_ns)
            {
                std::cerr
                    << "警告: LiDAR点时间倒退: "
                    << last_point_timestamp_ns
                    << " -> "
                    << point_timestamp_ns
                    << ", udp_cnt="
                    << livox_header->udp_cnt
                    << std::endl;
            }


            last_point_timestamp_ns =
                point_timestamp_ns;


            // 理论上第一UDP第一点就是reference，
            // 这里做保护。
            if (point_timestamp_ns <
                reference_lidar_timestamp_ns_)
            {
                continue;
            }


            // =================================================
            // 100ms只负责划分frame index。
            //
            // reference就是：
            // 第一个LiDAR UDP自己的timestamp。
            // =================================================

            const uint64_t
                point_frame_index =
                    (
                        point_timestamp_ns
                        -
                        reference_lidar_timestamp_ns_
                    )
                    /
                    FRAME_PERIOD_NS;


            // =================================================
            // 第一次看到某个frame：
            //
            // 当前point_timestamp就是
            // 该frame实际遇到的第一颗点时间。
            // =================================================

            const auto existing =
                lidar_frame_timestamps_.find(
                    point_frame_index);


            if (existing ==
                lidar_frame_timestamps_.end())
            {
                // --------------------------------------------
                // 检查是否跨frame
                // --------------------------------------------

                if (have_frame &&
                    point_frame_index >
                        last_frame_index + 1)
                {
                    std::cerr
                        << "警告: LiDAR跨frame: "
                        << last_frame_index
                        << " -> "
                        << point_frame_index
                        << "，中间可能存在大段丢包"
                        << std::endl;
                }


                if (have_frame &&
                    point_frame_index <
                        last_frame_index)
                {
                    std::cerr
                        << "警告: LiDAR frame index倒退: "
                        << last_frame_index
                        << " -> "
                        << point_frame_index
                        << std::endl;

                    continue;
                }


                // --------------------------------------------
                // 保存该frame实际第一点时间
                // --------------------------------------------

                lidar_frame_timestamps_[
                    point_frame_index] =
                        point_timestamp_ns;


                last_frame_index =
                    point_frame_index;


                have_frame =
                    true;
            }
        }
    }


    pcap_close(
        handle);


    if (!started)
    {
        std::cerr
            << "第二遍PCAP没有找到reference LiDAR UDP"
            << std::endl;

        return false;
    }


    if (lidar_frame_timestamps_.empty())
    {
        std::cerr
            << "没有恢复出任何LiDAR frame"
            << std::endl;

        return false;
    }


    std::cout
        << "=============== LIDAR FRAMES ================="
        << std::endl;


    std::cout
        << "frame count        : "
        << lidar_frame_timestamps_.size()
        << std::endl;


    std::cout
        << "first frame index  : "
        << lidar_frame_timestamps_.begin()->first
        << std::endl;


    std::cout
        << "first frame time   : "
        << lidar_frame_timestamps_.begin()->second
        << std::endl;


    std::cout
        << "last frame index   : "
        << lidar_frame_timestamps_.rbegin()->first
        << std::endl;


    std::cout
        << "last frame time    : "
        << lidar_frame_timestamps_.rbegin()->second
        << std::endl;


    std::cout
        << "=============================================="
        << std::endl;


    return true;
}


// ============================================================
// 第一张相机只做一次同步
//
// 已知：
//
// 第一个LiDAR UDP：
//
// H0 = reference_pcap_host_ns_
// L0 = reference_lidar_timestamp_ns_
//
// 第一张camera：
//
// Hcam
//
// 只算一次：
//
// Lcam = L0 + (Hcam - H0)
//
// 再求:
//
// first_matched_lidar_frame_index
//
// 后续不再做这个转换。
// ============================================================

bool PcapImageTimeSync::
findFirstCameraLidarFrame()
{
    // ========================================================
    // 1. 相机时间补偿
    // ========================================================

    uint64_t
        corrected_camera_host_ns = 0;


    if (!applySignedOffset(
            first_camera_host_ns_,
            camera_time_delay_ns_,
            corrected_camera_host_ns))
    {
        std::cerr
            << "第一张相机时间补偿发生溢出"
            << std::endl;

        return false;
    }


    // ========================================================
    // 2. host时间轴 -> LiDAR时间轴
    //
    // 只转换第一张图。
    // ========================================================

    uint64_t
        estimated_camera_lidar_ns = 0;


    if (corrected_camera_host_ns >=
        reference_pcap_host_ns_)
    {
        // camera在LiDAR开始之后
        const uint64_t delta_ns =
            corrected_camera_host_ns
            -
            reference_pcap_host_ns_;


        if (reference_lidar_timestamp_ns_ >
            std::numeric_limits<uint64_t>::max()
            -
            delta_ns)
        {
            std::cerr
                << "第一张相机LiDAR时间计算溢出"
                << std::endl;

            return false;
        }


        estimated_camera_lidar_ns =
            reference_lidar_timestamp_ns_
            +
            delta_ns;
    }
    else
    {
        // camera发生在LiDAR reference之前
        const uint64_t delta_ns =
            reference_pcap_host_ns_
            -
            corrected_camera_host_ns;


        if (reference_lidar_timestamp_ns_ <
            delta_ns)
        {
            std::cerr
                << "第一张相机时间早于可表示的LiDAR时间"
                << std::endl;

            return false;
        }


        estimated_camera_lidar_ns =
            reference_lidar_timestamp_ns_
            -
            delta_ns;
    }


    // ========================================================
    // 3. 第一张相机必须位于LiDAR PCAP开始之后
    // ========================================================

    if (estimated_camera_lidar_ns <
        reference_lidar_timestamp_ns_)
    {
        std::cerr
            << "第一张相机发生在第一个LiDAR frame之前"
            << std::endl;


        std::cerr
            << "camera host(raw)      = "
            << first_camera_host_ns_
            << std::endl;


        std::cerr
            << "camera host(correct)  = "
            << corrected_camera_host_ns
            << std::endl;


        std::cerr
            << "reference pcap host   = "
            << reference_pcap_host_ns_
            << std::endl;


        return false;
    }


    // ========================================================
    // 4. 找第一张相机属于哪个100ms LiDAR frame
    // ========================================================

    first_matched_lidar_frame_index_ =
        (
            estimated_camera_lidar_ns
            -
            reference_lidar_timestamp_ns_
        )
        /
        FRAME_PERIOD_NS;


    // ========================================================
    // 5. 对应LiDAR frame必须真实存在
    // ========================================================

    const auto it =
        lidar_frame_timestamps_.find(
            first_matched_lidar_frame_index_);


    if (it ==
        lidar_frame_timestamps_.end())
    {
        std::cerr
            << "第一张相机对应的LiDAR frame不存在: "
            << first_matched_lidar_frame_index_
            << std::endl;


        std::cerr
            << "estimated camera lidar time = "
            << estimated_camera_lidar_ns
            << std::endl;


        return false;
    }


    first_matched_lidar_timestamp_ns_ =
        it->second;


    // ========================================================
    // 调试：看第一张图在100ms frame中的相对位置
    // ========================================================

    const uint64_t
        position_in_frame_ns =
            (
                estimated_camera_lidar_ns
                -
                reference_lidar_timestamp_ns_
            )
            %
            FRAME_PERIOD_NS;


    std::cout
        << "=============== FIRST CAMERA MATCH ==============="
        << std::endl;


    std::cout
        << "first sdk_frame              : "
        << first_sdk_frame_
        << std::endl;


    std::cout
        << "camera raw host(ns)          : "
        << first_camera_host_ns_
        << std::endl;


    std::cout
        << "camera corrected host(ns)    : "
        << corrected_camera_host_ns
        << std::endl;


    std::cout
        << "estimated camera lidar(ns)   : "
        << estimated_camera_lidar_ns
        << std::endl;


    std::cout
        << "matched lidar frame          : "
        << first_matched_lidar_frame_index_
        << std::endl;


    std::cout
        << "position in 100ms frame(ns)  : "
        << position_in_frame_ns
        << std::endl;


    std::cout
        << "matched actual lidar stamp   : "
        << first_matched_lidar_timestamp_ns_
        << std::endl;


    std::cout
        << "=================================================="
        << std::endl;


    return true;
}


// ============================================================
// 写同步后的CSV
//
// 注意：
//
// 从这里开始，完全不再使用host_receive_ns做时间转换。
//
// 只使用：
//
// lidar_frame =
// first_matched_lidar_frame
// +
// (sdk_frame - first_sdk_frame)
//
// ============================================================

bool PcapImageTimeSync::writeOutputCsv()
{
    // ========================================================
    // 输出目录不存在则创建
    // ========================================================

    {
        std::error_code ec;


        const std::filesystem::path
            output_path(
                output_csv_path_);


        const auto parent =
            output_path.parent_path();


        if (!parent.empty())
        {
            std::filesystem::create_directories(
                parent,
                ec);


            if (ec)
            {
                std::cerr
                    << "无法创建CSV目录: "
                    << parent.string()
                    << ", "
                    << ec.message()
                    << std::endl;

                return false;
            }
        }
    }


    // ========================================================
    // 在真正写文件前先检查所有图片都有对应LiDAR frame。
    //
    // 避免写到一半才发现错误。
    // ========================================================

    for (const auto& row :
         rows_)
    {
        if (row.sdk_frame <
            first_sdk_frame_)
        {
            std::cerr
                << "sdk_frame小于第一帧: "
                << row.sdk_frame
                << std::endl;

            return false;
        }


        const uint64_t
            camera_frame_offset =
                row.sdk_frame
                -
                first_sdk_frame_;


        // 加法溢出保护
        if (first_matched_lidar_frame_index_ >
            std::numeric_limits<uint64_t>::max()
            -
            camera_frame_offset)
        {
            std::cerr
                << "LiDAR frame index计算溢出"
                << std::endl;

            return false;
        }


        const uint64_t
            lidar_frame_index =
                first_matched_lidar_frame_index_
                +
                camera_frame_offset;


        if (lidar_frame_timestamps_.find(
                lidar_frame_index)
            ==
            lidar_frame_timestamps_.end())
        {
            std::cerr
                << "找不到对应LiDAR frame: "
                << "sdk_frame="
                << row.sdk_frame
                << ", camera_offset="
                << camera_frame_offset
                << ", lidar_frame="
                << lidar_frame_index
                << std::endl;


            std::cerr
                << "可能原因: LiDAR数据提前结束、"
                << "中间存在整帧丢失或两侧帧率关系异常"
                << std::endl;


            return false;
        }
    }


    // ========================================================
    // 打开输出文件
    // ========================================================

    std::ofstream output(
        output_csv_path_);


    if (!output.is_open())
    {
        std::cerr
            << "无法创建输出CSV: "
            << output_csv_path_
            << std::endl;

        return false;
    }


    // ========================================================
    // 修改CSV表头第8列
    //
    // host_receive_ns
    //
    // ->
    //
    // lidar_sync_ns
    // ========================================================

    std::vector<std::string>
        header_columns;


    {
        std::stringstream
            stream(
                csv_header_);


        std::string column;


        while (std::getline(
            stream,
            column,
            ','))
        {
            header_columns.push_back(
                column);
        }
    }


    if (header_columns.size() >= 8)
    {
        header_columns[7] =
            "lidar_sync_ns";


        for (size_t i = 0;
             i < header_columns.size();
             ++i)
        {
            if (i != 0)
            {
                output << ',';
            }


            output
                << header_columns[i];
        }


        output << '\n';
    }
    else
    {
        // 理论上loadCsv已经检查数据列，
        // 这里额外保护。
        output
            << "frame_count,"
            << "sdk_frame,"
            << "width,"
            << "height,"
            << "frame_len,"
            << "pixel_type,"
            << "file_offset,"
            << "lidar_sync_ns\n";
    }


    // ========================================================
    // 正式写每张相机
    // ========================================================

    uint64_t write_count =
        0;


    for (const auto& source_row :
         rows_)
    {
        CsvRow row =
            source_row;


        // ----------------------------------------------------
        // 相机相对于第一张图走了多少frame
        // ----------------------------------------------------

        const uint64_t
            camera_frame_offset =
                row.sdk_frame
                -
                first_sdk_frame_;


        // ----------------------------------------------------
        // 关键：
        //
        // 后续不再做任何host时间转换。
        //
        // 直接根据初始frame关系递推。
        // ----------------------------------------------------

        const uint64_t
            lidar_frame_index =
                first_matched_lidar_frame_index_
                +
                camera_frame_offset;


        // ----------------------------------------------------
        // 对应LiDAR frame的实际第一点时间
        // ----------------------------------------------------

        const uint64_t
            lidar_timestamp_ns =
                lidar_frame_timestamps_.at(
                    lidar_frame_index);


        // ----------------------------------------------------
        // 覆盖CSV第8列
        // ----------------------------------------------------

        row.columns[7] =
            std::to_string(
                lidar_timestamp_ns);


        // ----------------------------------------------------
        // 输出当前行
        // ----------------------------------------------------

        for (size_t i = 0;
             i < row.columns.size();
             ++i)
        {
            if (i != 0)
            {
                output << ',';
            }


            output
                << row.columns[i];
        }


        output << '\n';


        ++write_count;


        // 不需要每一帧都刷日志
        if (write_count == 1 ||
            write_count % 50 == 0 ||
            write_count == rows_.size())
        {
            std::cout
                << "camera sdk="
                << row.sdk_frame
                << " -> lidar frame="
                << lidar_frame_index
                << " -> lidar_sync_ns="
                << lidar_timestamp_ns
                << std::endl;
        }
    }


    if (!output.good())
    {
        std::cerr
            << "写CSV过程中发生错误"
            << std::endl;

        return false;
    }


    std::cout
        << "================ OUTPUT ================="
        << std::endl;


    std::cout
        << "sync csv   : "
        << output_csv_path_
        << std::endl;


    std::cout
        << "image count: "
        << write_count
        << std::endl;


    std::cout
        << "========================================="
        << std::endl;


    return true;
}


// ============================================================
// 整体同步流程
// ============================================================

bool PcapImageTimeSync::run()
{
    // ========================================================
    // 1. 读取原始图像CSV
    // ========================================================

    if (!loadCsv())
    {
        return false;
    }


    // ========================================================
    // 2. LiDAR自己确定frame0起点
    //
    // PCAP第一个有效LiDAR UDP。
    //
    // 相机完全不参与。
    // ========================================================

    if (!findReferenceUdp())
    {
        return false;
    }


    // ========================================================
    // 3. 从第一个LiDAR UDP开始恢复全部100ms frame
    // ========================================================

    if (!buildLidarFrameTimestamps())
    {
        return false;
    }


    // ========================================================
    // 4. 第一张相机只匹配一次
    //
    // 得到：
    //
    // first_matched_lidar_frame_index_
    // ========================================================

    if (!findFirstCameraLidarFrame())
    {
        return false;
    }


    // ========================================================
    // 5. 后续全部根据sdk_frame差值对应LiDAR frame
    //
    // 不再做host时间转换。
    // ========================================================

    if (!writeOutputCsv())
    {
        return false;
    }


    return true;
}