#pragma once

#include <atomic>
#include <string>
#include <vector>
#include <sstream>
#include <iostream>
#include <filesystem>
#include <cstring>

#include <pthread.h>

#include <sys/types.h>
#include <sys/wait.h>

#include <signal.h>
#include <unistd.h>
#include <errno.h>
#include <spawn.h>

#include <opencv2/opencv.hpp>


// posix_spawnp() 启动子进程时继承当前进程环境变量
extern char **environ;


// ============================================================
// TcpdumpCapture
//
// 功能：
// 1. 从 YAML 读取 tcpdump 参数
// 2. 启动 tcpdump 子进程
// 3. 保存 PCAP
// 4. Ctrl+C 时通过 SIGINT 正常关闭 tcpdump
//
// 不创建 session 目录。
// PCAP 保存目录、PCAP 名称完全由 YAML 指定。
// ============================================================

class TcpdumpCapture
{
public:

    TcpdumpCapture()
        : thread_id_{},
          thread_created_(false),
          pid_(-1),
          running_(false),
          stop_requested_(false)
    {
    }


    // 禁止复制
    TcpdumpCapture(const TcpdumpCapture &) = delete;

    TcpdumpCapture &operator=(const TcpdumpCapture &) = delete;


    ~TcpdumpCapture()
    {
        stop();
        join();
    }


    // ========================================================
    // 从 YAML 读取参数
    // ========================================================

    bool loadParams(const cv::FileStorage &params)
    {
        // ----------------------------------------------------
        // 1. LiDAR 网口
        //
        // TcpdumpInterface: "enp1s0"
        // ----------------------------------------------------

        if (!params["TcpdumpInterface"].empty())
        {
            params["TcpdumpInterface"] >> interface_;
        }

        if (interface_.empty())
        {
            std::cerr
                << "[TcpdumpCapture] TcpdumpInterface is empty."
                << std::endl;

            return false;
        }


        // ----------------------------------------------------
        // 2. PCAP 保存目录
        //
        // TcpdumpPcapPath: "/home/cat/data/lidar"
        // ----------------------------------------------------

        if (!params["TcpdumpPcapPath"].empty())
        {
            params["TcpdumpPcapPath"] >> pcap_path_;
        }

        if (pcap_path_.empty())
        {
            std::cerr
                << "[TcpdumpCapture] TcpdumpPcapPath is empty."
                << std::endl;

            return false;
        }


        // ----------------------------------------------------
        // 3. PCAP 文件名
        //
        // TcpdumpPcapName: "lidar.pcap"
        // ----------------------------------------------------

        if (!params["TcpdumpPcapName"].empty())
        {
            params["TcpdumpPcapName"] >> pcap_name_;
        }

        if (pcap_name_.empty())
        {
            std::cerr
                << "[TcpdumpCapture] TcpdumpPcapName is empty."
                << std::endl;

            return false;
        }


        // ----------------------------------------------------
        // 4. tcpdump 过滤条件
        //
        // TcpdumpFilter: "udp"
        //
        // 也可以：
        //
        // TcpdumpFilter: "udp port 56301"
        // ----------------------------------------------------

        if (!params["TcpdumpFilter"].empty())
        {
            params["TcpdumpFilter"] >> filter_;
        }

        if (filter_.empty())
        {
            filter_ = "udp";
        }


        // ----------------------------------------------------
        // 5. 拼接完整 PCAP 路径
        //
        // /home/cat/data/lidar
        // +
        // lidar.pcap
        //
        // =
        //
        // /home/cat/data/lidar/lidar.pcap
        // ----------------------------------------------------

        pcap_file_ =
            (
                std::filesystem::path(pcap_path_)
                /
                pcap_name_
            ).string();


        // 创建 YAML 指定的 PCAP 保存目录
        if (!preparePcapDirectory())
        {
            return false;
        }


        // 打印参数
        std::cout
            << "[TcpdumpCapture] config loaded"
            << std::endl;

        std::cout
            << "  interface : "
            << interface_
            << std::endl;

        std::cout
            << "  pcap path : "
            << pcap_path_
            << std::endl;

        std::cout
            << "  pcap name : "
            << pcap_name_
            << std::endl;

        std::cout
            << "  pcap file : "
            << pcap_file_
            << std::endl;

        std::cout
            << "  filter    : "
            << filter_
            << std::endl;


        return true;
    }


    // ========================================================
    // 启动 tcpdump
    //
    // 路径已经全部从 YAML 得到，
    // 所以 start() 不需要参数。
    // ========================================================

    bool start()
    {
        if (running_.load())
        {
            std::cerr
                << "[TcpdumpCapture] tcpdump already running."
                << std::endl;

            return false;
        }


        stop_requested_.store(false);

        running_.store(false);

        pid_.store(-1);


        // 创建 tcpdump 管理线程
        const int ret =
            pthread_create(
                &thread_id_,
                nullptr,
                &TcpdumpCapture::ThreadEntry,
                this);


        if (ret != 0)
        {
            std::cerr
                << "[TcpdumpCapture] pthread_create failed: "
                << strerror(ret)
                << std::endl;

            return false;
        }


        thread_created_ = true;


        // ----------------------------------------------------
        // 等待 tcpdump 子进程创建
        //
        // 最多等待约 1 秒
        // ----------------------------------------------------

        for (int i = 0; i < 100; ++i)
        {
            if (pid_.load() > 0)
            {
                break;
            }

            usleep(10000);
        }


        if (pid_.load() <= 0)
        {
            std::cerr
                << "[TcpdumpCapture] tcpdump start failed."
                << std::endl;

            stop();

            join();

            return false;
        }


        // 再等100ms检查是否启动后立即失败
        usleep(100000);


        if (!running_.load())
        {
            std::cerr
                << "[TcpdumpCapture] tcpdump exited immediately."
                << std::endl;

            join();

            return false;
        }


        std::cout
            << "[TcpdumpCapture] tcpdump started, pid="
            << pid_.load()
            << std::endl;


        return true;
    }


    // ========================================================
    // 停止 tcpdump
    //
    // 使用 SIGINT 而不是 SIGKILL，
    // 让 tcpdump 正常关闭 PCAP 文件。
    // ========================================================

    void stop()
    {
        stop_requested_.store(true);


        const pid_t child_pid =
            pid_.load();


        if (child_pid > 0)
        {
            kill(
                child_pid,
                SIGINT);
        }
    }


    // 等待管理线程退出
    void join()
    {
        if (!thread_created_)
        {
            return;
        }


        pthread_join(
            thread_id_,
            nullptr);


        thread_created_ = false;
    }


    bool isRunning() const
    {
        return running_.load();
    }


    const std::string &pcapFile() const
    {
        return pcap_file_;
    }


private:

    // ========================================================
    // 创建 PCAP 保存目录
    // ========================================================

    bool preparePcapDirectory()
    {
        std::error_code ec;


        std::filesystem::create_directories(
            pcap_path_,
            ec);


        if (ec)
        {
            std::cerr
                << "[TcpdumpCapture] create PCAP directory failed: "
                << pcap_path_
                << ", error="
                << ec.message()
                << std::endl;

            return false;
        }


        return true;
    }


    // pthread 静态入口
    static void *ThreadEntry(void *arg)
    {
        TcpdumpCapture *self =
            static_cast<TcpdumpCapture *>(arg);


        self->ThreadFunc();


        return nullptr;
    }


    // ========================================================
    // tcpdump 真正运行线程
    // ========================================================

    void ThreadFunc()
    {
        // ----------------------------------------------------
        // 构造命令：
        //
        // tcpdump
        //   -i enp1s0
        //   -s 0
        //   -U
        //   -w /home/cat/data/lidar/lidar.pcap
        //   udp
        //
        // ----------------------------------------------------

        std::vector<std::string> argument_strings;


        argument_strings.emplace_back(
            "tcpdump");


        // 指定网口
        argument_strings.emplace_back(
            "-i");

        argument_strings.emplace_back(
            interface_);


        // 抓完整数据包
        argument_strings.emplace_back(
            "-s");

        argument_strings.emplace_back(
            "0");


        // packet-buffered
        // 尽快把包写入PCAP
        argument_strings.emplace_back(
            "-U");


        // 输出文件
        argument_strings.emplace_back(
            "-w");

        argument_strings.emplace_back(
            pcap_file_);


        // ----------------------------------------------------
        // TcpdumpFilter 允许写多个关键字：
        //
        // "udp"
        //
        // 或：
        //
        // "udp port 56301"
        //
        // 所以这里按空格拆分。
        // ----------------------------------------------------

        if (!filter_.empty())
        {
            std::istringstream iss(
                filter_);


            std::string token;


            while (iss >> token)
            {
                argument_strings.emplace_back(
                    token);
            }
        }


        // string -> char*
        std::vector<char *> argv;


        for (auto &arg : argument_strings)
        {
            argv.push_back(
                arg.data());
        }


        argv.push_back(
            nullptr);


        // tcpdump子进程PID
        pid_t child_pid =
            -1;


        // ====================================================
        // 启动tcpdump
        // ========================================================

        const int ret =
            posix_spawnp(
                &child_pid,
                "tcpdump",
                nullptr,
                nullptr,
                argv.data(),
                environ);


        if (ret != 0)
        {
            std::cerr
                << "[TcpdumpCapture] posix_spawnp failed: "
                << strerror(ret)
                << std::endl;


            running_.store(false);

            pid_.store(-1);


            return;
        }


        pid_.store(
            child_pid);


        running_.store(
            true);


        int status =
            0;


        // ====================================================
        // tcpdump运行阶段
        // ========================================================

        while (!stop_requested_.load())
        {
            const pid_t wait_ret =
                waitpid(
                    child_pid,
                    &status,
                    WNOHANG);


            // tcpdump自己退出
            if (wait_ret == child_pid)
            {
                running_.store(false);

                pid_.store(-1);


                printExitStatus(
                    status);


                return;
            }


            if (
                wait_ret < 0
                &&
                errno != EINTR)
            {
                std::cerr
                    << "[TcpdumpCapture] waitpid failed: "
                    << strerror(errno)
                    << std::endl;


                running_.store(false);

                pid_.store(-1);


                return;
            }


            // 100ms检查一次
            usleep(100000);
        }


        // ====================================================
        // 收到stop请求
        // ========================================================

        if (kill(child_pid, 0) == 0)
        {
            kill(
                child_pid,
                SIGINT);
        }


        // 等待tcpdump彻底退出
        while (true)
        {
            const pid_t wait_ret =
                waitpid(
                    child_pid,
                    &status,
                    0);


            if (wait_ret == child_pid)
            {
                break;
            }


            if (
                wait_ret < 0
                &&
                errno == EINTR)
            {
                continue;
            }


            break;
        }


        running_.store(false);

        pid_.store(-1);


        printExitStatus(
            status);
    }


    void printExitStatus(int status)
    {
        if (WIFEXITED(status))
        {
            std::cout
                << "[TcpdumpCapture] tcpdump exited, code="
                << WEXITSTATUS(status)
                << std::endl;
        }
        else if (WIFSIGNALED(status))
        {
            std::cout
                << "[TcpdumpCapture] tcpdump stopped by signal="
                << WTERMSIG(status)
                << std::endl;
        }


        std::cout
            << "[TcpdumpCapture] PCAP saved: "
            << pcap_file_
            << std::endl;
    }


private:

    // YAML读取：LiDAR网口
    std::string interface_;


    // YAML读取：PCAP保存目录
    std::string pcap_path_;


    // YAML读取：PCAP文件名
    std::string pcap_name_;


    // YAML读取：tcpdump过滤器
    std::string filter_;


    // 拼接后的完整PCAP文件路径
    std::string pcap_file_;


    // tcpdump管理线程
    pthread_t thread_id_;


    bool thread_created_;


    // tcpdump子进程PID
    std::atomic<pid_t> pid_;


    // tcpdump是否运行
    std::atomic<bool> running_;


    // 是否收到停止请求
    std::atomic<bool> stop_requested_;
};