#pragma once

#include <string>
#include <vector>
#include <sstream>
#include <iostream>
#include <filesystem>
#include <cstring>

#include <sys/types.h>
#include <sys/wait.h>

#include <signal.h>
#include <unistd.h>
#include <errno.h>
#include <spawn.h>

#include <opencv2/opencv.hpp>



extern char **environ;


// ============================================================
// TcpdumpCapture
//
//
// 程序结构：
//
// main进程
//    │
//    ├── posix_spawnp()
//    │       │
//    │       ↓
//    │    tcpdump子进程
//    │       │
//    │       ↓
//    │    lidar.pcap
//    │
//    ↓
// Camera采集

// ============================================================

class TcpdumpCapture
{
public:

    // ========================================================
    // 构造函数
    // ========================================================

    TcpdumpCapture()
        : pid_(-1)
    {
    }


    // 禁止复制
    TcpdumpCapture(
        const TcpdumpCapture &) = delete;


    TcpdumpCapture &operator=(
        const TcpdumpCapture &) = delete;


    ~TcpdumpCapture()
    {
        stop();

        wait();
    }

    bool loadParams(
        const cv::FileStorage &params)
    {
        // ====================================================
        // 网口
        // ====================================================

        if (!params["TcpdumpInterface"].empty())
        {
            params["TcpdumpInterface"]
                >>
                interface_;
        }


        if (interface_.empty())
        {
            std::cerr
                << "[TcpdumpCapture] "
                << "TcpdumpInterface is empty."
                << std::endl;

            return false;
        }


        // ====================================================
        // PCAP保存路径
        // ====================================================

        if (!params["TcpdumpPcapPath"].empty())
        {
            params["TcpdumpPcapPath"]
                >>
                pcap_path_;
        }


        if (pcap_path_.empty())
        {
            std::cerr
                << "[TcpdumpCapture] "
                << "TcpdumpPcapPath is empty."
                << std::endl;

            return false;
        }


        // ====================================================
        // PCAP文件名称
        // ====================================================

        if (!params["TcpdumpPcapName"].empty())
        {
            params["TcpdumpPcapName"]
                >>
                pcap_name_;
        }


        if (pcap_name_.empty())
        {
            std::cerr
                << "[TcpdumpCapture] "
                << "TcpdumpPcapName is empty."
                << std::endl;

            return false;
        }


        // ====================================================
        // 创建PCAP目录
        // ====================================================

        std::error_code ec;


        std::filesystem::create_directories(
            pcap_path_,
            ec);


        if (ec)
        {
            std::cerr
                << "[TcpdumpCapture] "
                << "Create pcap directory failed: "
                << pcap_path_
                << ", error="
                << ec.message()
                << std::endl;

            return false;
        }


        // ====================================================
        // 拼接最终PCAP路径
        //
        // /home/cat/data/lidar
        // +
        // mid360.pcap
        //
        // =
        //
        // /home/cat/data/lidar/mid360.pcap
        // ====================================================

        pcap_file_ =
            (
                std::filesystem::path(
                    pcap_path_)
                /
                pcap_name_
            ).string();


        std::cout
            << "[TcpdumpCapture] config:"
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


        return true;
    }


    // ========================================================
    // 启动tcpdump
    //
    // 不创建pthread。
    //
    // posix_spawnp()直接创建独立Linux子进程。
    // ========================================================

    bool start()
    {
        // 已经存在tcpdump
        if (pid_ > 0)
        {
            std::cerr
                << "[TcpdumpCapture] "
                << "tcpdump already started."
                << std::endl;

            return false;
        }


        std::vector<std::string> arguments;


        // 程序
        arguments.emplace_back(
            "tcpdump");


        // 网口
        arguments.emplace_back(
            "-i");


        arguments.emplace_back(
            interface_);


        // ====================================================
        // -s 0
        //
        // 不截断packet，
        // 保存完整数据包。
        // ====================================================

        arguments.emplace_back(
            "-s");


        arguments.emplace_back(
            "0");


        // ====================================================
        // -U
        //
        // packet-buffered输出。
        //
        // 让tcpdump尽快将packet写入PCAP。
        // ====================================================

        arguments.emplace_back(
            "-U");


        // 输出PCAP
        arguments.emplace_back(
            "-w");


        arguments.emplace_back(
            pcap_file_);



        std::vector<char *> argv;


        argv.reserve(
            arguments.size()
            +
            1);


        for (auto &argument : arguments)
        {
            argv.push_back(
                argument.data());
        }


        // argv最后必须nullptr
        argv.push_back(
            nullptr);


        // ====================================================
        // 创建tcpdump子进程
        // ====================================================

        pid_t child_pid =
            -1;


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
                << "[TcpdumpCapture] "
                << "posix_spawnp failed: "
                << strerror(ret)
                << std::endl;

            return false;
        }


        // 保存子进程PID
        pid_ =
            child_pid;

        usleep(
            150000);


        if (!isRunning())
        {
            std::cerr
                << "[TcpdumpCapture] "
                << "tcpdump exited immediately."
                << std::endl;

            return false;
        }


        std::cout
            << "[TcpdumpCapture] started."
            << std::endl;


        std::cout
            << "  PID  : "
            << pid_
            << std::endl;


        std::cout
            << "  PCAP : "
            << pcap_file_
            << std::endl;


        return true;
    }


    // ========================================================
    // 检查tcpdump是否仍在运行
    //
    // 使用waitpid(..., WNOHANG)
    //
    // 不会阻塞Camera主线程。
    // ========================================================

    bool isRunning()
    {
        if (pid_ <= 0)
        {
            return false;
        }


        int status =
            0;


        const pid_t ret =
            waitpid(
                pid_,
                &status,
                WNOHANG);


        // 0：
        //
        // 子进程仍在运行
        if (ret == 0)
        {
            return true;
        }


        // tcpdump已经退出
        if (ret == pid_)
        {
            printExitStatus(
                status);


            pid_ =
                -1;


            return false;
        }


        // waitpid被信号中断
        if (
            ret < 0
            &&
            errno == EINTR)
        {
            return true;
        }


        // 子进程已经被其他地方回收
        if (
            ret < 0
            &&
            errno == ECHILD)
        {
            pid_ =
                -1;


            return false;
        }


        if (ret < 0)
        {
            std::cerr
                << "[TcpdumpCapture] "
                << "waitpid failed: "
                << strerror(errno)
                << std::endl;


            pid_ =
                -1;


            return false;
        }


        return false;
    }

    void stop()
    {
        if (pid_ <= 0)
        {
            return;
        }


        std::cout
            << "[TcpdumpCapture] "
            << "send SIGINT to pid="
            << pid_
            << std::endl;


        if (
            kill(
                pid_,
                SIGINT)
            !=
            0)
        {
            // 如果进程已经退出
            if (errno != ESRCH)
            {
                std::cerr
                    << "[TcpdumpCapture] "
                    << "kill(SIGINT) failed: "
                    << strerror(errno)
                    << std::endl;
            }
        }
    }


    void wait()
    {
        if (pid_ <= 0)
        {
            return;
        }


        int status =
            0;


        while (true)
        {
            const pid_t ret =
                waitpid(
                    pid_,
                    &status,
                    0);


            if (ret == pid_)
            {
                printExitStatus(
                    status);


                pid_ =
                    -1;


                return;
            }


            if (
                ret < 0
                &&
                errno == EINTR)
            {
                continue;
            }


            if (
                ret < 0
                &&
                errno == ECHILD)
            {
                pid_ =
                    -1;


                return;
            }


            if (ret < 0)
            {
                std::cerr
                    << "[TcpdumpCapture] "
                    << "waitpid failed: "
                    << strerror(errno)
                    << std::endl;


                pid_ =
                    -1;


                return;
            }
        }
    }


    // 获取PID
    pid_t pid() const
    {
        return pid_;
    }


    // 获取PCAP完整路径
    const std::string &pcapFile() const
    {
        return pcap_file_;
    }


private:

    // ========================================================
    // tcpdump退出状态
    // ========================================================

    void printExitStatus(
        int status) const
    {
        if (WIFEXITED(status))
        {
            std::cout
                << "[TcpdumpCapture] "
                << "tcpdump exited, code="
                << WEXITSTATUS(status)
                << std::endl;
        }
        else if (WIFSIGNALED(status))
        {
            std::cout
                << "[TcpdumpCapture] "
                << "tcpdump stopped by signal="
                << WTERMSIG(status)
                << std::endl;
        }


        std::cout
            << "[TcpdumpCapture] "
            << "PCAP: "
            << pcap_file_
            << std::endl;
    }


private:

    // LiDAR网口
    std::string interface_;


    // PCAP保存目录
    std::string pcap_path_;


    // PCAP名称
    std::string pcap_name_;



    // 完整PCAP路径
    std::string pcap_file_;


    // tcpdump子进程PID
    pid_t pid_;
};