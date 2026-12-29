// ============================================================================
// rtk_socketcan_adaptor.cpp —— SocketCAN 输入适配层实现
// 唯一工作：socket初始化/poll/read + can_frame <-> CanFrameSignal 转换，不含业务逻辑
// ============================================================================

#include "hc_cgi610_rtk_can_driver_ros1/rtk_socketcan_adaptor.hpp"

#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>
#include <utility>

namespace hc_cgi610 {

bool ToCanFrameSignal(const can_frame& frame, int64_t timestamp_us, CanFrameSignal& signal)
{
    // 过滤扩展帧（手柄信号等）、RTR远程帧、错误帧、非8字节帧（RTK协议均为8字节标准帧）
    if ((frame.can_id & (CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_ERR_FLAG)) != 0 || frame.can_dlc != 8)
    {
        return false;
    }

    signal = CanFrameSignal{};
    signal.timestamp_us = timestamp_us;
    signal.id = frame.can_id & CAN_SFF_MASK;
    signal.length = frame.can_dlc;
    std::copy(frame.data, frame.data + frame.can_dlc, signal.data.begin());
    return true;
}

RtkSocketCanAdaptor::RtkSocketCanAdaptor(Blackboard& blackboard, std::string can_name)
    : blackboard_(blackboard), can_name_(std::move(can_name))
{
}

RtkSocketCanAdaptor::~RtkSocketCanAdaptor()
{
    Stop();
}

bool RtkSocketCanAdaptor::Start()
{
    if (can_name_.empty() || can_name_.size() >= IFNAMSIZ)
    {
        std::fprintf(stderr, "[rtk_can_driver_node] Invalid SocketCAN interface name: %s\n", can_name_.c_str());
        return false;
    }

    // 1. 尝试创建 SocketCAN 套接字
    socket_ = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (socket_ < 0)
    {
        std::fprintf(stderr, "[rtk_can_driver_node] Failed to open SocketCAN socket: %s\n", std::strerror(errno));
        return false;
    }

    // 2. 设置CAN设备名
    ifreq ifr{};
    std::strncpy(ifr.ifr_name, can_name_.c_str(), IFNAMSIZ - 1);
    if (ioctl(socket_, SIOCGIFINDEX, &ifr) < 0)
    {
        std::fprintf(stderr, "[rtk_can_driver_node] Failed to find SocketCAN interface %s: %s\n",
                     can_name_.c_str(), std::strerror(errno));
        Stop();
        return false;
    }

    // 3. 绑定CAN设备到套接字
    sockaddr_can addr{};
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;
    if (bind(socket_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0)
    {
        std::fprintf(stderr, "[rtk_can_driver_node] Failed to bind SocketCAN interface %s: %s\n",
                     can_name_.c_str(), std::strerror(errno));
        Stop();
        return false;
    }

    // 4. 设置为非阻塞
    const int flags = fcntl(socket_, F_GETFL, 0);
    if (flags < 0 || fcntl(socket_, F_SETFL, flags | O_NONBLOCK) < 0)
    {
        std::fprintf(stderr, "[rtk_can_driver_node] Failed to set SocketCAN non-blocking mode: %s\n", std::strerror(errno));
        Stop();
        return false;
    }
    std::fprintf(stderr, "[rtk_can_driver_node] SocketCAN initialized on %s\n", can_name_.c_str());
    return true;
}

void RtkSocketCanAdaptor::Stop()
{
    if (socket_ >= 0)
    {
        close(socket_);
        socket_ = -1;
    }
}

void RtkSocketCanAdaptor::PollOnce(int64_t timestamp_us)
{
    if (socket_ < 0)
    {
        return;
    }

    pollfd pfd{};
    pfd.fd = socket_;
    pfd.events = POLLIN;
    const int poll_result = poll(&pfd, 1, 2); // 2ms等待，兼顾唤醒及时性与CPU占用
    if (poll_result < 0)
    {
        if (errno != EINTR)
        {
            std::fprintf(stderr, "[rtk_can_driver_node] SocketCAN poll failed: %s\n", std::strerror(errno));
        }
        return;
    }
    if (poll_result == 0 || (pfd.revents & POLLIN) == 0)
    {
        return;
    }

    // 排空循环：一次PollOnce处理全部缓存帧，突发帧不积压
    while (true)
    {
        can_frame frame{};
        const ssize_t bytes_read = read(socket_, &frame, sizeof(frame));
        if (bytes_read == static_cast<ssize_t>(sizeof(frame)))
        {
            CanFrameSignal signal;
            if (ToCanFrameSignal(frame, timestamp_us, signal))
            {
                blackboard_.PushCanFrame(signal);
            }
            continue;
        }
        if (bytes_read < 0 && (errno == EAGAIN || errno == EWOULDBLOCK))
        {
            break; // 缓存已排空
        }
        if (bytes_read < 0)
        {
            std::fprintf(stderr, "[rtk_can_driver_node] SocketCAN read failed: %s\n", std::strerror(errno));
        }
        break;
    }
}

} // namespace hc_cgi610
