#pragma once

// ============================================================================
// rtk_socketcan_adaptor.hpp —— SocketCAN 输入适配层
// 职责（对齐模板）：
//   a. SocketCAN套接字初始化/关闭；
//   b. poll(2ms)等待 + 非阻塞排空read，一次PollOnce处理全部缓存帧；
//   c. can_frame -> 域结构体CanFrameSignal 转换（过滤扩展帧/RTR/错误帧/非8字节帧）；
//   d. 有效帧Push到黑板FIFO队列；
//   不包含任何业务逻辑（不解析RTK、不做故障诊断），不依赖任何中间件SDK。
// ============================================================================

#include "hc_cgi610_rtk_can_driver_ros1/blackboard.h"

#include <cstdint>
#include <linux/can.h>
#include <string>

namespace hc_cgi610 {

// CAN帧转换：过滤扩展帧（手柄信号等）、RTR远程帧、错误帧、非8字节帧（RTK协议均为8字节标准帧）
// 转换成功返回true，否则返回false
bool ToCanFrameSignal(const can_frame& frame, int64_t timestamp_us, CanFrameSignal& signal);

class RtkSocketCanAdaptor {
public:
    RtkSocketCanAdaptor(Blackboard& blackboard, std::string can_name);
    ~RtkSocketCanAdaptor();

    // 初始化SocketCAN；失败返回false（节点不退出，心跳会上报无数据故障Y2301）
    bool Start();
    void Stop();

    // poll(2ms)等待 + 排空read循环，将所有有效CAN帧Push到黑板FIFO队列
    // timestamp_us：本次poll的时间戳（写入帧信号）
    void PollOnce(int64_t timestamp_us);

private:
    Blackboard& blackboard_;
    std::string can_name_;
    int socket_{-1};
};

} // namespace hc_cgi610
