#pragma once

// ============================================================================
// rtk_ros1_sub_adaptor.hpp —— ROS1 topic输入适配层
// 职责（对齐模板）：
//   a. 订阅UDP转发程序下发的RtkUdpRaw话题（默认 /rtk_udp_raw）；
//   b. 将msg中7个uint64原始CAN帧按小端序还原成 CanFrameSignal（线上d[0]在uint64最低字节）；
//   c. 按线上帧序 800→803→805→810→811→813→814 Push到黑板FIFO队列；
//   d. 把转发节点心跳heartbeat_status写入黑板（业务据此做转发心跳冻结检测）；
//   不包含任何业务逻辑。
// ============================================================================

#include "hc_cgi610_rtk_can_driver_ros1/blackboard.h"

#include <array>
#include <cstdint>
#include <string>

#include <ros/ros.h>
#include <interfaces/RtkUdpRaw.h>

namespace hc_cgi610 {

// RtkUdpRaw msg -> 7帧还原（自由函数，可单元测试）
// 返回帧序固定为 800/803/805/810/811/813/814（800帧头在前，业务周期同步依赖它）
std::array<CanFrameSignal, 7> UnpackRtkUdpRaw(const interfaces::RtkUdpRaw& msg, int64_t timestamp_us);

class RtkRos1SubAdaptor  {
public:
    RtkRos1SubAdaptor(ros::NodeHandle& nh,
                      Blackboard& blackboard,
                      const std::string& topic_name);
    ~RtkRos1SubAdaptor() = default;

    void Start();
    void Stop();

private:
    // 订阅回调：ROS消息 -> 域结构体 -> 写黑板（unpack + Push FIFO + 更新转发心跳）
    void OnRtkUdpRawMsg(const interfaces::RtkUdpRaw::ConstPtr& msg);

    ros::NodeHandle nh_;
    Blackboard& blackboard_;
    std::string topic_name_{"/rtk_udp_raw"};
    ros::Subscriber sub_;
    uint64_t msg_seq_{0};
};

} // namespace hc_cgi610
