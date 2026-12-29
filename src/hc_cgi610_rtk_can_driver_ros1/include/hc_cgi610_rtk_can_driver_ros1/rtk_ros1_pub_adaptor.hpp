#pragma once

// ============================================================================
// rtk_ros1_pub_adaptor.hpp —— ROS1 输出适配层
// 职责（对齐模板）：只做 黑板域信号 -> ROS1消息 转换与发布，不含业务逻辑。
//   发布话题：/rtk_can_msg、/rtk_status_topic、/heading2swing_topic、/rtkSafety_topic
//   心跳由业务节拍触发发布（PublishHeartbeat由core runner在业务10Hz节拍调用）
// 
// ============================================================================

#include "hc_cgi610_rtk_can_driver_ros1/blackboard.h"

#include <cstdint>
#include <string>

#include <ros/ros.h>
#include <std_msgs/Float32.h>
#include <std_msgs/UInt32.h>

#include <interfaces/rtk_cgi610.h>
#include <interfaces/rtk_status.h>

namespace hc_cgi610 {

// ========== 自由转换函数：域结构体 -> ROS1消息（可独立单元测试） ==========
interfaces::rtk_cgi610 ToRtkMessage(const RtkDataSignal& sig, const ros::Time& stamp);
interfaces::rtk_status ToRtkStatusMessage(const RtkStatusSignal& sig, const ros::Time& stamp);
std_msgs::Float32 ToHeading2SwingMessage(const Heading2SwingSignal& sig);
// heartbeat_word = (counter << 16) | status_bits
std_msgs::UInt32 ToHeartbeatMessage(const RtkHeartbeatSignal& sig);

class RtkRos1PubAdaptor  {
public:
    RtkRos1PubAdaptor(ros::NodeHandle& nh,
                      Blackboard& blackboard,
                      double pub_hz,
                      bool status_pub_enable,
                      const std::string& rtk_can_msg_topic);
    ~RtkRos1PubAdaptor() = default;

    void Start();
    void Stop();

    // 心跳发布：由core runner在业务10Hz节拍触发时调用（节拍由业务掌握，adaptor只发布）
    void PublishHeartbeat();

private:
    // 定时器回调（频率=rtk_can_msg_pub_hz）：黑板 -> /rtk_can_msg、/rtk_status_topic、/heading2swing_topic
    void PublishLoop(const ros::TimerEvent& event);

    ros::NodeHandle nh_;
    Blackboard& blackboard_;

    ros::Publisher rtk_msg_pub_;
    ros::Publisher rtk_status_pub_;
    ros::Publisher heading2swing_pub_;
    ros::Publisher heartbeat_pub_;

    ros::Timer pub_timer_;

    double pub_hz_{10.0};              // /rtk_can_msg 发布频率（Hz）
    bool status_pub_enable_{false};    // 是否发布 /rtk_status_topic
    std::string rtk_can_msg_topic_{"/rtk_can_msg"};

    // 记录上一次发布的信号序号，避免重复刷屏
    uint64_t last_status_seq_{0};
    uint64_t last_h2s_seq_{0};
};

} // namespace hc_cgi610
