// ============================================================================
// rtk_ros1_pub_adaptor.cpp —— ROS1 输出适配层实现
// 唯一工作：【黑板域信号 <-> ROS1 消息】转换与发布，不含业务逻辑
// ============================================================================

#include "hc_cgi610_rtk_can_driver_ros1/rtk_ros1_pub_adaptor.hpp"

namespace hc_cgi610 {

interfaces::rtk_cgi610 ToRtkMessage(const RtkDataSignal& sig, const ros::Time& stamp)
{
    interfaces::rtk_cgi610 msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = "rtk_cgi610";
    msg.alt = sig.alt;
    msg.heading = sig.heading;
    msg.pitch = sig.pitch;
    msg.roll = sig.roll;
    msg.lon = sig.lon;
    msg.lat = sig.lat;
    msg.ee = sig.ee;
    msg.nn = sig.nn;
    msg.uu = sig.uu;
    return msg;
}

interfaces::rtk_status ToRtkStatusMessage(const RtkStatusSignal& sig, const ros::Time& stamp)
{
    interfaces::rtk_status msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = "rtk_status";
    msg.system_state = sig.system_state;
    msg.satellite_status = sig.satellite_status;
    msg.gps_age = sig.gps_age;
    msg.GpsNumSats1 = sig.gps_num_sats1;   // ROS1 msg字段名为大写 GpsNumSats1/2
    msg.GpsNumSats2 = sig.gps_num_sats2;
    msg.heading_sigma = sig.heading_sigma;
    return msg;
}

std_msgs::Float32 ToHeading2SwingMessage(const Heading2SwingSignal& sig)
{
    std_msgs::Float32 msg;
    msg.data = sig.heading2swing;
    return msg;
}

std_msgs::UInt32 ToHeartbeatMessage(const RtkHeartbeatSignal& sig)
{
    std_msgs::UInt32 msg;
    msg.data = (static_cast<uint32_t>(sig.counter) << 16) |
               (static_cast<uint32_t>(sig.status_bits) & 0xFFFFu);
    return msg;
}

RtkRos1PubAdaptor::RtkRos1PubAdaptor(ros::NodeHandle& nh,
                                     Blackboard& blackboard,
                                     double pub_hz,
                                     bool status_pub_enable,
                                     const std::string& rtk_can_msg_topic)
    : nh_(nh),
      blackboard_(blackboard),
      pub_hz_(pub_hz),
      status_pub_enable_(status_pub_enable),
      rtk_can_msg_topic_(rtk_can_msg_topic)
{
}

void RtkRos1PubAdaptor::Start()
{
    // 发布话题（黑板 -> ROS1）
    rtk_msg_pub_ = nh_.advertise<interfaces::rtk_cgi610>(rtk_can_msg_topic_, 10);
    heading2swing_pub_ = nh_.advertise<std_msgs::Float32>("/heading2swing_topic", 10);
    rtk_status_pub_ = nh_.advertise<interfaces::rtk_status>("/rtk_status_topic", 10);
    heartbeat_pub_ = nh_.advertise<std_msgs::UInt32>("/rtkSafety_topic", 10);

    // 定时向外转发黑板数据：定位数据/状态/回转角（频率=rtk_can_msg_pub_hz）
    pub_timer_ = nh_.createTimer(ros::Duration(1.0 / pub_hz_),
                                 &RtkRos1PubAdaptor::PublishLoop, this);

    ROS_INFO("[rtk_can_driver_node] Adaptor started. pub %s @ %.2f Hz, heartbeat /rtkSafety_topic @ 10 Hz(business-tick)",
             rtk_can_msg_topic_.c_str(), pub_hz_);
}

void RtkRos1PubAdaptor::Stop()
{
    pub_timer_.stop();
    rtk_msg_pub_.shutdown();
    heading2swing_pub_.shutdown();
    rtk_status_pub_.shutdown();
    heartbeat_pub_.shutdown();
}

void RtkRos1PubAdaptor::PublishLoop(const ros::TimerEvent&)
{
    // ---- /rtk_can_msg：有缓存数据即按定时频率发布（与原行为一致） ----
    auto data_opt = blackboard_.GetRtkData();
    if (data_opt.has_value() && data_opt->valid)
    {
        rtk_msg_pub_.publish(ToRtkMessage(data_opt.value(), ros::Time::now()));
    }

    // ---- /rtk_status_topic：开关开启且数据有更新时发布（按序号去重） ----
    if (status_pub_enable_)
    {
        auto st_opt = blackboard_.GetRtkStatus();
        if (st_opt.has_value() && st_opt->seq != last_status_seq_)
        {
            last_status_seq_ = st_opt->seq;
            rtk_status_pub_.publish(ToRtkStatusMessage(st_opt.value(), ros::Time::now()));
        }
    }

    // ---- /heading2swing_topic：数据有更新时发布（按序号去重） ----
    auto h2s_opt = blackboard_.GetHeading2Swing();
    if (h2s_opt.has_value() && h2s_opt->seq != last_h2s_seq_)
    {
        last_h2s_seq_ = h2s_opt->seq;
        heading2swing_pub_.publish(ToHeading2SwingMessage(h2s_opt.value()));
    }
}

void RtkRos1PubAdaptor::PublishHeartbeat()
{
    // 由core runner在业务10Hz节拍触发时调用；业务侧尚未写入时跳过
    auto hb_opt = blackboard_.GetHeartbeat();
    if (!hb_opt.has_value())
    {
        return;
    }
    heartbeat_pub_.publish(ToHeartbeatMessage(hb_opt.value()));
}

} // namespace hc_cgi610
