// ============================================================================
// rtk_ros1_sub_adaptor.cpp —— ROS1 topic输入适配层实现
// 唯一工作：【RtkUdpRaw话题消息 -> 黑板域信号】转换，不含业务逻辑
// ============================================================================

#include "hc_cgi610_rtk_can_driver_ros1/rtk_ros1_sub_adaptor.hpp"

namespace hc_cgi610 {

std::array<CanFrameSignal, 7> UnpackRtkUdpRaw(const interfaces::RtkUdpRaw& msg, int64_t timestamp_us)
{
    // 按线上帧序还原（800帧头在前，业务周期同步依赖它）
    const std::pair<uint32_t, uint64_t> id_val[7] = {
        {800u, msg.can_id_800}, {803u, msg.can_id_803}, {805u, msg.can_id_805},
        {810u, msg.can_id_810}, {811u, msg.can_id_811}, {813u, msg.can_id_813},
        {814u, msg.can_id_814}};

    std::array<CanFrameSignal, 7> frames;
    for (size_t i = 0; i < frames.size(); ++i)
    {
        frames[i].id = id_val[i].first;
        frames[i].length = 8;
        frames[i].timestamp_us = timestamp_us;
        for (int b = 0; b < 8; ++b)
        {
            // 小端还原：uint64最低字节 = 线上byte0
            // （实际线上数据格式：uint64 = d[7]<<56 | ... | d[0]，等价于小端主机直接memcpy；
            frames[i].data[b] = static_cast<uint8_t>((id_val[i].second >> (8 * b)) & 0xFF);
            // 大端序
            // frames[i].data[b] = static_cast<uint8_t>((id_val[i].second >> (8 * (7 - b))) & 0xFF);
        }
    }
    return frames;
}

RtkRos1SubAdaptor::RtkRos1SubAdaptor(ros::NodeHandle& nh,
                                     Blackboard& blackboard,
                                     const std::string& topic_name)
    : nh_(nh), blackboard_(blackboard), topic_name_(topic_name)
{
}

void RtkRos1SubAdaptor::Start()
{
    sub_ = nh_.subscribe<interfaces::RtkUdpRaw>(topic_name_, 10,
                                                &RtkRos1SubAdaptor::OnRtkUdpRawMsg, this);
    ROS_INFO("[rtk_can_driver_node] Sub adaptor started. subscribe %s", topic_name_.c_str());
}

void RtkRos1SubAdaptor::Stop()
{
    sub_.shutdown();
}

void RtkRos1SubAdaptor::OnRtkUdpRawMsg(const interfaces::RtkUdpRaw::ConstPtr& msg)
{
    const int64_t now_us = NowUs(); // 用到达时刻作为帧时间戳（业务看门狗阈值均为1s级，足够）

    // 1. 还原7个CAN帧并按帧序Push黑板FIFO（业务ProcessPendingFrames照常取帧解析）
    const auto frames = UnpackRtkUdpRaw(*msg, now_us);
    for (const auto& f : frames)
    {
        blackboard_.PushCanFrame(f);
    }

    // 2. 转发节点心跳写入黑板（业务据此检测转发程序节拍是否冻结）
    ForwarderSignal fwd;
    fwd.timestamp_us = now_us;
    fwd.heartbeat_status = msg->heartbeat_status;
    fwd.msg_seq = ++msg_seq_;
    blackboard_.SetForwarder(fwd);
}

} // namespace hc_cgi610
