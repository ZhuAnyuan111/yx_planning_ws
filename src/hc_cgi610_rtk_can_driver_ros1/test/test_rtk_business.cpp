#include "hc_cgi610_rtk_can_driver_ros1/rtk_business.hpp"

#include <gtest/gtest.h>

#include <cstdio>
#include <fstream>

namespace hc_cgi610 {
namespace {

// 需要解析的7个CAN ID：800/803/805/810/811/813/814
constexpr const char* kIdStr = "800 0 0 803 805 0 0 0 0 810 811 0 813 814";

RtkCanConfig DefaultConfig()
{
    RtkCanConfig config;
    config.can_id_vec_str = kIdStr;
    config.all_data_num = 14;
    config.bool_rtk_log_enable = false;   // 测试不写日志文件
    config.param_file_path = "";          // yaml缺失时使用默认航向误差角0
    config.is_using_cgcs2000 = true;
    config.gps_num_sats_min_num = 6;
    config.no_data_max_num = 10;
    config.less_GpsNumSats_max_num = 10;
    config.invalid_data_max_num = 10;
    config.loss_data_max_num = 10;
    return config;
}

CanFrameSignal MakeFrame(uint32_t id, std::array<uint8_t, 8> data, int64_t ts = 100000)
{
    CanFrameSignal frame;
    frame.id = id;
    frame.data = data;
    frame.length = 8;
    frame.timestamp_us = ts;
    return frame;
}

// 803：定位状态（系统状态、卫星状态、差分延时、主/次天线搜星数）
// GpsAge=(d4<<8)|d5，0x0064=100 → 100×0.01=1.0s
CanFrameSignal Make803(uint8_t system_state, uint8_t satellite_status,
                       uint8_t sats1, uint8_t sats2, int64_t ts)
{
    return MakeFrame(803, {system_state, 0, satellite_status, 0, 0x00, 0x64, sats1, sats2}, ts);
}

// 810：姿态角（航向uint16 0.01deg）
CanFrameSignal Make810(uint16_t heading, int64_t ts)
{
    return MakeFrame(810, {static_cast<uint8_t>((heading >> 8) & 0xFF),
                           static_cast<uint8_t>(heading & 0xFF),
                           0, 0, 0, 0, 0, 0}, ts);
}

// 813/814：经纬度int64大端 1e-8
CanFrameSignal MakeInt64Frame(uint32_t id, int64_t value, int64_t ts)
{
    CanFrameSignal frame = MakeFrame(id, {}, ts);
    for (int i = 0; i < 8; ++i)
        frame.data[i] = static_cast<uint8_t>((static_cast<uint64_t>(value) >> (56 - 8 * i)) & 0xFF);
    return frame;
}

// 推送一个完整周期（7个ID），803固定解（系统2/卫星4，搜星10/10），航向100.0deg
void PushFullCycle(Blackboard& blackboard, int64_t ts,
                   uint8_t system_state = 2, uint8_t satellite_status = 4,
                   uint8_t sats1 = 10, uint8_t sats2 = 10, uint16_t heading = 10000)
{
    blackboard.PushCanFrame(MakeFrame(800, {0, 0, 0, 0, 0, 0, 0, 0}, ts));
    blackboard.PushCanFrame(Make803(system_state, satellite_status, sats1, sats2, ts));
    blackboard.PushCanFrame(MakeFrame(805, {0, 0, 0xC3, 0x50, 0, 0, 0, 0}, ts)); // alt=50000 -> 50.0m
    blackboard.PushCanFrame(Make810(heading, ts));
    blackboard.PushCanFrame(MakeFrame(811, {0, 0, 0, 0, 0, 0, 0, 0}, ts));
    blackboard.PushCanFrame(MakeInt64Frame(813, 11638000000LL, ts)); // lon=116.38deg (int64 ×1e-8)
    blackboard.PushCanFrame(MakeInt64Frame(814, 3990000000LL, ts));  // lat=39.90deg (int64 ×1e-8)
}

TEST(RtkBusinessTest, StartSucceedsWithValidConfig)
{
    Blackboard blackboard;
    RtkBusiness business(blackboard, DefaultConfig());

    EXPECT_TRUE(business.Start(0));
    EXPECT_EQ(business.GetDataNum(), 7);
}

TEST(RtkBusinessTest, StartFailsWithoutHeader800)
{
    RtkCanConfig config = DefaultConfig();
    config.can_id_vec_str = "0 0 0 803 805 0 0 0 0 810 811 0 813 814";
    Blackboard blackboard;
    RtkBusiness business(blackboard, config);

    EXPECT_FALSE(business.Start(0));
}

TEST(RtkBusinessTest, StartFailsWithEmptyIdString)
{
    RtkCanConfig config = DefaultConfig();
    config.can_id_vec_str = "";
    Blackboard blackboard;
    RtkBusiness business(blackboard, config);

    EXPECT_FALSE(business.Start(0));
}

TEST(RtkBusinessTest, PublishesParsedSignalsAfterCompleteCycle)
{
    Blackboard blackboard;
    RtkBusiness business(blackboard, DefaultConfig());
    ASSERT_TRUE(business.Start(0));

    PushFullCycle(blackboard, 100000);
    business.ProcessPendingFrames();

    // 定位数据信号
    const auto data = blackboard.GetRtkData();
    ASSERT_TRUE(data.has_value());
    EXPECT_TRUE(data->valid);
    EXPECT_FLOAT_EQ(data->heading, 100.0f);   // heading1 + delta(0)
    EXPECT_DOUBLE_EQ(data->alt, 50.0);
    EXPECT_DOUBLE_EQ(data->lon, 116.38);
    EXPECT_DOUBLE_EQ(data->lat, 39.9);
    EXPECT_GT(data->nn, 0.0);
    EXPECT_GT(data->ee, 0.0);      // lon=116.38距中央子午线117°约-0.62°，ee<500000但>0

    // 状态监控信号（803字段）
    const auto status = blackboard.GetRtkStatus();
    ASSERT_TRUE(status.has_value());
    EXPECT_EQ(status->system_state, 2);
    EXPECT_EQ(status->satellite_status, 4);
    EXPECT_EQ(status->gps_num_sats1, 10);
    EXPECT_EQ(status->gps_num_sats2, 10);
    EXPECT_FLOAT_EQ(status->gps_age, 1.0f);   // GpsAge=0x0064(100) * 0.01

    // 回转角信号：180 - (100 + 0) = 80
    const auto h2s = blackboard.GetHeading2Swing();
    ASSERT_TRUE(h2s.has_value());
    EXPECT_FLOAT_EQ(h2s->heading2swing, 80.0f);
}

// 航向归一化[0,360)：delta_RTK_heading=-7.0时，原始航向3.00°应输出356.0°而非-4.0°
// （RTK航向定义0~360度、顺时针为正）
TEST(RtkBusinessTest, HeadingWrappedInto0To360WithNegativeDelta)
{
    // 临时yaml：delta_RTK_heading=-7.0（与实车param_sy870.yaml一致）
    const std::string yaml_path = "/tmp/test_rtk_delta_heading.yaml";
    {
        std::ofstream ofs(yaml_path);
        ofs << "delta_RTK_heading: -7.0\n";
    }
    RtkCanConfig config = DefaultConfig();
    config.param_file_path = yaml_path;
    Blackboard blackboard;
    RtkBusiness business(blackboard, config);
    ASSERT_TRUE(business.Start(0));

    // 原始航向3.00°（raw=300，< |delta|）：3.0 + (-7.0) = -4.0 → 归一化 +360 = 356.0
    PushFullCycle(blackboard, 100000, /*system_state=*/2, /*satellite_status=*/4,
                  /*sats1=*/10, /*sats2=*/10, /*heading=*/300);
    business.ProcessPendingFrames();

    const auto data = blackboard.GetRtkData();
    ASSERT_TRUE(data.has_value());
    EXPECT_NEAR(data->heading, 356.0, 1e-4);

    // 原始航向100.00°：100.0 + (-7.0) = 93.0（正常区间不受影响）
    PushFullCycle(blackboard, 200000, /*system_state=*/2, /*satellite_status=*/4,
                  /*sats1=*/10, /*sats2=*/10, /*heading=*/10000);
    business.ProcessPendingFrames();
    const auto data2 = blackboard.GetRtkData();
    ASSERT_TRUE(data2.has_value());
    EXPECT_NEAR(data2->heading, 93.0, 1e-4);

    std::remove(yaml_path.c_str());
}

// 航向归一化[0,360)：delta_RTK_heading=+2.0时，原始航向359.00°应输出1.00°（超过360减360）
TEST(RtkBusinessTest, HeadingWrappedInto0To360WithPositiveDelta)
{
    const std::string yaml_path = "/tmp/test_rtk_delta_heading_pos.yaml";
    {
        std::ofstream ofs(yaml_path);
        ofs << "delta_RTK_heading: 2.0\n";
    }
    RtkCanConfig config = DefaultConfig();
    config.param_file_path = yaml_path;
    Blackboard blackboard;
    RtkBusiness business(blackboard, config);
    ASSERT_TRUE(business.Start(0));

    // 原始航向359.00°（raw=35900）：359.0 + 2.0 = 361.0 → 归一化 -360 = 1.0
    PushFullCycle(blackboard, 100000, /*system_state=*/2, /*satellite_status=*/4,
                  /*sats1=*/10, /*sats2=*/10, /*heading=*/35900);
    business.ProcessPendingFrames();

    const auto data = blackboard.GetRtkData();
    ASSERT_TRUE(data.has_value());
    EXPECT_NEAR(data->heading, 1.0, 1e-4);

    std::remove(yaml_path.c_str());
}

// 逐拍模拟：每个心跳节拍(0.1s)推一个完整周期并驱动节拍
// ticks 个心跳节拍后，返回黑板心跳的 status_bits
uint16_t DriveHeartbeat(RtkBusiness& business, Blackboard& blackboard,
                        bool push_cycle, int ticks, int64_t start_us,
                        uint8_t system_state = 2, uint8_t satellite_status = 4,
                        uint8_t sats1 = 10, uint8_t sats2 = 10)
{
    for (int i = 1; i <= ticks; ++i)
    {
        const int64_t now_us = start_us + static_cast<int64_t>(i) * 100000;
        if (push_cycle)
        {
            PushFullCycle(blackboard, now_us, system_state, satellite_status, sats1, sats2);
            business.ProcessPendingFrames();
        }
        business.CheckWatchdog(now_us);
        business.UpdateHeartbeat(now_us);
    }
    const auto hb = blackboard.GetHeartbeat();
    return hb.has_value() ? hb->status_bits : 0xFFFFu;
}

TEST(RtkBusinessTest, ReportsY2301AfterCanDataLost)
{
    Blackboard blackboard;
    RtkBusiness business(blackboard, DefaultConfig());
    ASSERT_TRUE(business.Start(0));

    // 完全无帧：1s后Status 1（无数据），再过 no_data_max_num(10) 拍 → Y2301(bit0=1)
    const uint16_t bits = DriveHeartbeat(business, blackboard, false, 25, 0);
    EXPECT_EQ(bits, 1u);
}

TEST(RtkBusinessTest, ReportsY2303WhenSatCountTooLow)
{
    Blackboard blackboard;
    RtkBusiness business(blackboard, DefaultConfig());
    ASSERT_TRUE(business.Start(0));

    // 每拍推完整周期但搜星数3/3(<6)：Status 4（搜星少），11拍后 → Y2303(bit2=4)
    const uint16_t bits = DriveHeartbeat(business, blackboard, true, 11, 0,
                                         /*system_state=*/2, /*satellite_status=*/4,
                                         /*sats1=*/3, /*sats2=*/3);
    EXPECT_EQ(bits, 4u);
}

TEST(RtkBusinessTest, ReportsY2302WhenNotFixedSolution)
{
    Blackboard blackboard;
    RtkBusiness business(blackboard, DefaultConfig());
    ASSERT_TRUE(business.Start(0));

    // 每拍推完整周期但非固定解（卫星状态=1），搜星正常：Status 2（无效），11拍后 → Y2302(bit1=2)
    const uint16_t bits = DriveHeartbeat(business, blackboard, true, 11, 0,
                                         /*system_state=*/2, /*satellite_status=*/1,
                                         /*sats1=*/10, /*sats2=*/10);
    EXPECT_EQ(bits, 2u);
}

TEST(RtkBusinessTest, ReportsY2304WhenFrameLost)
{
    Blackboard blackboard;
    RtkBusiness business(blackboard, DefaultConfig());
    ASSERT_TRUE(business.Start(0));

    // 每拍推不完整周期（缺814）：下一帧头评估 → Status 3（丢帧）
    // 第1拍Status仍为初始的1(无数据)，第2拍起为3；12拍后loss_count=11>10 → Y2304(bit3=8)
    for (int i = 1; i <= 12; ++i)
    {
        const int64_t now_us = static_cast<int64_t>(i) * 100000;
        blackboard.PushCanFrame(MakeFrame(800, {0, 0, 0, 0, 0, 0, 0, 0}, now_us));
        blackboard.PushCanFrame(Make803(2, 4, 10, 10, now_us));
        blackboard.PushCanFrame(MakeFrame(805, {0, 0, 0xC3, 0x50, 0, 0, 0, 0}, now_us));
        blackboard.PushCanFrame(Make810(10000, now_us));
        blackboard.PushCanFrame(MakeFrame(811, {0, 0, 0, 0, 0, 0, 0, 0}, now_us));
        blackboard.PushCanFrame(MakeInt64Frame(813, 11638000000LL, now_us));
        business.ProcessPendingFrames();
        business.CheckWatchdog(now_us);
        business.UpdateHeartbeat(now_us);
    }

    const auto hb = blackboard.GetHeartbeat();
    ASSERT_TRUE(hb.has_value());
    EXPECT_EQ(hb->status_bits, 8u);
}

TEST(RtkBusinessTest, NoFaultWhenFixedSolution)
{
    Blackboard blackboard;
    RtkBusiness business(blackboard, DefaultConfig());
    ASSERT_TRUE(business.Start(0));

    // 每拍推完整固定解周期：status_bits 恒为0
    const uint16_t bits = DriveHeartbeat(business, blackboard, true, 11, 0);
    EXPECT_EQ(bits, 0u);
}

// ==================== topic输入模式（订阅RtkUdpRaw） ====================

RtkCanConfig TopicConfig()
{
    RtkCanConfig config = DefaultConfig();
    config.input_source = "topic";
    return config;
}

TEST(RtkBusinessTest, TopicModeNoMsgReportsY2301)
{
    Blackboard blackboard;
    RtkBusiness business(blackboard, TopicConfig());
    ASSERT_TRUE(business.Start(0));

    // 完全收不到RtkUdpRaw msg：Status 1（无数据），25拍后 → Y2301(bit0=1)
    for (int i = 1; i <= 25; ++i)
    {
        const int64_t now_us = static_cast<int64_t>(i) * 100000;
        business.CheckWatchdog(now_us);
        business.UpdateHeartbeat(now_us);
    }
    const auto hb = blackboard.GetHeartbeat();
    ASSERT_TRUE(hb.has_value());
    EXPECT_EQ(hb->status_bits, 1u);
}

TEST(RtkBusinessTest, TopicModeForwarderCounterFrozenNoFault)
{
    Blackboard blackboard;
    RtkBusiness business(blackboard, TopicConfig());
    ASSERT_TRUE(business.Start(0));

    // 每拍都有msg到达（完整固定解周期），但转发心跳计数恒为5（冻结）
    // topic模式丢帧/丢包检测由UDP转发节点负责：本节点不再据转发计数冻结判丢帧 → 无故障
    for (int i = 1; i <= 25; ++i)
    {
        const int64_t now_us = static_cast<int64_t>(i) * 100000;
        PushFullCycle(blackboard, now_us);
        business.ProcessPendingFrames();
        ForwarderSignal fwd;
        fwd.timestamp_us = now_us;
        fwd.heartbeat_status = (5u << 16) | 0u; // 转发心跳计数恒为5，冻结不变
        fwd.msg_seq = static_cast<uint64_t>(i);
        blackboard.SetForwarder(fwd);
        business.CheckWatchdog(now_us);
        business.UpdateHeartbeat(now_us);
    }
    const auto hb = blackboard.GetHeartbeat();
    ASSERT_TRUE(hb.has_value());
    EXPECT_EQ(hb->status_bits, 0u);
}

TEST(RtkBusinessTest, TopicModeForwarderCounterAliveNoFault)
{
    Blackboard blackboard;
    RtkBusiness business(blackboard, TopicConfig());
    ASSERT_TRUE(business.Start(0));

    // 每拍msg到达且转发心跳计数持续累计 → 无故障
    for (int i = 1; i <= 25; ++i)
    {
        const int64_t now_us = static_cast<int64_t>(i) * 100000;
        PushFullCycle(blackboard, now_us);
        business.ProcessPendingFrames();
        ForwarderSignal fwd;
        fwd.timestamp_us = now_us;
        fwd.heartbeat_status = (static_cast<uint32_t>(i & 0xFF) << 16) | 0u; // 计数持续累计
        fwd.msg_seq = static_cast<uint64_t>(i);
        blackboard.SetForwarder(fwd);
        business.CheckWatchdog(now_us);
        business.UpdateHeartbeat(now_us);
    }
    const auto hb = blackboard.GetHeartbeat();
    ASSERT_TRUE(hb.has_value());
    EXPECT_EQ(hb->status_bits, 0u);
}

} // namespace
} // namespace hc_cgi610
