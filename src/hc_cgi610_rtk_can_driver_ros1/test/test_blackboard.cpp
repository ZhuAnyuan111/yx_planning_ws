#include "hc_cgi610_rtk_can_driver_ros1/blackboard.h"

#include <gtest/gtest.h>

namespace hc_cgi610 {
namespace {

TEST(BlackboardTest, DeliversCanFramesInFifoOrder)
{
    Blackboard blackboard;
    CanFrameSignal first;
    first.id = 803;
    CanFrameSignal second;
    second.id = 810;

    blackboard.PushCanFrame(first);
    blackboard.PushCanFrame(second);

    CanFrameSignal received;
    ASSERT_TRUE(blackboard.TryPopCanFrame(received));
    EXPECT_EQ(received.id, 803u);
    ASSERT_TRUE(blackboard.TryPopCanFrame(received));
    EXPECT_EQ(received.id, 810u);
    EXPECT_FALSE(blackboard.TryPopCanFrame(received));
}

TEST(BlackboardTest, StoresRtkDataSnapshot)
{
    Blackboard blackboard;
    RtkDataSignal data;
    data.timestamp_us = 123456;
    data.valid = true;
    data.heading = 100.0f;

    blackboard.SetRtkData(data);

    const auto stored = blackboard.GetRtkData();
    ASSERT_TRUE(stored.has_value());
    EXPECT_EQ(stored->timestamp_us, 123456);
    EXPECT_TRUE(stored->valid);
    EXPECT_FLOAT_EQ(stored->heading, 100.0f);
    EXPECT_FALSE(blackboard.GetRtkStatus().has_value());
}

TEST(BlackboardTest, StoresHeartbeatSnapshot)
{
    Blackboard blackboard;
    RtkHeartbeatSignal hb;
    hb.counter = 0xAB;
    hb.status_bits = 0x0004;

    blackboard.SetHeartbeat(hb);

    const auto stored = blackboard.GetHeartbeat();
    ASSERT_TRUE(stored.has_value());
    EXPECT_EQ(stored->counter, 0xAB);
    EXPECT_EQ(stored->status_bits, 0x0004u);
}

} // namespace
} // namespace hc_cgi610
