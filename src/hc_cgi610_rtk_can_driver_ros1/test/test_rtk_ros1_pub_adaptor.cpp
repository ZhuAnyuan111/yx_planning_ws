#include "hc_cgi610_rtk_can_driver_ros1/rtk_ros1_pub_adaptor.hpp"

#include <gtest/gtest.h>

namespace hc_cgi610 {
namespace {

TEST(RtkRos1PubAdaptorTest, ConvertsRtkDataToMessage)
{
    RtkDataSignal sig;
    sig.valid = true;
    sig.heading = 100.0f;
    sig.pitch = 1.5f;
    sig.roll = -2.5f;
    sig.lon = 116.38;
    sig.lat = 39.9;
    sig.alt = 50.0;
    sig.ee = 447000.0;
    sig.nn = 4400000.0;
    sig.uu = 50.0;

    const auto msg = ToRtkMessage(sig, ros::Time(5, 0));

    EXPECT_EQ(msg.header.stamp.sec, 5u);
    EXPECT_EQ(msg.header.frame_id, "rtk_cgi610");
    EXPECT_DOUBLE_EQ(msg.heading, 100.0);
    EXPECT_DOUBLE_EQ(msg.pitch, 1.5);
    EXPECT_DOUBLE_EQ(msg.roll, -2.5);
    EXPECT_DOUBLE_EQ(msg.lon, 116.38);
    EXPECT_DOUBLE_EQ(msg.lat, 39.9);
    EXPECT_DOUBLE_EQ(msg.alt, 50.0);
    EXPECT_DOUBLE_EQ(msg.ee, 447000.0);
    EXPECT_DOUBLE_EQ(msg.nn, 4400000.0);
    EXPECT_DOUBLE_EQ(msg.uu, 50.0);
}

TEST(RtkRos1PubAdaptorTest, ConvertsRtkStatusToMessage)
{
    RtkStatusSignal sig;
    sig.system_state = 2;
    sig.satellite_status = 4;
    sig.gps_age = 1.0f;
    sig.gps_num_sats1 = 10;
    sig.gps_num_sats2 = 11;
    sig.heading_sigma = 0.02f;

    const auto msg = ToRtkStatusMessage(sig, ros::Time(5, 0));

    EXPECT_EQ(msg.header.frame_id, "rtk_status");
    EXPECT_DOUBLE_EQ(msg.system_state, 2.0);
    EXPECT_DOUBLE_EQ(msg.satellite_status, 4.0);
    EXPECT_DOUBLE_EQ(msg.gps_age, 1.0);
    EXPECT_DOUBLE_EQ(msg.GpsNumSats1, 10.0);  // ROS1 msg字段名为大写
    EXPECT_DOUBLE_EQ(msg.GpsNumSats2, 11.0);
    EXPECT_NEAR(msg.heading_sigma, 0.02, 1e-6);  // float转double有精度损失，用NEAR容差
}

TEST(RtkRos1PubAdaptorTest, ConvertsHeading2SwingToMessage)
{
    Heading2SwingSignal sig;
    sig.heading2swing = 80.0f;

    const auto msg = ToHeading2SwingMessage(sig);
    EXPECT_FLOAT_EQ(msg.data, 80.0f);
}

TEST(RtkRos1PubAdaptorTest, AssemblesHeartbeatWord)
{
    // heartbeat_word = (counter << 16) | status_bits
    RtkHeartbeatSignal sig;
    sig.counter = 0x12;
    sig.status_bits = 0x0008;

    const auto msg = ToHeartbeatMessage(sig);
    EXPECT_EQ(msg.data, 0x00120008u);
}

} // namespace
} // namespace hc_cgi610
