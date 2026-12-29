#include "hc_cgi610_rtk_can_driver_ros1/rtk_socketcan_adaptor.hpp"

#include <gtest/gtest.h>
#include <linux/can.h>
#include <net/if.h>

namespace hc_cgi610 {
namespace {

TEST(SocketCanAdaptorTest, RejectsOverlongInterfaceName)
{
    Blackboard blackboard;
    RtkSocketCanAdaptor adaptor(blackboard, std::string(IFNAMSIZ, 'x'));

    EXPECT_FALSE(adaptor.Start());
}

TEST(SocketCanAdaptorTest, ConvertsValidStandardFrame)
{
    can_frame frame{};
    frame.can_id = 803;
    frame.can_dlc = 8;
    frame.data[0] = 2;
    frame.data[2] = 4;
    CanFrameSignal signal;

    ASSERT_TRUE(ToCanFrameSignal(frame, 123456, signal));
    EXPECT_EQ(signal.id, 803u);
    EXPECT_EQ(signal.timestamp_us, 123456);
    EXPECT_EQ(signal.length, 8);
    EXPECT_EQ(signal.data[0], 2);
    EXPECT_EQ(signal.data[2], 4);
}

TEST(SocketCanAdaptorTest, RejectsExtendedFrame)
{
    // 手柄等扩展帧信号必须过滤（RTK只解析标准帧）
    can_frame frame{};
    frame.can_id = 0x19000100u | CAN_EFF_FLAG;
    frame.can_dlc = 8;
    CanFrameSignal signal;

    EXPECT_FALSE(ToCanFrameSignal(frame, 123456, signal));
}

TEST(SocketCanAdaptorTest, RejectsRemoteFrame)
{
    can_frame frame{};
    frame.can_id = 803 | CAN_RTR_FLAG;
    frame.can_dlc = 8;
    CanFrameSignal signal;

    EXPECT_FALSE(ToCanFrameSignal(frame, 123456, signal));
}

TEST(SocketCanAdaptorTest, RejectsNon8ByteFrame)
{
    // RTK协议帧均为8字节标准帧
    can_frame frame{};
    frame.can_id = 803;
    frame.can_dlc = 7;
    CanFrameSignal signal;

    EXPECT_FALSE(ToCanFrameSignal(frame, 123456, signal));
}

} // namespace
} // namespace hc_cgi610
