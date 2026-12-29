#include "hc_cgi610_rtk_can_driver_ros1/rtk_ros1_sub_adaptor.hpp"

#include <gtest/gtest.h>

namespace hc_cgi610 {
namespace {

// 用厂家协议xlsx"举例"区数据验证 uint64小端（线上d[0]在LSB) -> 字节还原
// 常量 = xlsx线上字节按 d[7]<<56|...|d[0] 打包（与实际转发数据格式一致，已经2026-12-04实车bag验证）
TEST(RtkRos1SubAdaptorTest, UnpacksExampleMsgToFrames)
{
    interfaces::RtkUdpRaw msg;
    msg.heartbeat_status = 0x00050002u;
    msg.can_id_800 = 0x0000C4E6FE1E7709ULL;
    msg.can_id_803 = 0x2525000020011C02ULL;
    msg.can_id_805 = 0xFA2A2D0081AE2C00ULL;
    msg.can_id_810 = 0x00001CB06001AB8AULL;
    msg.can_id_811 = 0x6017006E01409B00ULL;
    msg.can_id_813 = 0x3909B03002000000ULL;
    msg.can_id_814 = 0x5B1A29AE00000000ULL;

    const auto frames = UnpackRtkUdpRaw(msg, 123456);

    // 帧序固定：800/803/805/810/811/813/814（800帧头在前，业务周期同步依赖）
    const uint32_t expect_ids[7] = {800, 803, 805, 810, 811, 813, 814};
    for (size_t i = 0; i < 7; ++i)
    {
        EXPECT_EQ(frames[i].id, expect_ids[i]);
        EXPECT_EQ(frames[i].length, 8);
        EXPECT_EQ(frames[i].timestamp_us, 123456);
    }

    // 803 举例：02 1C 01 20 00 00 25 25
    EXPECT_EQ(frames[1].data[0], 0x02);  // system_state=2 组合导航
    EXPECT_EQ(frames[1].data[1], 0x1C);  // 主天线使用卫星数=28
    EXPECT_EQ(frames[1].data[2], 0x01);  // satellite_status=1 单点定位定向
    EXPECT_EQ(frames[1].data[3], 0x20);  // 辅天线使用卫星数=32
    EXPECT_EQ(frames[1].data[6], 0x25);  // 主天线搜星数=37
    EXPECT_EQ(frames[1].data[7], 0x25);  // 副天线搜星数=37

    // 810 举例：8A AB 01 60 B0 1C 00 00
    EXPECT_EQ(frames[3].data[0], 0x8A);
    EXPECT_EQ(frames[3].data[1], 0xAB);
    EXPECT_EQ(frames[3].data[5], 0x1C);

    // 813 小端还原：首字节0x00，末字节0x39（uint64数值按小端解释=原始int64=9406777657）
    EXPECT_EQ(frames[5].data[0], 0x00);
    EXPECT_EQ(frames[5].data[7], 0x39);
    // 814 末字节0x5B
    EXPECT_EQ(frames[6].data[7], 0x5B);
}

// ============================================================================
// 【备用】大端打包约定测试（当前注释停用，默认打包约定为小端）
// 启用场景：上游UDP转发程序改为大端打包（uint64 = d[0]<<56 | d[1]<<48 | ... | d[7]，
//           即线上byte0放在uint64最高字节）时启用本测试
// 切换方法（两处必须同步切换，否则测试会拦住不一致）：
//   1. rtk_ros1_sub_adaptor.cpp 的 UnpackRtkUdpRaw()：注释掉小端解包行，
//      启用 (8 * (7 - b)) 大端解包行；
//   2. 本文件：启用下方 UnpacksExampleMsgToFramesBigEndian 测试（去掉块注释），
//      同时把上方 UnpacksExampleMsgToFrames 小端测试注释掉。
// 常量 = xlsx"举例"区同一组线上字节按大端打包（与上方小端测试数据一一对应，
//        解包期望字节完全相同——两种打包约定还原出的都必须是线上原始字节流）
// ============================================================================
/*
TEST(RtkRos1SubAdaptorTest, UnpacksExampleMsgToFramesBigEndian)
{
    interfaces::RtkUdpRaw msg;
    msg.heartbeat_status = 0x00050002u;
    msg.can_id_800 = 0x09771EFEE6C40000ULL;  // 线上: 09 77 1E FE E6 C4 00 00
    msg.can_id_803 = 0x021C012000002525ULL;  // 线上: 02 1C 01 20 00 00 25 25
    msg.can_id_805 = 0x002CAE81002D2AFAULL;  // 线上: 00 2C AE 81 00 2D 2A FA
    msg.can_id_810 = 0x8AAB0160B01C0000ULL;  // 线上: 8A AB 01 60 B0 1C 00 00
    msg.can_id_811 = 0x009B40016E001760ULL;  // 线上: 00 9B 40 01 6E 00 17 60
    msg.can_id_813 = 0x0000000230B00939ULL;  // 线上: 00 00 00 02 30 B0 09 39
    msg.can_id_814 = 0x00000000AE291A5BULL;  // 线上: 00 00 00 00 AE 29 1A 5B

    const auto frames = UnpackRtkUdpRaw(msg, 123456);

    // 帧序固定：800/803/805/810/811/813/814（800帧头在前，业务周期同步依赖）
    const uint32_t expect_ids[7] = {800, 803, 805, 810, 811, 813, 814};
    for (size_t i = 0; i < 7; ++i)
    {
        EXPECT_EQ(frames[i].id, expect_ids[i]);
        EXPECT_EQ(frames[i].length, 8);
        EXPECT_EQ(frames[i].timestamp_us, 123456);
    }

    // 803 举例：02 1C 01 20 00 00 25 25
    EXPECT_EQ(frames[1].data[0], 0x02);  // system_state=2 组合导航
    EXPECT_EQ(frames[1].data[1], 0x1C);  // 主天线使用卫星数=28
    EXPECT_EQ(frames[1].data[2], 0x01);  // satellite_status=1 单点定位定向
    EXPECT_EQ(frames[1].data[3], 0x20);  // 辅天线使用卫星数=32
    EXPECT_EQ(frames[1].data[6], 0x25);  // 主天线搜星数=37
    EXPECT_EQ(frames[1].data[7], 0x25);  // 副天线搜星数=37

    // 810 举例：8A AB 01 60 B0 1C 00 00
    EXPECT_EQ(frames[3].data[0], 0x8A);
    EXPECT_EQ(frames[3].data[1], 0xAB);
    EXPECT_EQ(frames[3].data[5], 0x1C);

    // 813 大端还原：首字节0x00，末字节0x39
    EXPECT_EQ(frames[5].data[0], 0x00);
    EXPECT_EQ(frames[5].data[7], 0x39);
    // 814 末字节0x5B
    EXPECT_EQ(frames[6].data[7], 0x5B);
}
*/

} // namespace
} // namespace hc_cgi610
