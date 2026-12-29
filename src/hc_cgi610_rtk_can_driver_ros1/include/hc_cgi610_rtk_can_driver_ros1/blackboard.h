#pragma once

// ============================================================================
// blackboard.h —— 黑板（模块内信号上下文缓存中心）+ 域信号结构体 + 业务配置结构体
// 设计约束（对齐多中间件架构模板）：
//   1. 本头文件为公共头文件，所有 adaptor 和业务共用；
//   2. 禁止 include 任何中间件 SDK 头文件（ROS1/ROS2/FastDDS/SOMEIP 均不允许）；
//   3. 黑板为实例注入（非单例）：main 构造后经引用注入各层，单元测试可独立实例化；
//   4. 黑板内部互斥锁保护，读写线程安全；
//   5. 业务模块只读写黑板，不直接调用任何中间件 API。
// ============================================================================

#include <array>
#include <cstdint>
#include <deque>
#include <mutex>
#include <optional>
#include <string>
#include <chrono>

namespace hc_cgi610 {

// 业务侧时间工具（steady clock，不依赖ROS），供 main/adaptor 注入时间戳
inline int64_t NowUs()
{
    return std::chrono::duration_cast<std::chrono::microseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

// ================= 域信号结构体（业务域数据，和中间件无关） =================

// CAN原始帧信号（SocketCAN adaptor 采集后Push到黑板FIFO队列，业务取出处理）
struct CanFrameSignal {
    int64_t timestamp_us{0};
    uint32_t id{0};                  // 标准帧CAN ID（扩展帧已在adaptor过滤）
    std::array<uint8_t, 8> data{};
    uint8_t length{0};
};

// RTK定位数据信号（对应话题 /rtk_can_msg，interfaces::msg::RtkCgi610）
struct RtkDataSignal {
    int64_t timestamp_us{0};   // 数据更新时间戳（us，steady clock）
    uint64_t seq{0};           // 更新序号，每次更新自增（adaptor据此去重）
    bool valid{false};         // 是否已有数据（对应原 has_can_msg）
    double alt{0.0};           // 大地高
    float heading{0.0f};       // 航向角（已叠加安装误差角 delta_RTK_heading）
    float pitch{0.0f};
    float roll{0.0f};
    double lon{0.0};           // 经度
    double lat{0.0};           // 纬度
    double ee{0.0};            // 高斯投影东坐标
    double nn{0.0};            // 高斯投影北坐标
    double uu{0.0};            // 高程
};

// RTK状态监控信号（对应话题 /rtk_status_topic，interfaces::msg::RtkStatus）
struct RtkStatusSignal {
    int64_t timestamp_us{0};
    uint64_t seq{0};
    int system_state{0};
    int satellite_status{0};
    float gps_age{0.0f};
    int gps_num_sats1{0};      // 主天线搜星数
    int gps_num_sats2{0};      // 次天线搜星数
    float heading_sigma{0.0f}; // 航向标准差
};

// 回转角信号（对应话题 /heading2swing_topic，std_msgs::msg::Float32）
struct Heading2SwingSignal {
    int64_t timestamp_us{0};
    uint64_t seq{0};
    float heading2swing{0.0f};
};

// 心跳信号（对应话题 /rtkSafety_topic，std_msgs::msg::UInt32，10Hz）
// word组装（(counter<<16)|status_bits）由adaptor的ToHeartbeatMessage完成
// status_bits（低16位单值）：
//   bit0(1)=Y2301 CAN口无数据、bit1(2)=Y2302 无效（非搜星数过少导致的非固定解）、
//   bit2(4)=Y2303 搜星数过少、bit3(8)=Y2304 丢帧（周期不完整）
// 上报优先级（高→低）：无数据(bit0) > 搜星数过少(bit2) > 丢帧(bit3) > 无效数据(bit1)
struct RtkHeartbeatSignal {
    int64_t timestamp_us{0};
    uint8_t counter{0};
    uint16_t status_bits{0};
};

// UDP转发节点心跳信号（topic输入模式专用）：rtk_ros2_sub_adaptor 写，业务读
// heartbeat_status 高16位=转发节点心跳计数(0~255循环)——业务据此检测转发程序节拍是否冻结；
//                  低16位=转发节点自定义故障码（反映UDP转发/MCU链路状态，仅作参考，不并入本节点故障码）
struct ForwarderSignal {
    int64_t timestamp_us{0};   // msg到达时刻
    uint32_t heartbeat_status{0};
    uint64_t msg_seq{0};       // msg到达序号（每收到一帧msg自增）
};

// ================= 业务配置结构体（纯数据，由 main 从 ROS2 参数填充） =================
struct RtkCanConfig {
    bool bool_debug_print{false};
    bool bool_hearebeat_debug{false};
    bool bool_rtk_status_pub{false};
    std::string can_name{"can1"};
    std::string rtk_can_msg_topic_name{"/rtk_can_msg"};
    std::string can_id_vec_str{""};
    int all_data_num{14};              // RTK全部CAN ID个数
    int no_data_max_num{10};           // 无数据故障计数阈值（10Hz心跳，n次=n*0.1秒）
    int less_GpsNumSats_max_num{10};   // 搜星数过少故障计数阈值
    int invalid_data_max_num{10};      // 无效数据故障计数阈值
    int loss_data_max_num{10};         // 丢帧故障计数阈值
    int gps_num_sats_min_num{6};       // 主从天线搜星数下限
    bool bool_rtk_log_enable{true};    // 日志功能开关
    std::string rtk_log_base_dir{"/media/nvidia/G500/log/RTK"};
    int rtk_log_keep_days{7};
    int rtk_log_hz{1};                 // 日志写入频率（Hz）
    int rtk_log_min_free_mb{100};      // 磁盘空间不足阈值（MB）
    bool is_using_cgcs2000{false};     // true-CGCS2000椭球，false-WGS84椭球
    std::string param_file_path{""};   // 航向安装误差角yaml路径
    double rtk_can_msg_pub_hz{10.0};   // /rtk_can_msg发布频率（Hz）
    int loop_rate_hz{500};             // 业务循环节拍（Hz）：每次迭代排空全部缓存CAN帧，建议 ≥ 2×can_frame_hz
    int can_frame_hz{10};              // 每个RTK CAN ID报文频率（Hz），仅用于loop_rate_hz启动自检评估
    std::string input_source{"socketcan"}; // 输入源："socketcan"=RTK直连SOC CAN口；"topic"=订阅UDP转发话题RtkUdpRaw
    std::string rtk_udp_raw_topic_name{"/rtk_udp_raw"}; // topic输入模式下订阅的话题名
};

// ================= 黑板：模块内信号缓存中心（线程安全，实例注入） =================
class Blackboard {
public:
    Blackboard() = default;

    // ---- CAN原始帧FIFO队列：SocketCAN adaptor 写，业务 读 ----
    void PushCanFrame(const CanFrameSignal& frame)
    {
        std::lock_guard<std::mutex> lk(mutex_);
        can_frames_.push_back(frame);
    }
    bool TryPopCanFrame(CanFrameSignal& frame)
    {
        std::lock_guard<std::mutex> lk(mutex_);
        if (can_frames_.empty())
            return false;
        frame = can_frames_.front();
        can_frames_.pop_front();
        return true;
    }

    // ---- RTK定位数据：业务写，adaptor读 ----
    void SetRtkData(const RtkDataSignal& sig)
    {
        std::lock_guard<std::mutex> lk(mutex_);
        data_ = sig;
    }
    std::optional<RtkDataSignal> GetRtkData()
    {
        std::lock_guard<std::mutex> lk(mutex_);
        return data_;
    }

    // ---- RTK状态监控：业务写，adaptor读 ----
    void SetRtkStatus(const RtkStatusSignal& sig)
    {
        std::lock_guard<std::mutex> lk(mutex_);
        status_ = sig;
    }
    std::optional<RtkStatusSignal> GetRtkStatus()
    {
        std::lock_guard<std::mutex> lk(mutex_);
        return status_;
    }

    // ---- 回转角：业务写，adaptor读 ----
    void SetHeading2Swing(const Heading2SwingSignal& sig)
    {
        std::lock_guard<std::mutex> lk(mutex_);
        h2s_ = sig;
    }
    std::optional<Heading2SwingSignal> GetHeading2Swing()
    {
        std::lock_guard<std::mutex> lk(mutex_);
        return h2s_;
    }

    // ---- 心跳：业务写，adaptor读 ----
    void SetHeartbeat(const RtkHeartbeatSignal& sig)
    {
        std::lock_guard<std::mutex> lk(mutex_);
        hb_ = sig;
    }
    std::optional<RtkHeartbeatSignal> GetHeartbeat()
    {
        std::lock_guard<std::mutex> lk(mutex_);
        return hb_;
    }

    // ---- UDP转发节点心跳（topic输入模式）：rtk_ros2_sub_adaptor 写，业务 读 ----
    void SetForwarder(const ForwarderSignal& sig)
    {
        std::lock_guard<std::mutex> lk(mutex_);
        forwarder_ = sig;
    }
    std::optional<ForwarderSignal> GetForwarder()
    {
        std::lock_guard<std::mutex> lk(mutex_);
        return forwarder_;
    }

private:
    std::mutex mutex_;
    std::deque<CanFrameSignal> can_frames_;
    std::optional<RtkDataSignal> data_;
    std::optional<RtkStatusSignal> status_;
    std::optional<Heading2SwingSignal> h2s_;
    std::optional<RtkHeartbeatSignal> hb_;
    std::optional<ForwarderSignal> forwarder_;
};

} // namespace hc_cgi610
