// ============================================================================
// main.cpp —— hc_cgi610_rtk_can_driver_ros1 节点主入口（ROS1版，独立部署）
// 架构（黑板Blackboard + 适配层Adaptor）：
//   blackboard.h              ：域信号结构体 + RtkCanConfig + 线程安全黑板，零中间件依赖
//   rtk_socketcan_adaptor.*   ：SocketCAN输入适配层，poll(2ms)+排空read → Push黑板FIFO队列
//   rtk_business.*            ：业务层（解析/故障诊断/心跳故障码/日志），不调用任何ROS API
//   rtk_ros1_pub_adaptor.*    ：ROS1输出适配层，只做 黑板->ROS1消息 转换与发布，无业务逻辑
//   rtk_ros1_sub_adaptor.*    ：ROS1 topic输入适配层，订阅RtkUdpRaw → 还原CAN帧 → Push黑板FIFO
// 本文件做组装：ros::init、读取参数、实例注入黑板、启动各层、跑业务循环线程。
// 线程模型：main线程 ros::spin 跑adaptor定时器/订阅回调；独立业务线程跑 采集/解析/诊断 循环。
// 话题：/rtk_can_msg、/rtk_status_topic、/heading2swing_topic、/rtkSafety_topic（与原rtk_talker一致）
// ============================================================================

#include "hc_cgi610_rtk_can_driver_ros1/blackboard.h"
#include "hc_cgi610_rtk_can_driver_ros1/rtk_business.hpp"
#include "hc_cgi610_rtk_can_driver_ros1/rtk_socketcan_adaptor.hpp"
#include "hc_cgi610_rtk_can_driver_ros1/rtk_ros1_pub_adaptor.hpp"
#include "hc_cgi610_rtk_can_driver_ros1/rtk_ros1_sub_adaptor.hpp"

#include <ros/ros.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <string>
#include <thread>

// 简单定频器（业务循环节拍，替代ros::Rate）
// 业务循环每次迭代排空全部缓存CAN帧，loop_rate_hz 建议 ≥ 2×can_frame_hz
struct SimpleRate {
    explicit SimpleRate(double hz)
        : period_(std::chrono::duration_cast<std::chrono::steady_clock::duration>(
              std::chrono::duration<double>(1.0 / hz))),
          next_(std::chrono::steady_clock::now() + period_) {}
    void Sleep()
    {
        std::this_thread::sleep_until(next_);
        auto now = std::chrono::steady_clock::now();
        next_ += period_;
        if (now > next_ + period_)
            next_ = now + period_; // 滞后过多则重置，避免追帧
    }
    std::chrono::steady_clock::duration period_;
    std::chrono::steady_clock::time_point next_;
};

int main(int argc, char **argv)
{
    setvbuf(stdout, NULL, _IOLBF, 0); // stdout行缓冲，保证printf实时输出

    ros::init(argc, argv, "rtk_can_driver_node");
    ros::NodeHandle nh("~");

    // ================= 读取参数到业务配置（与原 rtk_talker 完全同名同语义） =================
    hc_cgi610::RtkCanConfig cfg;
    nh.param("bool_debug_print", cfg.bool_debug_print, false);
    nh.param("bool_hearebeat_debug", cfg.bool_hearebeat_debug, false);
    nh.param("bool_rtk_status_pub", cfg.bool_rtk_status_pub, false);
    nh.param("can_name", cfg.can_name, std::string("can1"));
    nh.param("rtk_can_msg_topic_name", cfg.rtk_can_msg_topic_name, std::string("/rtk_can_msg"));
    nh.param("can_id_vec_str", cfg.can_id_vec_str, std::string(""));
    nh.param("all_data_num", cfg.all_data_num, 14);
    nh.param("no_data_max_num", cfg.no_data_max_num, 10);
    nh.param("less_GpsNumSats_max_num", cfg.less_GpsNumSats_max_num, 10);
    nh.param("invalid_data_max_num", cfg.invalid_data_max_num, 10);
    nh.param("loss_data_max_num", cfg.loss_data_max_num, 10);
    nh.param("GpsNumSats_min_num", cfg.gps_num_sats_min_num, 6);
    nh.param("rtk_log_base_dir", cfg.rtk_log_base_dir, std::string("/media/nvidia/G500/log/RTK"));
    nh.param("rtk_log_keep_days", cfg.rtk_log_keep_days, 7);
    nh.param("rtk_log_hz", cfg.rtk_log_hz, 1);
    nh.param("rtk_log_min_free_mb", cfg.rtk_log_min_free_mb, 100);
    nh.param("bool_rtk_log_enable", cfg.bool_rtk_log_enable, true);
    nh.param("is_using_cgcs2000", cfg.is_using_cgcs2000, false);
    nh.param("param_file_path", cfg.param_file_path, std::string(""));
    nh.param("rtk_can_msg_pub_hz", cfg.rtk_can_msg_pub_hz, 10.0);
    nh.param("loop_rate_hz", cfg.loop_rate_hz, 500);
    nh.param("can_frame_hz", cfg.can_frame_hz, 10);
    nh.param("input_source", cfg.input_source, std::string("socketcan"));
    nh.param("rtk_udp_raw_topic_name", cfg.rtk_udp_raw_topic_name, std::string("/rtk_udp_raw"));

    if (cfg.all_data_num <= 0)
        cfg.all_data_num = 14;
    if (cfg.rtk_can_msg_pub_hz <= 0){
        ROS_WARN("Invalid rtk_can_msg_pub_hz=%.2f, fallback to 10Hz.", cfg.rtk_can_msg_pub_hz);
        cfg.rtk_can_msg_pub_hz = 10.0;
    }
    if (cfg.loop_rate_hz <= 0){
        ROS_WARN("Invalid loop_rate_hz=%d, fallback to 500.", cfg.loop_rate_hz);
        cfg.loop_rate_hz = 500;
    }

    // ================= 实例注入黑板 =================
    hc_cgi610::Blackboard blackboard;

    // ================= 业务层初始化（致命配置错误则退出） =================
    hc_cgi610::RtkBusiness business(blackboard, cfg);
    if (!business.Start(hc_cgi610::NowUs())){
        ROS_FATAL("RTK CAN ID config error, node exit.");
        ros::shutdown();
        return -1;
    }

    // ================= 业务循环节拍自检 =================
    // 每次迭代排空全部缓存CAN帧（poll+排空read），吞吐不再受单帧/迭代限制；
    // loop_rate_hz 仅决定服务节拍（看门狗/心跳/日志），建议 ≥ 2 × can_frame_hz 即可。
    {
        const int recommend_loop_rate = 2 * cfg.can_frame_hz;
        if (cfg.loop_rate_hz < recommend_loop_rate){
            ROS_WARN("loop_rate_hz=%d may be TOO LOW: each CAN ID runs @ %dHz, recommend >= %d Hz. Please raise loop_rate_hz in launch.",
                     cfg.loop_rate_hz, cfg.can_frame_hz, recommend_loop_rate);
        }
        else{
            ROS_INFO("loop_rate_hz=%d is sufficient: %d parsed CAN IDs @ %dHz each (drain-mode, recommended >= %d Hz).",
                     cfg.loop_rate_hz, business.GetDataNum(), cfg.can_frame_hz, recommend_loop_rate);
        }
    }

    // ================= ROS1输出适配层 =================
    hc_cgi610::RtkRos1PubAdaptor pub_adaptor(nh, blackboard, cfg.rtk_can_msg_pub_hz,
                                             cfg.bool_rtk_status_pub, cfg.rtk_can_msg_topic_name);
    pub_adaptor.Start();

    // ================= 输入适配层（按 input_source 二选一挂载） =================
    // socketcan：RTK直连SOC CAN口；topic：订阅UDP转发话题RtkUdpRaw
    // topic模式下：订阅不到msg → Y2301无数据；msg心跳计数冻结 → Y2304丢帧
    hc_cgi610::RtkSocketCanAdaptor can_adaptor(blackboard, cfg.can_name);
    hc_cgi610::RtkRos1SubAdaptor sub_adaptor(nh, blackboard, cfg.rtk_udp_raw_topic_name);
    if (cfg.input_source == "topic")
    {
        sub_adaptor.Start();
        ROS_INFO("input_source=topic, subscribe %s", cfg.rtk_udp_raw_topic_name.c_str());
    }
    else
    {
        // SocketCAN初始化失败不退出：心跳会上报Y2301无数据故障
        if (!can_adaptor.Start()){
            ROS_WARN("SocketCAN init failed on %s. Node keeps running; heartbeat will report Y2301 (no data).",
                     cfg.can_name.c_str());
        }
    }

    // ================= 业务循环线程（采集/解析/诊断/心跳/日志） =================
    std::atomic<bool> running{true};
    std::thread business_thread([&]{
        SimpleRate rate(cfg.loop_rate_hz);
        while (running.load() && ros::ok())
        {
            const int64_t now_us = hc_cgi610::NowUs();
            can_adaptor.PollOnce(now_us);            // 1. SocketCAN采集 → 黑板FIFO（topic模式下socket_=-1空转）
            business.ProcessPendingFrames();         // 2. FIFO取帧 → 解析/周期评估 → 写黑板
            business.CheckWatchdog(now_us);          // 3. 丢帧看门狗 + 无数据状态（topic模式：msg超时/心跳冻结）
            if (business.UpdateHeartbeat(now_us))    // 4. 心跳故障码10Hz节拍
                pub_adaptor.PublishHeartbeat();      //    到点触发adaptor发布/rtkSafety_topic
            business.WriteLogTick(now_us);           // 5. 日志（内部限速）
            rate.Sleep();
        }
    });

    // main线程跑ROS1回调（adaptor定时器/订阅回调）
    ros::spin();

    // ================= 退出清理 =================
    running.store(false);
    if (business_thread.joinable())
        business_thread.join();
    pub_adaptor.Stop();
    sub_adaptor.Stop();
    can_adaptor.Stop();
    business.Stop();
    ros::shutdown();
    return 0;
}
