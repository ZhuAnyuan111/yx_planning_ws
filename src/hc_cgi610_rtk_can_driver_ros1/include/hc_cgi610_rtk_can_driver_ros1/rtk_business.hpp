#pragma once

// ============================================================================
// rtk_business.hpp —— RTK业务层
// 职责（对齐模板）：只读写黑板，不直接调用任何中间件API（无ROS依赖）
//   a. 从黑板FIFO取出CAN帧并解析（800/803/805/810/811/813/814等）；
//   b. 周期完整性检查（丢帧）、数据质量检查（固定解/无效解/搜星数）；
//   c. 故障诊断与心跳故障码计算（10Hz节拍，去抖计数）；
//   d. 解析结果写回黑板（定位数据/状态监控/回转角/心跳信号）；
//   e. 日志保存（文件IO，非中间件）。
// 时间戳全部通过入参注入（now_us），单元测试可注入假时间。
// ============================================================================

#include "hc_cgi610_rtk_can_driver_ros1/blackboard.h"

#include <cstdint>
#include <fstream>
#include <set>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace hc_cgi610 {

class RtkBusiness {
public:
    RtkBusiness(Blackboard& blackboard, const RtkCanConfig& config);
    ~RtkBusiness();

    // 初始化：解析CAN ID配置/高斯椭球参数/航向安装误差角/日志
    // 致命配置错误（无有效CAN ID 或 缺少帧头800）返回false
    // now_us：启动时间戳，用于无数据/丢帧看门狗的初始基准
    bool Start(int64_t now_us);
    void Stop();

    // 从黑板FIFO取出并处理所有待处理CAN帧（帧头同步/解析/周期完整性评估）
    void ProcessPendingFrames();

    // 丢帧看门狗 + 无数据状态监控（每个业务循环迭代调用）
    // socketcan模式：帧头800超时/无帧超时判断
    // topic模式：订阅不到RtkUdpRaw>1s → Y2301无数据；丢帧/丢包检测由UDP转发节点负责，本节点不做
    void CheckWatchdog(int64_t now_us);

    // 心跳故障码计算：10Hz节拍，到点计算写黑板并返回true（main据此触发adaptor发布心跳）
    bool UpdateHeartbeat(int64_t now_us);

    // 日志写入（内部按 rtk_log_hz 限速）
    void WriteLogTick(int64_t now_us);

    // 解析的非0 CAN ID个数（main用于loop_rate_hz自检评估）
    int GetDataNum() const { return data_num_; }

private:
    // ---- 高斯投影 ----
    void SetEllipsoidParams(bool use_cgcs2000);
    double Meridian(double lat_rad) const;
    void Wgs84ToXY(double lat, double lon, double alt, double &XX, double &YY, double &ZZ) const;

    // ---- 日志（文件IO，非中间件） ----
    bool CreateDirRecursive(const std::string &path);
    bool RemoveDirRecursive(const std::string &path);
    std::string GetCurrentDateStr();
    std::string GetCurrentTimestampStr();
    std::string GetLogTimeStr();
    void CleanupOldLogs(const std::string &module_dir, int keep_days);
    void InitRtkLog();

    // ---- RTK解析与诊断 ----
    uint8_t CheckDataQuality();
    // 航向归一化到[0,360)：RTK航向定义0~360度、顺时针为正，
    // heading1_(0~360)叠加安装误差角delta_RTK_heading_后可能越界（如delta=-7时小航向角输出负值）
    static double NormalizeHeading360(double heading_deg);
    void ParsingFunctions(const CanFrameSignal &frame, int case_num);
    void EvaluatePreviousCycleStatus();
    void UpdateSafetyStatus(int64_t now_us);
    bool ParseCanIdConfig(const std::string &id_str, int all_data_num);
    double LoadDeltaRtkHeadingFromYaml(const std::string &yaml_path, double default_val);

    Blackboard& blackboard_;
    RtkCanConfig config_;

    // ---- 心跳/故障状态 ----
    uint8_t rtk_status_{1};      // 0正常 1无数据 2无效 3丢帧 4搜星少
    uint16_t fused_status_{0};   // 最新故障码（用于日志）
    int heartbeat_counter_{0};
    int no_data_count_{0};
    int invalid_data_count_{0};
    int loss_data_count_{0};
    int less_GpsNumSats_count_{0};
    int64_t last_heartbeat_time_us_{0};
    int64_t last_any_rtk_time_us_{0};   // 监控“CAN口无RTK帧数据”(Status 1)
    int64_t last_header_time_us_{0};    // 监控“帧头超时”(Status 3)
    bool is_first_header_{true};

    // ---- 丢帧监控：基于周期的集合 ----
    std::set<uint32_t> current_cycle_ids_;
    std::set<uint32_t> expected_ids_;   // 从launch解析出的需要解析的ID集合

    // ---- CAN ID配置 ----
    int data_num_{0};
    std::vector<uint32_t> full_can_id_vec_;
    std::vector<uint32_t> can_id_vec_;
    std::pair<std::vector<int>, std::vector<uint32_t>> can_id_vec_pair_;
    std::unordered_map<uint32_t, int> rtk_can_id_map_; // 映射: CAN ID -> Case Num
    std::unordered_map<uint32_t, int> id_to_case_map_; // 别名，保持兼容

    // ---- RTK解析数据缓存 ----
    uint16_t weektime_{0};
    uint32_t GPStime_{0};
    double weektime1_{0.0}, GPStime1_{0.0}, unix_timestamp_{0.0};
    int32_t ang_raw_x_{0}, ang_raw_y_{0}, ang_raw_z_{0};
    float ang_raw_x1_{0.f}, ang_raw_y1_{0.f}, ang_raw_z1_{0.f};
    int32_t acc_raw_x_{0}, acc_raw_y_{0}, acc_raw_z_{0};
    float acc_raw_x1_{0.f}, acc_raw_y1_{0.f}, acc_raw_z1_{0.f};
    uint8_t system_state_{0}, satellite_status_u8_{0};
    uint16_t GpsAge_{0};
    int system_state_int_{0}, satellite_status_int_{0};
    float GpsAge_f_{0.f};
    uint8_t GpsNumSats1_{0}, GpsNumSats2_{0};
    int GpsNumSats1_int_{0}, GpsNumSats2_int_{0};
    int32_t alt_{0};
    double alt1_{0.0};
    uint32_t PosESigma_{0}, PosNSigma_{0}, PosUSigma_{0};
    float PosESigma1_{0.f}, PosNSigma1_{0.f}, PosUSigma1_{0.f};
    int16_t ve_{0}, vn_{0}, vu_{0}, vv_{0};
    float ve1_{0.f}, vn1_{0.f}, vu1_{0.f}, vv1_{0.f};
    uint16_t ve_sigma_{0}, vn_sigma_{0}, vu_sigma_{0}, vv_sigma_{0};
    float ve_sigma1_{0.f}, vn_sigma1_{0.f}, vu_sigma1_{0.f}, vv_sigma1_{0.f};
    int32_t acc_x_{0}, acc_y_{0}, acc_z_{0};
    float acc_x_g_{0.f}, acc_y_g_{0.f}, acc_z_g_{0.f};
    uint16_t heading_{0};
    int16_t pitch_{0}, roll_{0};
    float heading1_{0.f}, pitch1_{0.f}, roll1_{0.f};
    uint32_t heading_sigma_{0}, pitch_sigma_{0}, roll_sigma_{0};
    float heading_sigma1_{0.f}, pitch_sigma1_{0.f}, roll_sigma1_{0.f};
    int32_t ang_x_{0}, ang_y_{0}, ang_z_{0};
    float ang_x1_{0.f}, ang_y1_{0.f}, ang_z1_{0.f};
    int64_t lon_{0}, lat_{0};
    double lon_d_{0.0}, lat_d_{0.0}, ee_{0.0}, nn_{0.0}, uu_{0.0};

    // ---- 黑板信号更新序号 ----
    uint64_t rtk_data_seq_{0};
    uint64_t rtk_status_seq_{0};
    uint64_t h2s_seq_{0};

    // ---- 高斯投影椭球参数（Start时按 is_using_cgcs2000 初始化） ----
    double Eth_R0_{6378137.0};           //长半轴  a
    double Eth_f_{1 / 298.257222101};    //扁率  f
    double Eth_e12_{0.00669438002290};   //第一偏心平方
    double Eth_e22_{0.006739496775476};  //第二偏心平方
    double S0_{0.0};
    double e2_{0.0}, e4_{0.0}, e6_{0.0}, e8_{0.0}, e10_{0.0}, e12_{0.0};
    double A1_{0.0}, B1_{0.0}, C1_{0.0}, D1_{0.0}, E1_{0.0};

    // ---- 日志 ----
    std::ofstream rtk_log_file_;
    std::string rtk_module_name_{"RTK"};
    bool rtk_log_low_space_{false};
    int64_t rtk_log_last_write_time_us_{0};
    int64_t last_space_check_time_us_{0};

    // ---- 航向安装误差角 ----
    double delta_RTK_heading_{0.0};
};

} // namespace hc_cgi610
