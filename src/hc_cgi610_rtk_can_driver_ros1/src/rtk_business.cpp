/*
项目          修改人     修改日期      改动
光伏打桩       张敏       2024/11/20     RTK数据解析代码构建
光伏打桩       吴青琳     2025/03/24     添加经纬度转CGCS2000 XY平面坐标，并添加到rostopic里面进行发送：X——nn,Y——ee,Z——uu
光伏打桩       吴青琳     2025/05/15     添加GpsAge
光伏打桩       吴青琳     2025/09/08     timestamp 修改为rostime
无人挖机       张敏       2026/02/02     增加心跳检测
无人挖机       张敏       2026/03/24     CAN ID遵循三一智矿配置   跳过非解析的 CAN ID  launch中非0的CAN ID就是要解析的CAN ID
                                            RTK开启12个CAN ID，每个CAN ID 的数据频率都是10HZ，但本程序只解析指定的9个CAN ID数据
                                            CAN1线上除了RTK的12个CAN ID（标准帧，每个CAN ID都是10HZ），还有3个手柄CAN ID（扩展帧，每个CAN ID都是100HZ）
无人挖机       张敏       2026/04/20     心跳检测
                                            CAN ID需要开启811，评估航向标准差，相当于只关闭808，其他全开  用于进行功能安全检测
                                            RTK状态为0，代表正常，RTK定位数据为：固定解/有效解
                                            RTK状态为1，代表异常，CAN口1秒内无RTK帧（CAN口长时间无数据）  故障码：Y2301
                                            RTK状态为2，代表异常，RTK定位数据为：无效解，非固定解         故障码：Y2302
无人挖机       张敏       2026/04/25     代码重构
                                            增加RTK状态为3，代表异常，RTK丢帧，导致的无效数据             故障码：Y2303
无人挖机       张敏       2026/05/26     功能安全增加时间判断，以防频繁上报故障，影响接管率
                                            增加搜星数判断，主从天线搜星数至少为GpsNumSats_min_num个，否则认为无效数据
                                            将一些浮点型改为整型
无人挖机       张敏       2026/06/03     更改rtk msg，增加主搜星数、次卫星数、航向标准差
无人挖机       张敏       2026/06/10     更改rtk_msg，精简版，增加rtk_status.msg和/rtk_status_topic
                                            当launch中的 bool_rtk_status_pub 为true时，发布/rtk_status_topic
                                            用于查看监控rtk状态：系统状态、卫星状态、差分延时、主搜星数、次卫星数、航向标准差
无人挖机       张敏       2026/06/10     增加回转角的发布  /heading2swing_topic (std_msgs::Float32)
无人挖机       张敏       2026/06/29     订阅RTK串口解析心跳/rtkSafety_com_topic（std_msgs::UInt32>类型，10HZ发布频率），做心跳的融合
                                            当串口和can口都没有数据时，判断为无数据，故障码：Y2301
                                            当串口（非固定解）和can口（丢帧或非固定解）都不是固定解时，判断为无效数据，故障码：Y2302
无人挖机       张敏       2026/07/02     增加订阅串口的/rtk_com_msg（interfaces::rtk_cgi610类型，50HZ），用于补can口丢帧，融合后按固定10HZ发布/rtk_can_msg
无人挖机       张敏       2026/07/22     将RTK搜星数过少单独作为故障码
                                            当串口和can口都没有数据时，判断为无数据，故障码：Y2301
                                            当串口（非固定解）和can口（丢帧或非固定解）都不是固定解时，判断为无效数据（不包括搜星数太少的情况），故障码：Y2302
                                            当串口和can口主天线或从天线搜星数少于GpsNumSats_min_num个时，判断为无效数据（搜星数太少的情况），故障码：Y2303
                                            以后RTK都用组合导模式（系统状态与卫星状态为：2和4）
无人挖机       张敏       2026/08/13     增加一定时间收不到串口数据的故障码
                                        融合逻辑：位标志组合，各bit独立置位，可同时上报多个故障（下游按位与解析）
                                            fused_status = 0; 表示正常
                                            fused_status bit0 (值1):  Y2301 CAN和串口都无数据，需接管
                                            fused_status bit1 (值2):  Y2302 无效数据（非搜星数多少导致的无效解），不接管
                                            fused_status bit2 (值4):  Y2303 搜星数太少，需接管
                                            fused_status bit3 (值8):  Y2304 CAN口无数据，不接管
                                            fused_status bit4 (值16): Y2305 串口无数据，不接管
                                        接管判定：bit0或bit2置1时需接管（Y2301/Y2303）
无人挖机       张敏       2026/09/16     增加log日志保存与清空的功能
                                            每次启机即新建一个log文件，/media/nvidia/G500/log/模块名/模块_日期/时间戳.log
                                            每次启动自动检查 RTK模块内的日志，对于7天前的日志进行清理（可直接删除日期子文件夹）
                                            log文件中存一下时间戳、航向角heading1、融合的RTK状态fused_status、
                                            GpsNumSats1_、GpsNumSats2_、system_state_、satellite_status_
                                            launch中 bool_rtk_log_enable 为true时开启日志功能，false时关闭
无人挖机       张敏       2026/11/19     从param_file_path指定的yaml中引入航向安装误差角delta_RTK_heading，使得输出的航向角为动臂所在方向的航向，而非双天线原始航向
                                        日志中存的航向角为动臂所在方向的航向(heading1 + delta_RTK_heading)
                                        根据 launch 中 is_using_cgcs2000 选择高斯投影椭球参数：true用CGCS2000椭球，false用WGS84椭球
无人挖机       张敏       2026/11/30     剥离RTK串口相关内容：不再订阅串口心跳/rtkSafety_com_topic与串口数据/rtk_com_msg
                                            心跳故障码不再包含串口断联故障（移除原bit4/Y2305串口无数据）
                                            故障码编码（status_bits，低16位单值，心跳10Hz发布 /rtkSafety_topic）：
                                            bit0(1)=Y2301 CAN口无数据、bit1(2)=Y2302 无效（非搜星数过少导致的非固定解）、
                                            bit2(4)=Y2303 搜星数过少、bit3(8)=Y2304 丢帧（周期不完整）
                                            上报优先级（高→低）：无数据(bit0) > 搜星数过少(bit2) > 丢帧(bit3) > 无效数据(bit1)
无人挖机       张敏       2026/12/01     增加launch可配置的频率参数：
                                            rtk_can_msg_pub_hz：/rtk_can_msg发布频率(Hz)
                                            loop_rate_hz：主循环频率(Hz)
                                            can_frame_hz：每个RTK CAN ID的报文频率(Hz)，仅用于启动时自检评估loop_rate是否足够
                                            loop_rate_hz计算公式：loop_rate_hz ≥ 2 × (解析的非0 CAN ID个数) × can_frame_hz
无人挖机       张敏       2026/12/01     按【黑板Blackboard+适配层Adaptor】模板重构为ROS2节点rtk_can_talker
                                            进一步对齐imu_talker的分层实践：
                                            rtk_socketcan_adaptor：SocketCAN输入适配层，poll(2ms)+排空read→Push黑板FIFO队列，吞吐不再受单帧/迭代限制
                                            rtk_business：业务层（解析/故障诊断/心跳/日志），时间戳全部入参注入，可单元测试
                                            rtk_ros2_adaptor：ROS2输出适配层，只做 黑板->ROS2消息 转换与发布，心跳由业务节拍触发发布
                                            blackboard：namespace + 实例注入 + CAN帧FIFO队列
                                            新增test/单元测试（ament_add_gtest）：blackboard/business/socketcan_adaptor/ros2_adaptor
                                            loop_rate_hz语义更新：每次迭代排空全部缓存帧，建议 ≥ 2×can_frame_hz 即可（不再随CAN ID个数线性增长）
                                            话题/参数/故障码语义保持不变
无人挖机       张敏       2026/12/03     三包解耦重构（长期双维护）：
                                            功能包3 hc_cgi610_rtk_can_driver：core共享包（本包），纯C++零ROS依赖
                                            内容：blackboard / rtk_business / rtk_socketcan_adaptor /
                                                  rtk_driver_backend(钩子接口) / rtk_driver_runner(共享主流程) / main.cpp(3行)
                                            功能包1 hc_cgi610_rtk_can_driver_ros2：backend_ros2 + ros2_pub/sub_adaptor + launch.py
                                            功能包2 hc_cgi610_rtk_can_driver_ros1：backend_ros1 + ros1_pub/sub_adaptor + launch
                                            main.cpp整合进core（业务完全不感知中间件），namespace 统一为 hc_cgi610
                                            节点名统一为 rtk_can_driver_node；话题/参数/故障码语义保持不变
 无人挖机       OpenCode    2026/12/04     输出航向角归一化到[0,360)（RTK航向0~360、顺时针为正）：
                                            修复delta_RTK_heading=-7时，原始航向<7°导致/rtk_can_msg航向输出负值的问题
                                            /rtk_can_msg的heading与日志航向均归一化；回转角信号语义不变（180-heading，<=0时+360，数学上自洽）
 无人挖机       OpenCode    2026/12/06     UDP topic（订阅（/rtk_udp_raw_topic））模式下的3故障码版本
                                            topic模式不再做转发心跳冻结丢帧检测（删除Y2304在topic模式的产生路径）：
                                            丢帧/丢包检测职责划归UDP转发节点（其在线包侧才能真实检测UDP丢包，经heartbeat_status低16位上报），
                                            本节点topic模式只报3个故障：Y2301无数据 / Y2302无效解 / Y2303搜星数过少；
                                            socketcan模式保留原有CAN帧级丢帧检测（Y2304）不变
                                            
*/

// 订阅UDP topic（/rtk_udp_raw_topic）时只报3个故障：
// 故障码编码（status_bits，低16位单值，心跳10Hz发布 /rtkSafety_topic）：
//   bit0 置1（值1）：Y2301 CAN口无数据
//   bit1 置1（值2）：Y2302 无效数据（非搜星数过少导致的非固定解）
//   bit2 置1（值4）：Y2303 搜星数过少

// 800：时间
// 801：IMU角速度原始值
// 802：IMU加速度原始值
// 803：定位状态（系统状态，卫星状态，差分延时，主天线搜星数，次天线搜星数）
// 805：大地高
// 806：位置标准差
// 807：大地坐标系速度
// 808：大地坐标系速度标准差
// 809：车辆坐标系加速度
// 810：姿态角
// 811：姿态角标准差
// 812：车辆坐标系角速度
// 813：定位经度
// 814：定位纬度
// 需要解析的CAN ID：800\803\805\810\811\813\814

// 故障码编码（status_bits，低16位单值，心跳10Hz发布 /rtkSafety_topic）：
//   bit0 置1（值1）：Y2301 CAN口无数据
//   bit1 置1（值2）：Y2302 无效数据（非搜星数过少导致的非固定解）
//   bit2 置1（值4）：Y2303 搜星数过少
//   bit3 置1（值8）：Y2304 丢帧（周期不完整）
// 上报优先级（高→低）：无数据(bit0) > 搜星数过少(bit2) > 丢帧(bit3) > 无效数据(bit1)

#include "hc_cgi610_rtk_can_driver_ros1/rtk_business.hpp"

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <math.h>
#include <sstream>
#include <iomanip>
#include <algorithm>
#include <endian.h>
#include <dirent.h>
#include <sys/stat.h>
#include <sys/statvfs.h>
#include <unistd.h>

#include <yaml-cpp/yaml.h>

namespace hc_cgi610 {

#define PI_180 0.0174532925199433 //** PI / 180 **

RtkBusiness::RtkBusiness(Blackboard& blackboard, const RtkCanConfig& config)
    : blackboard_(blackboard), config_(config)
{
}

RtkBusiness::~RtkBusiness()
{
    Stop();
}

void RtkBusiness::Stop()
{
    if (rtk_log_file_.is_open())
        rtk_log_file_.close();
}

bool RtkBusiness::Start(int64_t now_us)
{
    // ================= 解析 CAN ID 配置（致命错误则返回false） =================
    if (!ParseCanIdConfig(config_.can_id_vec_str, config_.all_data_num))
        return false;

    // 从yaml读取航向安装误差角（yaml路径由launch中 param_file_path 配置）；
    // yaml文件不存在或键缺失时只报警一次并使用默认值0，节点不崩溃
    delta_RTK_heading_ = LoadDeltaRtkHeadingFromYaml(config_.param_file_path, 0.0);

    // 根据 launch 中 is_using_cgcs2000 选择高斯投影椭球参数：true-CGCS2000椭球，false-WGS84椭球
    SetEllipsoidParams(config_.is_using_cgcs2000);
    printf("[rtk_can_driver_node] Gauss projection ellipsoid: %s\n",
           config_.is_using_cgcs2000 ? "CGCS2000" : "WGS84");

    // ================= 初始化日志（开关开启时：清理过期日志 + 新建本次启机日志文件） =================
    if (config_.bool_rtk_log_enable)
        InitRtkLog();

    // 看门狗/心跳初始基准时间
    last_any_rtk_time_us_ = now_us;
    last_header_time_us_ = now_us;
    last_heartbeat_time_us_ = now_us;
    rtk_log_last_write_time_us_ = now_us;
    last_space_check_time_us_ = now_us;
    return true;
}

// ================= 设置高斯投影椭球参数 =================
void RtkBusiness::SetEllipsoidParams(bool use_cgcs2000)
{
    if (use_cgcs2000)
    {
        // CGCS2000 椭球参数
        Eth_R0_ = 6378137.0;
        Eth_f_ = 1 / 298.257222101;
        Eth_e12_ = 0.00669438002290;
        Eth_e22_ = 0.006739496775476;
    }
    else
    {
        // WGS84 椭球参数
        Eth_R0_ = 6378137.0;
        Eth_f_ = 1 / 298.257223563;
        Eth_e12_ = 0.006694379990141;
        Eth_e22_ = 0.00673949674227643;
    }
    // 根据所选椭球重新计算派生系数
    S0_ = Eth_R0_ * (1 - Eth_e12_);
    e2_ = Eth_e12_;
    e4_ = e2_ * e2_;
    e6_ = e4_ * e2_;
    e8_ = e6_ * e2_;
    e10_ = e8_ * e2_;
    e12_ = e10_ * e2_;
    A1_ = 1 + 3 * e2_ / 4 + 45 * e4_ / 64 + 175 * e6_ / 256 + 11025 * e8_ / 16384 + 43659 * e10_ / 65536;
    B1_ = 3 * e2_ / 8 + 15 * e4_ / 32 + 525 * e6_ / 1024 + 2205 * e8_ / 4096 + 72765 * e10_ / 131072;
    C1_ = 15 * e4_ / 256 + 105 * e6_ / 1024 + 2205 * e8_ / 16384 + 10395 * e10_ / 65536;
    D1_ = 35 * e6_ / 3072 + 105 * e8_ / 4096 + 10395 * e10_ / 262144;
    E1_ = 315 * e8_ / 131072 + 3465 * e10_ / 524288;
}

// ================= 计算子午线弧长 =================
double RtkBusiness::Meridian(double Lat) const
{
    double x0 = S0_ * (A1_ * Lat - B1_ * sin(2 * Lat) + C1_ * sin(4 * Lat) - D1_ * sin(6 * Lat) + E1_ * sin(8 * Lat));
    return x0;
}

// ================= WGS84转CGCS2000坐标 =================
void RtkBusiness::Wgs84ToXY(double lat, double lon, double alt, double &XX, double &YY, double &ZZ) const
{
    int MerLon = round(lon / 3) * 3;
    double Lat_rad = lat * PI_180;
    double Lon_rad = lon * PI_180 - MerLon * PI_180;
    double RN = Eth_R0_ / sqrt(1 - Eth_e12_ * sin(Lat_rad) * sin(Lat_rad));
    double Lon2 = Lon_rad * Lon_rad;
    double Lon4 = Lon2 * Lon2;
    double tnLat = tan(Lat_rad);
    double tn2Lat = tnLat * tnLat;
    double tn4Lat = tn2Lat * tn2Lat;
    double csLat = cos(Lat_rad);
    double cs2Lat = csLat * csLat;
    double cs4Lat = cs2Lat * cs2Lat;
    double Eta2 = Eth_e22_ * cs2Lat;
    double Eta4 = Eta2 * Eta2;
    double NTBLP = RN * tnLat * cs2Lat * Lon2;
    double COE1 = (5 - tn2Lat + 9 * Eta2 + 4 * Eta4) * cs2Lat * Lon2 / 24;
    double COE2 = (61 - 58 * tn2Lat + tn4Lat) * cs4Lat * Lon4 / 720;

    XX = Meridian(Lat_rad) + NTBLP * (0.5 + COE1 + COE2); // 北坐标

    double NBLP = RN * csLat * Lon_rad;
    double COE3 = (1 - tn2Lat + Eta2) * cs2Lat * Lon2 / 6;
    double COE4 = (5 - 18 * tn2Lat + tn4Lat + 14 * Eta2 - 58 * tn2Lat * Eta2) * cs4Lat * Lon4 / 120;

    YY = NBLP * (1 + COE3 + COE4) + 500000; // 东坐标
    ZZ = alt;
}

// ================= 日志功能：目录/时间工具函数 =================
bool RtkBusiness::CreateDirRecursive(const std::string &path)
{
    std::string current;
    for (size_t i = 0; i < path.size(); ++i)
    {
        current += path[i];
        if (path[i] == '/' || i == path.size() - 1)
        {
            if (!current.empty() && current != "/")
            {
                if (mkdir(current.c_str(), 0755) != 0 && errno != EEXIST)
                    return false;
            }
        }
    }
    return true;
}

bool RtkBusiness::RemoveDirRecursive(const std::string &path)
{
    DIR *dir = opendir(path.c_str());
    if (!dir)
        return false;
    struct dirent *entry;
    while ((entry = readdir(dir)) != nullptr)
    {
        std::string name = entry->d_name;
        if (name == "." || name == "..")
            continue;
        std::string full_path = path + "/" + name;
        struct stat st;
        if (lstat(full_path.c_str(), &st) == 0)
        {
            if (S_ISDIR(st.st_mode))
                RemoveDirRecursive(full_path);
            else
                unlink(full_path.c_str());
        }
    }
    closedir(dir);
    return rmdir(path.c_str()) == 0;
}

std::string RtkBusiness::GetCurrentDateStr()
{
    time_t now = time(nullptr);
    struct tm tm_now;
    localtime_r(&now, &tm_now);
    char buf[16];
    strftime(buf, sizeof(buf), "%Y%m%d", &tm_now);
    return std::string(buf);
}

std::string RtkBusiness::GetCurrentTimestampStr()
{
    time_t now = time(nullptr);
    struct tm tm_now;
    localtime_r(&now, &tm_now);
    char buf[24];
    strftime(buf, sizeof(buf), "%Y%m%d%H%M%S", &tm_now);
    return std::string(buf);
}

std::string RtkBusiness::GetLogTimeStr()
{
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    struct tm tm_now;
    localtime_r(&ts.tv_sec, &tm_now);
    char buf[32];
    strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M:%S", &tm_now);
    char full_buf[48];
    snprintf(full_buf, sizeof(full_buf), "%s.%03ld", buf, ts.tv_nsec / 1000000);
    return std::string(full_buf);
}

void RtkBusiness::CleanupOldLogs(const std::string &module_dir, int keep_days)
{
    DIR *dir = opendir(module_dir.c_str());
    if (!dir)
        return;
    // 计算日期阈值：今天 - keep_days 天，早于该日期的文件夹删除
    time_t threshold_time = time(nullptr) - static_cast<time_t>(keep_days) * 86400;
    struct tm tm_threshold;
    localtime_r(&threshold_time, &tm_threshold);
    char buf[16];
    strftime(buf, sizeof(buf), "%Y%m%d", &tm_threshold);
    std::string threshold_date = buf;

    std::string prefix = rtk_module_name_ + "_"; // 形如 "RTK_"
    struct dirent *entry;
    while ((entry = readdir(dir)) != nullptr)
    {
        std::string name = entry->d_name;
        // 只处理形如 RTK_YYYYMMDD 的日期子文件夹
        if (name.size() != prefix.size() + 8 || name.compare(0, prefix.size(), prefix) != 0)
            continue;
        std::string date_part = name.substr(prefix.size());
        bool all_digits = true;
        for (size_t i = 0; i < date_part.size(); ++i)
        {
            if (date_part[i] < '0' || date_part[i] > '9')
            {
                all_digits = false;
                break;
            }
        }
        if (!all_digits)
            continue;
        if (date_part < threshold_date)
        {
            std::string full_path = module_dir + "/" + name;
            if (RemoveDirRecursive(full_path))
                printf("[rtk_can_driver_node] Removed old RTK log dir: %s\n", full_path.c_str());
            else
                printf("[rtk_can_driver_node] WARN: Failed to remove old RTK log dir: %s\n", full_path.c_str());
        }
    }
    closedir(dir);
}

void RtkBusiness::InitRtkLog()
{
    // 检查磁盘空间
    {
        struct statvfs vfs;
        if (statvfs(config_.rtk_log_base_dir.c_str(), &vfs) == 0)
        {
            uint64_t free_mb = static_cast<uint64_t>(vfs.f_bsize) *
                               static_cast<uint64_t>(vfs.f_bavail) / (1024 * 1024);
            if (static_cast<int>(free_mb) < config_.rtk_log_min_free_mb)
            {
                printf("[rtk_can_driver_node] WARN: Low disk space at startup: %lu MB free (< %d MB). RTK log is disabled.\n",
                       (unsigned long)free_mb, config_.rtk_log_min_free_mb);
                rtk_log_low_space_ = true;
                return;
            }
        }
        else
        {
            printf("[rtk_can_driver_node] WARN: statvfs failed on %s, skip disk space check.\n", config_.rtk_log_base_dir.c_str());
        }
    }

    if (!CreateDirRecursive(config_.rtk_log_base_dir))
    {
        printf("[rtk_can_driver_node] WARN: Failed to create RTK log dir: %s\n", config_.rtk_log_base_dir.c_str());
        return;
    }
    // 启动时自动清理 rtk_log_keep_days 天前的日志
    CleanupOldLogs(config_.rtk_log_base_dir, config_.rtk_log_keep_days);
    // 新建本次启机的日志文件：/media/nvidia/G500/log/RTK/RTK_YYYYMMDD/YYYYMMDDHHMMSS.log
    std::string date_dir = config_.rtk_log_base_dir + "/" + rtk_module_name_ + "_" + GetCurrentDateStr();
    if (!CreateDirRecursive(date_dir))
    {
        printf("[rtk_can_driver_node] WARN: Failed to create RTK log date dir: %s\n", date_dir.c_str());
        return;
    }
    std::string log_path = date_dir + "/" + GetCurrentTimestampStr() + ".log";
    rtk_log_file_.open(log_path.c_str(), std::ios::out | std::ios::trunc);
    if (rtk_log_file_.is_open())
    {
        printf("[rtk_can_driver_node] RTK log file created: %s\n", log_path.c_str());
        rtk_log_file_ << "# time | heading | fused_status | GpsNumSats1 | GpsNumSats2 | system_state | satellite_status" << std::endl;
    }
    else
    {
        printf("[rtk_can_driver_node] WARN: Failed to open RTK log file: %s\n", log_path.c_str());
    }
}

// 写入一条日志：时间戳、航向角、RTK故障码、主从天线搜星数、系统状态、卫星状态（内部按 rtk_log_hz 限速）
void RtkBusiness::WriteLogTick(int64_t now_us)
{
    if (!config_.bool_rtk_log_enable || !rtk_log_file_.is_open() || rtk_log_low_space_)
        return;
    // 按频率控制写入间隔：rtk_log_hz = N Hz → 每 1/N 秒写一行
    if (now_us - rtk_log_last_write_time_us_ < static_cast<int64_t>(1000000.0 / config_.rtk_log_hz))
        return;
    rtk_log_last_write_time_us_ = now_us;

    // 定期检查磁盘空间（每隔约10秒检查一次）
    if (now_us - last_space_check_time_us_ > 10000000)
    {
        last_space_check_time_us_ = now_us;
        struct statvfs vfs;
        if (statvfs(config_.rtk_log_base_dir.c_str(), &vfs) == 0)
        {
            uint64_t free_mb = static_cast<uint64_t>(vfs.f_bsize) *
                               static_cast<uint64_t>(vfs.f_bavail) / (1024 * 1024);
            if (static_cast<int>(free_mb) < config_.rtk_log_min_free_mb)
            {
                printf("[rtk_can_driver_node] WARN: Low disk space: %lu MB free (< %d MB). Stop writing RTK log.\n",
                       (unsigned long)free_mb, config_.rtk_log_min_free_mb);
                rtk_log_low_space_ = true;
                return;
            }
        }
    }

    rtk_log_file_ << GetLogTimeStr()
                  << " | heading=" << std::fixed << std::setprecision(3) << NormalizeHeading360(heading1_ + delta_RTK_heading_)
                  << " | fused_status=" << fused_status_
                  << " | GpsNumSats1=" << GpsNumSats1_int_
                  << " | GpsNumSats2=" << GpsNumSats2_int_
                  << " | system_state=" << system_state_int_
                  << " | satellite_status=" << satellite_status_int_
                  << std::endl;
}

// ================= 航向归一化到[0,360) =================
double RtkBusiness::NormalizeHeading360(double heading_deg)
{
    double h = std::fmod(heading_deg, 360.0);
    if (h < 0.0)
        h += 360.0;
    return h;
}

// ================= 检查RTK数据质量：0=正常，固定解, 2=无效解 =================
uint8_t RtkBusiness::CheckDataQuality()
{
    // condition1：卫导模式下的固定解（系统状态为1 && 卫星状态8 && heading标准差<0.5   或   系统状态为1 && 卫星状态4）
    // condition2：组合导航模式下的固定解（系统状态为2 && 卫星状态4）
    // condition3: 主从天线搜星数至少为 gps_num_sats_min_num
    // bool condition1 = (system_state_int_ == 1 && ((satellite_status_int_ == 8 && heading_sigma1_ < 0.5) || satellite_status_int_ == 4));
    bool condition2 = (system_state_int_ == 2 && satellite_status_int_ == 4);
    bool condition3 = (GpsNumSats1_int_ >= config_.gps_num_sats_min_num &&
                       GpsNumSats2_int_ >= config_.gps_num_sats_min_num);

    if (!condition3)
    {
        return 4; // 搜星数过少，数据无效
    }
    else if (condition2)
    {
        return 0; // 固定解，数据有效
    }
    return 2;     // 非固定解（不是搜星数过少导致的），数据无效
}

// ================= 解析 RTK CAN 帧数据 =================
void RtkBusiness::ParsingFunctions(const CanFrameSignal &frame, int case_num)
{
    const uint8_t *d = frame.data.data();
    switch (case_num)
    {
    case 0: // 800
        weektime_ = (d[0] << 8) | d[1];
        GPStime_ = (d[2] << 24) | (d[3] << 16) | (d[4] << 8) | d[5];
        weektime1_ = static_cast<double>(weektime_);
        GPStime1_ = static_cast<double>(GPStime_) * 0.001;
        unix_timestamp_ = weektime1_ * 604800 + GPStime1_ + 315964800 - 18;
        break;
    case 1: // 801
        ang_raw_x_ = ((d[0]) << 12) | (d[1] << 4) | ((d[2] & 0xF0) >> 4);
        ang_raw_y_ = ((d[2] & 0x0F) << 16) | (d[3] << 8) | d[4];
        ang_raw_z_ = ((d[5]) << 12) | (d[6] << 4) | ((d[7] & 0xF0) >> 4);
        if (ang_raw_x_ & 0x80000)
            ang_raw_x_ |= 0xFFF00000;
        if (ang_raw_y_ & 0x80000)
            ang_raw_y_ |= 0xFFF00000;
        if (ang_raw_z_ & 0x80000)
            ang_raw_z_ |= 0xFFF00000;
        ang_raw_x1_ = static_cast<float>(ang_raw_x_) * 0.01;
        ang_raw_y1_ = static_cast<float>(ang_raw_y_) * 0.01;
        ang_raw_z1_ = static_cast<float>(ang_raw_z_) * 0.01;
        break;
    case 2: // 802
        acc_raw_x_ = ((d[0]) << 12) | (d[1] << 4) | ((d[2] & 0xF0) >> 4);
        acc_raw_y_ = ((d[2] & 0x0F) << 16) | (d[3] << 8) | d[4];
        acc_raw_z_ = ((d[5]) << 12) | (d[6] << 4) | ((d[7] & 0xF0) >> 4);
        if (acc_raw_x_ & 0x80000)
            acc_raw_x_ |= 0xFFF00000;
        if (acc_raw_y_ & 0x80000)
            acc_raw_y_ |= 0xFFF00000;
        if (acc_raw_z_ & 0x80000)
            acc_raw_z_ |= 0xFFF00000;
        acc_raw_x1_ = static_cast<float>(acc_raw_x_) * 0.0001;
        acc_raw_y1_ = static_cast<float>(acc_raw_y_) * 0.0001;
        acc_raw_z1_ = static_cast<float>(acc_raw_z_) * 0.0001;
        break;
    case 3: // 803
        system_state_ = d[0];
        satellite_status_u8_ = d[2];
        GpsAge_ = (d[4] << 8) | d[5];
        GpsNumSats1_ = d[6];
        GpsNumSats2_ = d[7];
        system_state_int_ = static_cast<int>(system_state_);
        satellite_status_int_ = static_cast<int>(satellite_status_u8_);
        GpsAge_f_ = static_cast<float>(GpsAge_) * 0.01;
        GpsNumSats1_int_ = static_cast<int>(GpsNumSats1_);
        GpsNumSats2_int_ = static_cast<int>(GpsNumSats2_);
        break;
    case 4: // 805
        alt_ = ((d[3])) | ((d[2]) << 8) | ((d[1]) << 16) | ((d[0]) << 24);
        alt1_ = static_cast<double>(alt_) * 0.001;
        break;
    case 5: // 806
        PosESigma_ = ((d[0]) << 12) | (d[1] << 4) | ((d[2] & 0xF0) >> 4);
        PosNSigma_ = ((d[2] & 0x0F) << 16) | (d[3] << 8) | d[4];
        PosUSigma_ = ((d[5]) << 12) | (d[6] << 4) | ((d[7] & 0xF0) >> 4);
        PosESigma1_ = static_cast<float>(PosESigma_) * 0.0001;
        PosNSigma1_ = static_cast<float>(PosNSigma_) * 0.0001;
        PosUSigma1_ = static_cast<float>(PosUSigma_) * 0.0001;
        break;
    case 6: // 807
        ve_ = (d[0] << 8) | d[1];
        vn_ = (d[2] << 8) | d[3];
        vu_ = (d[4] << 8) | d[5];
        vv_ = (d[6] << 8) | d[7];
        ve1_ = static_cast<float>(ve_) * 0.01;
        vn1_ = static_cast<float>(vn_) * 0.01;
        vu1_ = static_cast<float>(vu_) * 0.01;
        vv1_ = static_cast<float>(vv_) * 0.01;
        break;
    case 7: // 808
        ve_sigma_ = (d[0] << 8) | d[1];
        vn_sigma_ = (d[2] << 8) | d[3];
        vu_sigma_ = (d[4] << 8) | d[5];
        vv_sigma_ = (d[6] << 8) | d[7];
        ve_sigma1_ = static_cast<float>(ve_sigma_) * 0.001;
        vn_sigma1_ = static_cast<float>(vn_sigma_) * 0.001;
        vu_sigma1_ = static_cast<float>(vu_sigma_) * 0.001;
        vv_sigma1_ = static_cast<float>(vv_sigma_) * 0.001;
        break;
    case 8: // 809
        acc_x_ = (d[0] << 12) | (d[1] << 4) | ((d[2] & 0xF0) >> 4);
        acc_y_ = ((d[2] & 0x0F) << 16) | (d[3] << 8) | d[4];
        acc_z_ = (d[5] << 12) | (d[6] << 4) | ((d[7] & 0xF0) >> 4);
        if (acc_x_ & 0x80000)
            acc_x_ |= 0xFFF00000;
        if (acc_y_ & 0x80000)
            acc_y_ |= 0xFFF00000;
        if (acc_z_ & 0x80000)
            acc_z_ |= 0xFFF00000;
        acc_x_g_ = static_cast<float>(acc_x_) * 0.0001;
        acc_y_g_ = static_cast<float>(acc_y_) * 0.0001;
        acc_z_g_ = static_cast<float>(acc_z_) * 0.0001;
        break;
    case 9: // 810
        heading_ = (d[0] << 8) | d[1];
        pitch_ = (d[2] << 8) | d[3];
        roll_ = (d[4] << 8) | d[5];
        heading1_ = static_cast<float>(heading_) * 0.01;
        pitch1_ = static_cast<float>(pitch_) * 0.01;
        roll1_ = static_cast<float>(roll_) * 0.01;
        break;
    case 10: // 811
        heading_sigma_ = ((d[0] & 0xF0) << 12) | (d[1] << 4) | ((d[2] & 0xF0) >> 4);
        // pitch_sigma_ = ((d[2] & 0x0F) << 16) | (d[3] << 8) | d[4];
        // roll_sigma_ = ((d[5] & 0xF0) << 12) | (d[6] << 4) | ((d[7] & 0xF0) >> 4);
        heading_sigma1_ = static_cast<float>(heading_sigma_) * 0.0001;
        // pitch_sigma1_ = static_cast<float>(pitch_sigma_) * 0.0001;
        // roll_sigma1_ = static_cast<float>(roll_sigma_) * 0.0001;
        break;
    case 11: // 812
        ang_x_ = (d[0] << 12) | (d[1] << 4) | ((d[2] & 0xF0) >> 4);
        ang_y_ = ((d[2] & 0x0F) << 16) | (d[3] << 8) | d[4];
        ang_z_ = (d[5] << 12) | (d[6] << 4) | ((d[7] & 0xF0) >> 4);
        if (ang_x_ & 0x80000)
            ang_x_ |= 0xFFF00000;
        if (ang_y_ & 0x80000)
            ang_y_ |= 0xFFF00000;
        if (ang_z_ & 0x80000)
            ang_z_ |= 0xFFF00000;
        ang_x1_ = static_cast<float>(ang_x_) * 0.01;
        ang_y1_ = static_cast<float>(ang_y_) * 0.01;
        ang_z1_ = static_cast<float>(ang_z_) * 0.01;
        break;
    case 12: // 813
        memcpy(&lon_, d, sizeof(lon_));
        lon_d_ = be64toh(lon_) * 1e-8;
        break;
    case 13: // 814
        memcpy(&lat_, d, sizeof(lat_));
        lat_d_ = be64toh(lat_) * 1e-8;
        break;
    }
}

// 评估上一个周期的状态
void RtkBusiness::EvaluatePreviousCycleStatus()
{
    // 1. 检查完整性 (Status 3: 丢帧)
    if (current_cycle_ids_.size() != expected_ids_.size()){
        rtk_status_ = 3; // 丢帧
        if (config_.bool_debug_print){
            printf("[Status 3] Frame Lost. Received: %zu, Expected: %zu\n",
                   current_cycle_ids_.size(), expected_ids_.size());
            for (const auto &id : expected_ids_){
                if (current_cycle_ids_.find(id) == current_cycle_ids_.end()){
                    printf("  Missing ID: %u\n", id);
                }
            }
        }
    }
    else{
        // 2. 数据完整，检查质量 (Status 0 or 2)
        rtk_status_ = CheckDataQuality();
        if (config_.bool_debug_print){
            printf("[Status %d] Frame Complete. %s\n", (int)rtk_status_,
                   (rtk_status_ == 0 ? "Valid" : "Invalid Data"));
        }
    }
}

// 更新整体安全状态 (主要处理 Status 1: 无数据)
void RtkBusiness::UpdateSafetyStatus(int64_t now_us)
{
    // 优先级最高：如果超过1秒没收到任何 RTK 数据
    if (now_us - last_any_rtk_time_us_ > 1000000)
    {
        if (rtk_status_ != 1)
        {
            rtk_status_ = 1;
            if (config_.bool_debug_print)
                printf("[Status 1] No CAN Data for > 1s\n");
        }
    }
}

// ================= 从黑板FIFO取出并处理所有待处理CAN帧 =================
void RtkBusiness::ProcessPendingFrames()
{
    CanFrameSignal frame;
    while (blackboard_.TryPopCanFrame(frame))
    {
        // 1. 检查是否是需要解析的 RTK CAN ID（SocketCAN adaptor已过滤扩展帧/RTR/错误帧/非8字节帧）
        auto it = id_to_case_map_.find(frame.id);
        if (it == id_to_case_map_.end()){
            continue;
        }
        // --- 有效 RTK CAN帧到达 ---
        // A. 更新无数据监控
        last_any_rtk_time_us_ = frame.timestamp_us;
        int case_num = it->second;
        // B. 帧头同步逻辑 (Case 0 / ID 800)
        if (case_num == 0){
            // 检查上一个周期是否正常结束
            // 如果距离上一个帧头超过1s，说明中间可能丢了帧头或者周期异常
            if (!is_first_header_ && (frame.timestamp_us - last_header_time_us_) > 1000000){
                rtk_status_ = 3;
                if (config_.bool_debug_print)
                    printf("[Status 3] Header Timeout/Lost\n");
            }
            else if (!current_cycle_ids_.empty()){
                // 正常的新帧头到来，评估上一周期
                EvaluatePreviousCycleStatus();
            }
            // 重置状态
            current_cycle_ids_.clear();
            last_header_time_us_ = frame.timestamp_us;
            is_first_header_ = false;
        }
        // C. 记录当前 ID 并解析
        current_cycle_ids_.insert(frame.id);
        ParsingFunctions(frame, case_num);
        if (case_num == 9){
            // 更新回转角信号到黑板：180-(heading1+delta)，<=0时+360
            Heading2SwingSignal h2s_sig;
            h2s_sig.timestamp_us = frame.timestamp_us;
            h2s_sig.seq = ++h2s_seq_;
            h2s_sig.heading2swing = 180 - (heading1_ + delta_RTK_heading_);
            if (h2s_sig.heading2swing <= 0.0f)
                h2s_sig.heading2swing += 360.0f;
            blackboard_.SetHeading2Swing(h2s_sig);
        }
        // D. 实时完整性检查
        if (current_cycle_ids_.size() == expected_ids_.size()){
            rtk_status_ = CheckDataQuality();
            if (config_.bool_debug_print){
                printf("[Real-time Complete] Status: %d\n", (int)rtk_status_);
            }
            // 缓存CAN数据写入黑板，由adaptor按 rtk_can_msg_pub_hz 定时发布
            Wgs84ToXY(lat_d_, lon_d_, alt1_, nn_, ee_, uu_);
            RtkDataSignal data_sig;
            data_sig.timestamp_us = frame.timestamp_us;
            data_sig.seq = ++rtk_data_seq_;
            data_sig.valid = true;
            data_sig.alt = alt1_;
            data_sig.heading = static_cast<float>(NormalizeHeading360(heading1_ + delta_RTK_heading_));
            data_sig.pitch = pitch1_;
            data_sig.roll = roll1_;
            data_sig.lon = lon_d_;
            data_sig.lat = lat_d_;
            data_sig.ee = ee_;
            data_sig.nn = nn_;
            data_sig.uu = uu_;
            blackboard_.SetRtkData(data_sig);

            // 更新RTK状态监控信号到黑板（adaptor按 bool_rtk_status_pub 开关发布）
            RtkStatusSignal status_sig;
            status_sig.timestamp_us = frame.timestamp_us;
            status_sig.seq = ++rtk_status_seq_;
            status_sig.system_state = system_state_int_;
            status_sig.satellite_status = satellite_status_int_;
            status_sig.gps_age = GpsAge_f_;
            status_sig.gps_num_sats1 = GpsNumSats1_int_;
            status_sig.gps_num_sats2 = GpsNumSats2_int_;
            status_sig.heading_sigma = heading_sigma1_;
            blackboard_.SetRtkStatus(status_sig);
        }
    }
}

// ================= 丢帧看门狗 + 无数据状态监控 =================
void RtkBusiness::CheckWatchdog(int64_t now_us)
{
    if (config_.input_source == "topic")
    {
        // topic输入模式：订阅UDP转发话题RtkUdpRaw
        // 无数据：订阅不到msg超过1s → Status 1（Y2301无数据）
        // 丢帧/丢包检测由UDP转发节点负责（其在线包侧才能真实检测UDP丢包），本节点不再通过
        // heartbeat_status高16位计数做丢帧检测；msg低16位故障码为转发节点自身状态，仅作参考
        auto fwd = blackboard_.GetForwarder();
        if (!fwd.has_value() || (now_us - fwd->timestamp_us) > 1000000)
        {
            if (rtk_status_ != 1)
            {
                rtk_status_ = 1;
                if (config_.bool_debug_print)
                    printf("[Status 1] No RtkUdpRaw topic msg for > 1s\n");
            }
        }
        return;
    }

    // socketcan输入模式：原有帧级看门狗
    // E. 额外的看门狗：如果超过一定时间 没有收到帧头，说明帧头可能丢了
    if (now_us - last_header_time_us_ > 1000000){
        // 标记为丢帧
        if (rtk_status_ != 3){
            rtk_status_ = 3;
        }
        if (config_.bool_debug_print)
            printf("[Status 3] Header Missing (Timeout)\n  Missing ID: 800\n");
        // 强制清空当前周期集合
        // 防止因为缺少 800 导致集合不清空，进而使后续收到的非800帧误判为“完整”
        current_cycle_ids_.clear();
        is_first_header_ = false;
    }
    // F. 定期更新安全状态 (Status 1)
    UpdateSafetyStatus(now_us);
}

// ================= 心跳故障码计算（10Hz节拍） =================
bool RtkBusiness::UpdateHeartbeat(int64_t now_us)
{
    if (now_us - last_heartbeat_time_us_ < 100000)
        return false; // 未到10Hz节拍
    last_heartbeat_time_us_ = now_us;

    uint8_t current_status = rtk_status_;

    if (current_status == 1)
    {
        no_data_count_++;
        invalid_data_count_ = 0;
        loss_data_count_ = 0;
        less_GpsNumSats_count_ = 0;
    }
    else if (current_status == 4)
    {
        no_data_count_ = 0;
        invalid_data_count_ = 0;
        loss_data_count_ = 0;
        less_GpsNumSats_count_++;
    }
    else if (current_status == 2)
    {
        no_data_count_ = 0;
        invalid_data_count_++;
        loss_data_count_ = 0;
        less_GpsNumSats_count_ = 0;
    }
    else if (current_status == 3)
    {
        no_data_count_ = 0;
        invalid_data_count_ = 0;
        loss_data_count_++;
        less_GpsNumSats_count_ = 0;
    }
    else
    {
        no_data_count_ = 0;
        invalid_data_count_ = 0;
        loss_data_count_ = 0;
        less_GpsNumSats_count_ = 0;
    }

    // === 故障码编码（status_bits，低16位单值，心跳10Hz发布 /rtkSafety_topic）===
    // 上报优先级（高→低）：无数据(bit0) > 搜星数过少(bit2) > 丢帧(bit3) > 无效数据(bit1)
    if (no_data_count_ > config_.no_data_max_num)// 无CAN数据状态持续no_data_max_num次则上报Y2301
    {
        fused_status_ = 1u;   // bit0 (值1): Y2301 CAN口无数据
    }
    else if (less_GpsNumSats_count_ > config_.less_GpsNumSats_max_num)// 搜星数过少状态持续less_GpsNumSats_max_num次则上报Y2303
    {
        fused_status_ = 4u;   // bit2 (值4): Y2303 搜星数过少
    }
    else if (loss_data_count_ > config_.loss_data_max_num)// 丢帧状态持续loss_data_max_num次则上报Y2304
    {
        fused_status_ = 8u;   // bit3 (值8): Y2304 丢帧（周期不完整）
    }
    else if (invalid_data_count_ > config_.invalid_data_max_num)// 无效数据状态持续invalid_data_max_num次则上报Y2302
    {
        fused_status_ = 2u;   // bit1 (值2): Y2302 无效数据（非搜星数过少导致的非固定解）
    }
    else
    {
        fused_status_ = 0u;   // 正常
    }

    heartbeat_counter_ = (heartbeat_counter_ + 1) % 256;

    // 写入黑板，由 main 触发 adaptor 发布 /rtkSafety_topic（心跳语义：每次节拍都发）
    RtkHeartbeatSignal hb_sig;
    hb_sig.timestamp_us = now_us;
    hb_sig.counter = static_cast<uint8_t>(heartbeat_counter_ & 0xFF);
    hb_sig.status_bits = fused_status_;
    blackboard_.SetHeartbeat(hb_sig);

    if (config_.bool_hearebeat_debug)
    {
        printf("Heartbeat - Counter: %d, Status: %d\n", heartbeat_counter_, (int)fused_status_);
    }
    return true;
}

// ================= 从yaml读取航向安装误差角 delta_RTK_heading =================
double RtkBusiness::LoadDeltaRtkHeadingFromYaml(const std::string &yaml_path, double default_val)
{
    try
    {
        YAML::Node node = YAML::LoadFile(yaml_path); // 文件不存在或格式错误会抛异常
        if (node["delta_RTK_heading1"])
        {
            double v = node["delta_RTK_heading1"].as<double>();
            printf("[rtk_can_driver_node] Loaded delta_RTK_heading = %.4f deg from %s\n", v, yaml_path.c_str());
            return v;
        }
        printf("[rtk_can_driver_node] WARN: delta_RTK_heading not found in %s, use default %.4f deg\n",
               yaml_path.c_str(), default_val);
    }
    catch (const std::exception &e)
    {
        printf("[rtk_can_driver_node] WARN: Load yaml failed (%s): %s, use default delta_RTK_heading = %.4f deg\n",
               e.what(), yaml_path.c_str(), default_val);
    }
    return default_val;
}

// ================= 解析 CAN ID 配置 =================
bool RtkBusiness::ParseCanIdConfig(const std::string &id_str, int all_data_num)
{
    // 使用 stringstream 和 >> 运算符，它可以自动处理空格、换行符和制表符
    std::stringstream ss(id_str);
    uint32_t temp_id;
    int case_num = 0;

    // 清空旧数据
    can_id_vec_.clear();
    can_id_vec_pair_.first.clear();
    can_id_vec_pair_.second.clear();
    rtk_can_id_map_.clear();
    id_to_case_map_.clear();
    full_can_id_vec_.clear();
    expected_ids_.clear();

    full_can_id_vec_.resize(all_data_num, 0);

    while (ss >> temp_id && case_num < all_data_num){
        // 记录完整向量（索引即 Case Num）
        if (case_num < all_data_num){
            full_can_id_vec_[case_num] = temp_id;
        }
        if (temp_id != 0){
            can_id_vec_.push_back(temp_id); // 存储需要解析的 ID
            expected_ids_.insert(temp_id);  // 加入期望集合用于完整性检查

            can_id_vec_pair_.first.push_back(case_num);  // first 存储 Case Num (0-13)
            can_id_vec_pair_.second.push_back(temp_id);  // second 存储 CAN ID

            // 建立映射: CAN ID -> Case Num
            rtk_can_id_map_[temp_id] = case_num;
            id_to_case_map_[temp_id] = case_num;

            if (config_.bool_debug_print){
                printf("[rtk_can_driver_node] Configured Case %d -> CAN ID %u\n", case_num, temp_id);
            }
        }
        case_num++;
    }

    data_num_ = can_id_vec_.size(); // 需要解析的 CAN ID个数

    if (can_id_vec_.empty()){
        printf("[rtk_can_driver_node] FATAL: No non-zero CAN IDs configured in launch file. Check 'can_id_vec_str'.\n");
        return false;
    }
    // 强制检查：确保帧头 ID 800 存在于解析列表中
    // 因为本程序的同步逻辑（清空集合、周期判断）强依赖于 ID 800 的到来
    if (expected_ids_.find(800) == expected_ids_.end()){
        printf("[rtk_can_driver_node] FATAL: CRITICAL CONFIG ERROR: CAN ID 800 (Header/Timestamp) is missing from 'can_id_vec_str'!\n");
        printf("[rtk_can_driver_node] FATAL: The synchronization logic requires ID 800 to reset the cycle buffer. Please enable it.\n");
        return false;
    }
    printf("[rtk_can_driver_node] Total configured RTK CAN IDs to parse: %d (Including Header 800)\n", data_num_);
    return true;
}

} // namespace hc_cgi610
