# hc_cgi610_rtk_can_driver_ros1（RTK 解析节点 · ROS1 版）

## 1. 简介 (Introduction)

- **功能概述**：`hc_cgi610_rtk_can_driver_ros1` 是无人挖机传感器接入层的 RTK（华测 CGI-610 组合导航）数据解析节点（ROS1 版）。采用【黑板 Blackboard + 适配层 Adaptor】分层架构：core（blackboard / rtk_business / rtk_socketcan_adaptor）零 ROS 依赖、可独立单元测试；ROS1 适配层只做「黑板 ↔ ROS1 消息」转换。**双输入源**：`socketcan`（RTK 直连 SOC CAN 口）或 `topic`（订阅 UDP 转发话题 RtkUdpRaw）。以 ID 800 为周期帧头做完整性检查与质检，经纬度转 CGCS2000 XY 平面坐标后发布位姿话题，同时具备心跳故障码上报与日志保存功能。
- **主要特性**：
  - 黑板 + 适配层分层架构，业务层不调用任何中间件 API（时间戳全部入参注入，可单元测试）
  - 双输入源：SocketCAN 直连 / UDP 转发 topic 二选一（launch 参数 `input_source`）
  - SocketCAN 输入适配层 poll(2ms) + 排空 read，吞吐不受单帧/迭代限制
  - ID 800 帧头周期同步 + 集合完整性检查（丢帧检测，socketcan 模式）
  - 数据质量判定（组合导航固定解判定 + 主/从天线搜星数下限判定，阈值参数可配）
  - 心跳 10Hz 上报故障码（位编码：无数据/无效/搜星少/丢帧，按优先级单值上报）
  - WGS84 → CGCS2000 平面坐标转换（高斯投影 3°分带）
  - 输出航向角归一化到 [0,360)（叠加安装误差角 delta_RTK_heading 后越界自动回卷）
  - 回转角解算与发布
  - RTK 日志保存（按频率限速写入、自动清理过期日志、磁盘空间阈值保护）

## 2. 依赖项 (Dependencies)

- **系统依赖**：
  - Linux 内核支持 SocketCAN（`PF_CAN`/`CAN_RAW`）（socketcan 输入模式）
  - CAN 硬件接口（如 `can1`），已配置波特率并 `up`
  - `glibc`（提供 `endian.h` 字节序转换 `be64toh`）
  - `yaml-cpp`（读取航向安装误差角 yaml）
- **ROS1 依赖**（`package.xml` 中声明）：
  - `roscpp`
  - `std_msgs`
  - `interfaces`（本工程内消息包，提供 `rtk_cgi610`、`rtk_status`、`RtkUdpRaw` 消息定义）
- **编译依赖**：`catkin`、`gtest`（单元测试）
- **环境要求**：Ubuntu 20.04 + ROS1 Noetic；C++17

## 3. 安装与编译 (Installation & Build)

1. **进入 catkin 工作空间**：
   ```bash
   cd /home/nvidia/aa_ws
   ```

2. **先编译消息包**：
   ```bash
   catkin_make --pkg interfaces
   ```

3. **再编译节点包**：
   ```bash
   catkin_make --pkg hc_cgi610_rtk_can_driver_ros1
   ```

4. **加载环境**：
   ```bash
   source devel/setup.bash
   ```

5. **（socketcan 模式）配置 CAN 接口**：
   ```bash
   sudo ip link set can1 down
   sudo ip link set can1 up type can bitrate 500000   # 以实际规范为准
   candump can1                                        # 验证总线有数据
   ```

6. **单元测试**（可选）：
   ```bash
   catkin_make --pkg hc_cgi610_rtk_can_driver_ros1 --make-args tests
   ./devel/lib/hc_cgi610_rtk_can_driver_ros1/test_rtk_business
   ./devel/lib/hc_cgi610_rtk_can_driver_ros1/test_blackboard
   ./devel/lib/hc_cgi610_rtk_can_driver_ros1/test_rtk_socketcan_adaptor
   ./devel/lib/hc_cgi610_rtk_can_driver_ros1/test_rtk_ros1_pub_adaptor
   ./devel/lib/hc_cgi610_rtk_can_driver_ros1/test_rtk_ros1_sub_adaptor
   ```

## 4. 使用说明 (Usage)

1. **启动节点**：
   ```bash
   roslaunch hc_cgi610_rtk_can_driver_ros1 rtk_can_driver.launch
   ```

2. **查看输出**：
   ```bash
   rostopic echo /rtk_can_msg
   rostopic echo /rtkSafety_topic
   rostopic hz /rtk_can_msg
   ```

3. **调试打印**：将 launch 中 `bool_debug_print` / `bool_hearebeat_debug` 置 `true`。

## 5. 话题 (Topics)

### 5.1 订阅话题

| 话题 | 类型 | 说明 |
|---|---|---|
| `/rtk_udp_raw_topic`（话题名可配） | `interfaces/RtkUdpRaw` | 仅 `input_source=topic` 时订阅：UDP 转发程序下发的 RTK 原始数据（7 个 CAN ID 的 8 字节原始数据按小端打包成 uint64），节点解包还原 CAN 帧后照常解析 |

### 5.2 发布话题

| 话题 | 类型 | 频率 | 说明 |
|---|---|---|---|
| `/rtk_can_msg`（话题名可配） | `interfaces/rtk_cgi610` | `rtk_can_msg_pub_hz`（默认 10Hz）定时器 | RTK 位姿（姿态角、经纬度、大地高、CGCS2000 平面坐标）；有缓存数据即按频率发布 |
| `/rtkSafety_topic` | `std_msgs/UInt32` | 10Hz（业务节拍触发） | 心跳：高 16 位计数器（0~255 循环）、低 16 位故障码（位编码，见第 7 节） |
| `/rtk_status_topic` | `interfaces/rtk_status` | 数据更新时（按序号去重） | RTK 状态监控，`bool_rtk_status_pub=true` 时发布 |
| `/heading2swing_topic` | `std_msgs/Float32` | 数据更新时（按序号去重） | 回转角 = 180 − heading，≤0 时 +360 |

## 6. 参数 (Parameters)

| 参数名 | 类型 | 默认值 | 说明 |
|---|---|---|---|
| `input_source` | string | `topic`（launch 默认） | 输入源：`socketcan`=RTK直连CAN口；`topic`=订阅UDP转发话题 |
| `rtk_udp_raw_topic_name` | string | `/rtk_udp_raw_topic` | topic 模式订阅话题名 |
| `can_name` | string | `can1` | CAN 设备名（socketcan 模式） |
| `can_id_vec_str` | string | `800 0 0 803 805 0 0 0 0 810 811 0 813 814` | 待解析 CAN ID 列表（14 个位置，非 0 即解析；ID 800 必须开启，否则节点 FATAL 退出） |
| `all_data_num` | int | `14` | RTK 全部 CAN ID 个数（Case 0~13） |
| `rtk_can_msg_topic_name` | string | `/rtk_can_msg` | RTK 位姿发布话题名 |
| `rtk_can_msg_pub_hz` | double | `10.0` | /rtk_can_msg 发布频率（Hz），建议不超过 can_frame_hz |
| `loop_rate_hz` | int | `500` | 业务循环节拍（Hz）；每次迭代排空全部缓存帧，建议 ≥ 2×can_frame_hz |
| `can_frame_hz` | int | `10` | 每个 RTK CAN ID 的报文频率（Hz），仅用于启动时自检评估 loop_rate 是否足够 |
| `param_file_path` | string | yaml 路径 | 航向安装误差角 yaml 路径，读取键 `delta_RTK_heading`；文件缺失/键缺失时告警并用默认值 0，节点不崩溃 |
| `is_using_cgcs2000` | bool | `true` | 高斯投影椭球选择：true=CGCS2000，false=WGS84 |
| `no_data_max_num` | int | `10` | 无数据故障持续阈值（10Hz 心跳，n 次 = n×0.1s） |
| `invalid_data_max_num` | int | `30` | 无效数据故障持续阈值 |
| `loss_data_max_num` | int | `30` | 丢帧故障持续阈值（socketcan 模式） |
| `less_GpsNumSats_max_num` | int | `10` | 搜星数过少故障持续阈值 |
| `GpsNumSats_min_num` | int | `6` | 主/从天线最小搜星数 |
| `bool_rtk_status_pub` | bool | `true` | 是否发布 /rtk_status_topic |
| `bool_debug_print` / `bool_hearebeat_debug` | bool | `false` | 调试打印开关 |
| `bool_rtk_log_enable` | bool | `false`（launch 默认） | RTK 日志开关 |
| `rtk_log_base_dir` | string | `/media/nvidia/G500/log/RTK` | 日志根目录（每次启机新建 时间戳.log，自动清理过期日志） |
| `rtk_log_keep_days` | int | `7` | 日志保留天数（早于此天数的日期子文件夹启动时删除） |
| `rtk_log_hz` | int | `1` | 日志写入频率（Hz） |
| `rtk_log_min_free_mb` | int | `100` | 磁盘空间不足阈值（MB），低于此值停止写入并告警 |

## 7. 故障码 (Fault Codes)

通过 `/rtkSafety_topic`（`std_msgs/UInt32`）发布，高 16 位为心跳计数器，低 16 位为故障码（**单值上报**，按优先级择一）：

| 故障码（值） | 含义 | 触发条件 | 适用输入模式 | 优先级 |
|---|---|---|---|---|
| `1`（bit0，Y2301） | 无数据 | socketcan：>1s 无任何 RTK 帧；topic：>1s 订阅不到 msg，持续超阈值 | 两种模式 | 最高 |
| `4`（bit2，Y2303） | 搜星数过少 | 主/从天线搜星数 < `GpsNumSats_min_num`，持续超阈值 | 两种模式 | 次高 |
| `8`（bit3，Y2304） | 丢帧（周期不完整） | 周期 ID 集合不完整或帧头 800 超时，持续超阈值 | **仅 socketcan 模式** | 次低 |
| `2`（bit1，Y2302） | 无效数据（非搜星少导致的非固定解） | 质检=2，持续超阈值 | 两种模式 | 最低 |

> **优先级（高→低）**：无数据 > 搜星数过少 > 丢帧 > 无效数据。
> **topic 模式说明**：本节点只报 Y2301/Y2302/Y2303 三个故障；丢帧/丢包检测由 UDP 转发节点负责（经 RtkUdpRaw 的 heartbeat_status 低 16 位上报，仅作参考不并入本节点故障码）。

## 8. 消息定义 (Message Definitions)

ROS1 消息包 `interfaces`（`aa_ws/src/interfaces/msg/`）：

**rtk_cgi610.msg**：
```
std_msgs/Header header
float64 heading, pitch, roll    # 姿态角（deg），heading 已叠加 delta_RTK_heading 并归一化到[0,360)
float64 lon, lat                # 经纬度（deg）
float64 alt                     # 大地高（m）
float64 ee, nn, uu              # CGCS2000 东/北坐标及高程（m）
```

**rtk_status.msg**：
```
std_msgs/Header header
float64 system_state            # 系统状态（组合导航=2）
float64 satellite_status        # 卫星状态（固定解=4）
float64 gps_age                 # 差分延时（s）
float64 GpsNumSats1             # 主天线搜星数
float64 GpsNumSats2             # 次天线搜星数
float64 heading_sigma           # 航向标准差（deg）
```

**RtkUdpRaw.msg**：
```
std_msgs/Header header
uint32 heartbeat_status         # 高16位=转发节点心跳计数(0~255循环)；低16位=转发节点自身故障码（bit0=无数据/bit1=校验不通过/bit3=丢包），仅作参考
uint64 can_id_800 ~ can_id_814  # 各CAN ID的8字节原始数据按小端序打包：d[i]=(val>>(8*i))&0xFF
```

## 9. 常见问题 (FAQ)

- **节点 FATAL 退出提示 ID 800 缺失**：`can_id_vec_str` 未包含 800，同步逻辑强依赖帧头，补上即可。
- **candump 无任何数据**：检查 CAN 线束、波特率配置、`ip link` 状态（socketcan 模式）。
- **/rtk_can_msg 航向出现负值或 >360**：旧版本未做归一化；2026/12/04 起输出航向 = NormalizeHeading360(heading1 + delta_RTK_heading)，恒在 [0,360)。
- **topic 模式一直报 Y2304（丢帧）**：旧版本用 RtkUdpRaw 的 heartbeat_status 高 16 位做转发冻结检测，转发程序未填计数时误报；2026/12/06 起 topic 模式不再做丢帧检测（职责划归转发节点）。
- **/rtk_can_msg 无输出**：socketcan 模式检查物理连接与 `candump`；topic 模式检查转发程序是否发布 `/rtk_udp_raw_topic`；订阅不到 msg 时节点继续发布上一帧缓存数据并上报 Y2301。
- **话题值 can_id_xxx 字节序异常**：打包约定为小端（`d[i] = (val >> (8*i)) & 0xFF`），转发程序若按大端打包会导致解析全部错乱，可用 GPStime/经纬度合理性快速鉴别。

## 10. 维护记录 (Changelog)

| 日期 | 修改人 | 修改内容 |
|---|---|---|
| 2026/12/03 | 张敏 | 三包解耦重构（长期双维护）：core 共享包（blackboard / rtk_business / rtk_socketcan_adaptor / backend 钩子 / runner / main.cpp 3 行），ros1/ros2 两功能包各自 backend+adaptor；namespace 统一 hc_cgi610，节点名统一 rtk_can_driver_node，话题/参数/故障码语义保持不变 |
| 2026/12/04 | OpenCode | topic 输入适配层解包字节序修复：uint64 → CAN 字节按小端还原（d[i]=(val>>(8*i))&0xFF），经实车 bag 验证（GPS 时间与录制时刻吻合） |
| 2026/12/04 | OpenCode | 输出航向角归一化到 [0,360)：修复 delta_RTK_heading 为负时小航向角输出负值的问题；/rtk_can_msg 的 heading 与日志航向均归一化；回转角信号语义不变 |
| 2026/12/06 | OpenCode | topic 模式不再做转发心跳冻结丢帧检测（删除 Y2304 在 topic 模式的产生路径）：丢帧/丢包检测职责划归 UDP 转发节点；本节点 topic 模式只报 Y2301 无数据 / Y2302 无效解 / Y2303 搜星数过少；socketcan 模式保留原有 CAN 帧级丢帧检测（Y2304）不变 |
