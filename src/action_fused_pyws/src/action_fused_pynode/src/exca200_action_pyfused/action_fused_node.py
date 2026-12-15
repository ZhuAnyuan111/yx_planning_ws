
###变更纪律
# 1、2026.8.21 DZH
# 1.增加清台阶段第二挖掘点卸载点读取 2.清台阶段 一阶段记录 用于2阶段变更 
# 3.清台阶段二阶段、四阶段挖掘机点卸载点变更4.7阶段融合至清台5.清台二阶段慢速曲线，无超调
# 
# 
import rospy
import numpy as np
import math
from typing import Optional, List, Dict, Any, Deque
from dataclasses import dataclass
from collections import deque
import time


from enum import IntEnum
import threading
import random
from .utils.read_yaml import read_yaml

# ROS消息导入
from std_msgs.msg import Float64, Float32, Int32, UInt32, Header, Bool
from geometry_msgs.msg import Quaternion, Point, Pose, PointStamped, PoseStamped
from sensor_msgs.msg import PointCloud2, JointState
import sensor_msgs.point_cloud2 as pc2
from geometry_msgs.msg import Twist
from grid_map_msgs.msg import GridMap
import actionlib
import actionlib_msgs.msg as actionlib_msgs
from interfaces.msg import JointAngles, JointCoordinates, IncenterData, SinglePoint, imu_syd, rtk_cgi610
from .utils.filter import filter as rate_limit_filter
from .utils.rate_dataclass import RateLimitConfig
from .utils.flat_PIDboom_controller import FlatBoomPidController
from .utils.angle_unwrapping import angle_diff2normal_area




def interpolate(x, x_points, y_points):
    # 边界条件检查
    if len(x_points) == 0 or len(y_points) == 0 or len(x_points) != len(y_points):
        return 0.0

    # 处理x小于最小点的情况
    if x <= x_points[0]:
        return y_points[0]

    # 处理x大于最大点的情况
    if x >= x_points[-1]:
        return y_points[-1]

    # 找到包含x的区间
    i = 0
    while i < len(x_points) - 1 and x_points[i + 1] <= x:
        i += 1

    # 线性插值计算
    x0 = x_points[i]
    x1 = x_points[i + 1]
    y0 = y_points[i]
    y1 = y_points[i + 1]

    # 线性插值公式: y = y0 + (y1-y0) * (x-x0) / (x1-x0)
    return y0 + (y1 - y0) * (x - x0) / (x1 - x0)


def randomnumber():
    random_num = random.uniform(-1.5, 1.5)
    return random_num


def swing_error_by_direction(ref, cur, flag, ref_raw, arc, long_lock, restart, terminal_lock, flag_changed, allow_long=True):
    """[批V] 按上游回转方向意图计算回转误差(趋近段实时跟随 + 进20°一次性锁最短).
    上游 ref 实测可越界(swing_slow.bag: -92.02~389.47), 本节点入口已统一 %360;
    "目标越界"不作意图证据(批I S1 五键判据已作废), 改用上游回转方向 flag 作证据.
    [批V 时机优化] 原批II T2 仅在 restart 单帧采样 flag 并不可逆锁存: 首帧丢帧/误发/
      上一阶段残值会被永久锁成错误长边(实机出现过一次). 改为:
      趋近段(|e_raw|>20° 且尚未进过终点阈值): **实时跟随上游 flag**. 仅当 flag 发生
        改变(flag_changed, 去抖后)才重判方向: 与最短相反→长边, 否则最短, 方向改变才重算 arc.
        **恒定 flag 下不重判**(arc/long_lock 保持) → 与批II T2 逐位一致; 长边 traversal
        越过对跖点时 e_raw 符号翻转不会误切换(跟随的是 flag 而非 e_raw 符号).
        首帧 flag 错/丢→后续正确 flag 一到(flag_changed)即自动纠正.
      终点段: **首次** |e_raw|<=20° 置 terminal_lock=True, 一律最短, 且本次转动内
        即使超调把 |e_raw| 推回 >20° 也**绝不回长边**(保住 T2 抗超调整圈).
      新转动(restart): terminal_lock 重置 False, 重新允许实时跟随.
    参数:
      ref       本帧实际参考(P2 为 wxref+randomnumber() 抖动后, P4 为 wxref)
      cur       当前回转角(入口已 %360 归一化)
      flag      上游回转方向(去抖后): True=顺时针=角度减小
      ref_raw   未加抖动的原始参考, **所有阈值判定专用**(起始 20° 与锁存解除 20° 同源;
                防 ±1.5 抖动把边界推来推去 —— 批I R1 教训 + 批II R1 探针实测)
      arc       本次转动带符号总弧长(restart/方向改变时确定, 恒定 flag 趋近段不变),
                供长边剩余弧长与快慢中点使用
      long_lock 是否处于长边模式(控制器持有的状态)
      restart   本次转动重新开始: 阶段首帧(计数器<1) 或 上游目标跳变>SWING_RETARGET_DEG
      terminal_lock 是否已进过终点阈值(控制器持有): True→本次转动锁死最短, restart 重置
      flag_changed 本帧去抖后 flag 相对上帧是否改变(控制器维护 prev_flag): 趋近段重判触发
      allow_long False 用于 phase5(保持/卸载段): 计数器每帧重置会使锁存失效, 故一律最短路径
    返回 (e, long_lock, arc, terminal_lock). 非有限值一律回退最短路径.
    几何与锁存推进集中于本函数(单一来源, P2/P4 不重复)."""
    e_short = angle_diff2normal_area((ref % 360) - (cur % 360))
    if not (math.isfinite(ref) and math.isfinite(cur) and math.isfinite(ref_raw)):
        return e_short, False, e_short, False
    if not allow_long:
        return e_short, False, e_short, False
    # [批II R1] 阈值判定一律用无抖动误差: 防 ±1.5 抖动把 20° 边界推来推去
    e_raw = angle_diff2normal_area((ref_raw % 360) - (cur % 360))
    if restart:
        # 新转动: 重置终点锁; 起始方向按实时 flag 判定(与最短相反且|e|>20°→长边)
        terminal_lock = False
        want_long = abs(e_raw) > SWING_SHORT_LOCK_DEG and ((e_raw < 0) != bool(flag))
        if want_long:
            arc = e_raw - 360.0 if e_raw > 0.0 else e_raw + 360.0
        else:
            arc = e_raw
        long_lock = want_long
    # 首次进入20°(无抖动判定)→一次性锁最短, 本次转动内不回长边(抗超调整圈)
    if abs(e_raw) <= SWING_SHORT_LOCK_DEG:
        terminal_lock = True
    if terminal_lock:
        return e_short, False, arc, True
    # 趋近段(|e_raw|>20°): 仅当上游 flag 改变才重判方向(恒定 flag→保持 arc/long_lock, 与 T2 一致)
    if flag_changed:
        want_long = (e_raw < 0) != bool(flag)
        if want_long != long_lock:
            if want_long:
                arc = e_raw - 360.0 if e_raw > 0.0 else e_raw + 360.0
            else:
                arc = e_raw
            long_lock = want_long
    if long_lock:
        # 沿 arc 方向展开剩余弧长: 趋近目标时 e_short 与 arc 同号 → e_long == e_short(切换点连续)
        e_long = e_short
        if arc < 0.0 and e_short > 0.0:
            e_long = e_short - 360.0
        elif arc > 0.0 and e_short < 0.0:
            e_long = e_short + 360.0
        # |e_long|>|arc|+容差 为粗大跳变兜底(单帧物理位移约4°, 正常不触发);
        # 容差取 2×抖动幅值, 且 restart 帧不判(该帧 |e_long|≈|arc|, 抖动会误取消长边)
        if not restart and abs(e_long) > abs(arc) + SWING_ARC_TOL_DEG:
            return e_short, False, arc, terminal_lock
        return e_long, True, arc, terminal_lock
    return e_short, False, arc, terminal_lock


# [批III B2] 解缠角 amendment 已整体退场: 原 swing_amendment_equiv(旧内联守卫 15 If/14 赋值
#   的等价复刻, 30 行)与 swing_ref_end_norm(单步±360)一并删除. 退场依据(逐处核实):
#   批III M1 把快慢判定改为 |e|>(1-frac)*|arc| → amendment 退出回转控制;
#   批III B1 把 phase2 动臂联锁改为 dif_swing_angle → amendment 失去最后一个功能消费者;
#   剩余引用仅诊断话题与 print, 已改指向"当前阶段带符号误差/本次弧长".
# 角度域现由入口统一 %360 + angle_diff2normal_area 最短路径 + swing_error_by_direction
#   的长边展开三者承担, 不再需要"把 cur 放进 ref 所在圈"的解缠表示.

# [批III M1] 快慢切换中点系数: High = snap + frac*arc, use_fast = |e| > (1-frac)*|arc|.
# |e| 域固定/动态阈值扫参均证伪(超调+5.6°或到位+4s), 故判据域仍用 |e| 不动.
#   (注: 该扫参是在批I 旧中点式下做的, M1 后中点式已改, 结论仅作历史参考)
SWING_MIDPOINT_FRAC = 0.65
# [批II T2] 进入该范围即一次性锁存切最短路径(本次转动内不再回长边)
SWING_SHORT_LOCK_DEG = 20.0
# [批II T2] 上游目标跳变阈值: wxref 是连续轨迹每帧微变, 若用"任何不等"判重判会使锁存每帧失效
SWING_RETARGET_DEG = 10.0
# [批II T2] 长边粗大跳变兜底容差 = 2× randomnumber() 抖动幅值(±1.5)
SWING_ARC_TOL_DEG = 3.0
# [批V] 回转方向 flag 去抖: 方向**改变**需连续 N 次同值回调才采纳(首帧立即采纳, 不延迟起始方向).
#   flag 回调约 10Hz, N=2≈0.2s, 滤单帧误发/毛刺; 恒定 flag 下去抖值==原始值(零行为差异).
SWING_FLAG_DEBOUNCE_N = 2
# [批V-限速] 意图反向(趋近段 flag 改变致方向切换)时, 最终 u 每帧最大变化量.
#   取 400≈正常运行最大单帧Δu(风险探针 R5 实测), 使换向以正常动态速率渐进, 免机械冲击.
#   仅在 flag_changed 且非 restart 且方向切换时激活; 恒 flag/近目标正常过零永不触发(零回归).
SWING_REVERSAL_SLEW = 400.0


class ExcavatorState(IntEnum):
    """挖掘机状态枚举"""
    INITIALIZING = 0
    RESETTING = 1
    DIGGING = 2
    UPPING = 3
    UNLOADING = 4
    FLATLAND = 5


class ActionFusedNode:
    def __init__(self, node_name: str='action_data_fusion_node'):

        self.excavator_state = ExcavatorState.INITIALIZING

        self._init_variables()
        self._init_ros_interfaces()
        # self._init_yaml_params()


    def _init_variables(self):
        #  dengzhihong = #
        self.randomnumberoutput: float = 0.0  # <random>
        self.real_boom_angle_velocity: float = 0.0
        self.real_arm_angle_velocity: float = 0.0
        self.real_bucket_angle_velocity: float = 0.0
        self.real_arm_angle_radian0: float = 0.0  # 转换为弧度
        # self.ref_boom_angle: float = 0.0
        # self.ref_arm_angle: float = 0.0
        # self.ref_bucket_angle: float = 0.0
        self.ref_swing_angle: float = 0.0
        # self.ref_swing_angle_limit: float = 0.0
        # self.ref_swing_angleMax: float = 190.0
        # self.ref_swing_angle_Min: float = 140.0
        # 挖掘参数角度
        self.ref_bucket_cutting_angle: float = 0.0
        # 抹平铲斗角度
        self.ref_bucket_cutting_angle6: float = 0.0
        # 清台铲斗角度
        # self.ref_bucket_cutting_angle7: float = 0.0
        self.ref_bucket_cutting_angle_stage7 : float = 0.0
        self.current_arm_angle_radian: float = 0.0
        self.real_arm_angle_radian: float = 0.0
        self.wxref_boom_angle: float = 0.0
        self.wxref_arm_angle: float = 0.0
        self.wxref_bucket_angle: float = 0.0
        self.wxref_swing_angle: float = 0.0
        self.record_4_wxref_swing_angle: float = 0.0
        self.record_4_4_wxref_swing_angle: float = 0.0
        self.record_5_wxref_swing_angle: float = 0.0
        
        self.record_2_wxref_swing_angle: float = 0.0
        self.record_2_current_angle_swing_end: float = 0.0
        self.record_4_current_angle_swing_end: float = 0.0
        # [批III B2] amendment_current_angle_swing 已删(解缠角整体退场, 见模块级说明)
        self.record_4_wxref_swing_angle_end: float = 0.0
        # [批II T2] 方向意图锁存状态(P2 无后缀 / P4 带 _4): 长边模式、本次转动总弧长、目标快照
        # 阶段首帧(计数器<1)必重判 → 锁存不会跨阶段泄漏, 故无需在 run() 各重置点额外清零
        self.swing_long_lock_ = False
        self.swing_arc_: float = 0.0
        self.swing_ref_prev_: float = 0.0
        self.swing_long_lock_4 = False
        self.swing_arc_4: float = 0.0
        self.swing_ref_prev_4: float = 0.0
        # [批V] 终点锁存状态(P2 无后缀 / P4 带 _4): 首次进20°置True→本次转动锁死最短,
        #   超调回>20°也不回长边; restart(阶段首帧/retarget)重置False. 阶段首帧必重判→不跨阶段泄漏.
        self.swing_terminal_lock_ = False
        self.swing_terminal_lock_4 = False
        # [批V] 上帧去抖后方向 flag(供 flag_changed 检测): None 表尚未收到, 首帧必重判(restart).
        self.swing_dir_flag_prev_ = None
        self.swing_dir_flag_prev_4 = None
        # [批V-限速] 意图反向输出限速状态(P2 无后缀 / P4 带 _4): 上帧最终 u 与限速激活标志.
        #   恒 flag 下 slew_active 永假 → u 逐位不变; 仅趋近段 flag 改变致方向切换时渐进.
        self.swing_u_prev_ = 0.0
        self.swing_u_prev_4 = 0.0
        self.swing_slew_active_ = False
        self.swing_slew_active_4 = False
        # [批III B2] 纯诊断快照(供 /test_fused_controller_joystick_topic 的 .x/.y):
        #   当前阶段的带符号误差与本次转动弧长. P2/P4 各写一行, **不参与任何控制计算**
        #   (P4 的带符号误差原本只是局部变量 dif_swing_angleadd_4, 发布处取不到).
        self.swing_err_signed_diag: float = 0.0
        self.swing_arc_diag: float = 0.0

        self.record_3_wxref_swing_angle: float = 0.0
        self.record_3_current_angle_swing_end: float = 0.0
        
        self.record_2_wxref_swing_angle_end: float = 0.0

        self.record_7_wxref_swing_angle: float = 0.0
        self.record_7_current_angle_swing_end: float = 0.0
        self.record_7_wxref_swing_angle_end: float = 0.0
        # self.record_1_wxref_swing_angle: float = 0.0
        self.record_4_swing_clockwise_switch=False
        self.current_2_swing_clockwise_switch=False
        self.phase5to4_start_active=False
        self.phase6to2_start_active=False
        self.dif_swing_angle_phase6to2: float = 0.0
        
        self.record_1_state: float = 0.0
        self.record_4_state: float = 0.0
        self.record_5_state: float = 0.0

        self.wxref_boom_angle_orig: float = 0.0
        self.wxref_arm_angle_orig: float = 0.0
        self.wxref_bucket_angle_orig: float = 0.0
        self.wxref_swing_angle_orig: float = 0.0
        self.wxref_limit_swing_angle: float = 0.0
        self.wxref_limit_ad_swing_angle: float = 0.0
        self.wxref_swing_angle_stage2: float = 0.0
        self.wxref_swing_angle_stage2_limit: float = 0.0
        self.wxref_swing_angle_stage2_limit_ad: float = 0.0
        
        
        
    



        self.last_ori_traj_time_: Optional[rospy.Time] = None
        self.wxref_traj_initialized_ = False
        # self.max_rate_up: float = 25.0
        # self.max_rate_down: float = 25.0
        self.dif_bucket_anglepid: float = 0.0
        

        self.real_swing_angle_velocity: float = 0.0
        self.real_swing_angle: float = 0.0
        self.dif_swing_angle: float = 0.0  # 回转角度差值
        self.dif_swing_angleadd: float = 0.0
        self.dif_swing_angle_end: float = 0.0
        self.ref_swing_angle_temp: float = 0.0
        self.dif_bucket_angle: float = 0.0  # 铲斗角度差值
        self.dif_bucket_anglepid3: float = 0.0  # 铲斗角度差值
        self.dif_bucket_anglepid4: float = 0.0  # 铲斗角度差值
        self.dif_bucket_anglepid6: float = 0.0  # 铲斗角度差值
        self.dif_bucket_anglepid7: float = 0.0  # 铲斗角度差值
        self.dif_bucket_anglepid2: float = 0.0  # 铲斗角度差值
        self.dif_arm_anglepid3: float = 0.0  # arm角度差值
        self.dif_arm_anglepid4: float = 0.0  # 铲斗角度差值

        self.dif_arm_anglepid6: float = 0.0  # arm角度差值
        self.dif_boom_anglepid6: float = 0.0  # boom角度差值
        self.dif_arm_anglepid7: float = 0.0  # arm角度差值
    
  
        self.lim_dif_bucket_anglepid3: float = 0.0  # 铲斗角度差值
        self.lim_dif_bucket_anglepid4: float = 0.0  # 铲斗角度差值
        self.lim_dif_arm_anglepid3: float = 0.0  # 斗杆角度差值
        self.lim_dif_arm_anglepid4: float = 0.0  # 斗杆角度差值
        


        self.dif_boom_anglepid3: float = 0.0  # 动臂角度差值
        self.dif_boom_anglepid4: float = 0.0  # 动臂角度差值

        self.seqactionmode: float = 0.0
        self.last_seqactionmode: float | None = None

        # self.feedforward_swing_pilot: float = 0.0
        # self.feedforward_boom_pilot: float = 0.0
        # self.feedforward_arm_pilot: float = 0.0
        # self.feedforward_bucket_pilot: float = 0.0
        self.boom_pilot_fused_data: float = 0.0
        self.arm_pilot_fused_data: float = 0.0
        self.bucket_pilot_fused_data: float = 0.0
        self.swing_pilot_fused_data: float = 0.0

        self.swing_pilot_fused_data_temp: float = 0.0
        self.swing_pilot_fused_data_temp2: float = 0.0
        # self.swing_pilot_fused_data_temp_end: float = 0.0
        self.arm_pilot_fused_data_temp: float = 0.0
        self.arm_pilot_fused_data_temp3: float = 0.0
        self.arm_pilot_fused_data_temp4: float = 0.0
        self.bucket_pilot_fused_data_temp2: float = 0.0
        self.bucket_pilot_fused_data_temp_end: float = 0.0
        self.bucket_pilot_fused_data_temp3: float = 0.0
        self.bucket_pilot_fused_data_temp4: float = 0.0
        self.bucket_pilot_fused_data_temp6: float = 0.0
        self.boom_pilot_fused_data_temp4: float = 0.0

        self.fusion_controller_joystickx: float = 0.0  # 手柄回转信号
        self.fusion_controller_joysticky: float = 0.0  # 手柄动臂信号
        self.fusion_controller_joystickz: float = 0.0  # 手柄斗杆信号
        self.fusion_controller_joystickw: float = 0.0  # 手柄铲斗信号
        # 新增6阶段参数
        self.bucket_truck_distance: float = 0.0
        self.bucket_ground_distance: float = 0.0

        self.calculate_boom3_pilot: float = 0.0


        self.calculate_arm_pilot: float = 0.0
        self.calculate_bucket_pilot: float = 0.0
        self.calculate_arm4_pilot: float = 0.0
        self.wxref_arm_angle_after_filter: float = 0.0
        self.digpoint_angle: float = 0.0
        self.clean_digpoint_angle: float = 0.0      # /clean_digPoint 的 x：清台阶段挖掘点
        self.clean_digpoint_received: bool = False  # /clean_digPoint 是否已收到有效数据
        # self.wxref_arm_angle_after_filter= None
        self.last_sys_sco_traj_time_: rospy.Time | None = None
        # 新增7阶段参数

        self.rate_limit = RateLimitConfig()
        

        self.k_p: float = 0.0  # PD比例增益
        self.k_d: float = 0.0  # PD微分增益
        self.error: float = 0.0  # 上上一次的误差（用于微分计算）
        self.prev_error: float = 0.0  # 上一次误差

        # self.integral_reset_threshold: float = 50.0                    # PD比例增益
        self.integral_bucket_error: float = 0.0                    # PD微分增益
        # self.max_integral: float = 0.0
        # self.min_integral: float = -400.0      # 上上一次的误差（用于微分计算）
        # self.k_i_bucket: float = 2             # 上一次误差
        # self.k_i_swing: float = 2  
        # self.combined_output: float = 0.0
        # self.integral_reset_threshold_swing: float = 50.0 
        # self.k_i_swing: float = 2  
        self.swing_integral_control: float = 0.0
        self.swing_integral_control_4: float = 0.0
        self.swing_integral_control_7: float = 0.0
        # self.integral_bucket_error: float = 0.0
        self.integral_swing_error: float = 0.0
        # self.integral_swing_error_limt: float = 0.0
        # self.integral_control_limt

        self.output: float = 0.0
        self.maxOutput: float = 1000.0
        self.PIDOutPut: float = 0.0
        self.swing_input_points: list[float] = []  # 回转输入点
        self.swing_output_points: list[float] = []  # 回转输出点

        self.prev_diff_current_between_ref: float = 0.0  # 上一循环的-挖机航向角与车尾角差值
        self.prev_angle: float = 0.0       # 上一循环的-挖机航向角
        self.p_prev_angle: float = 0.0       # 上-上一循环的-挖机航向角
        self.EPSILON: float = 1e-3     #容差
        # = dengzhihong #
        # = hukaiting 
        self.ef_tip_rotation_x: float = 0.0
        self.ef_tip_rotation_y: float = 0.0
        self.ef_tip_rotation_z: float = 0.0

        self.excavator_state_msg = Int32()      #std_msgs::Int32()
        self.excavator_state_flag = Bool()      #std_msgs::Bool()
        self.excavator_state.data = 0
        self.excavator_state_flag.data = False

        self.bucket_attitude_angle_threshold: float | None = None
        self.max_bucket_joint_angle: float | None  = None
        self.min_bucket_joint_angle: float | None  = None
        self.rtk_heading: float = 0.0
        self.dig_rtk_heading_angle: float = 0.0
        self.vehicle_pitch: float = 0.0
        self.dig_vehicle_pitch: float = 0.0
        self.data_mutex= threading.Lock()

        self.dig_flag: bool = True
        self.delta_dig_pitch: float | None = None
        self.angular_velocity = Float32()
        self.angular_velocity.data = 0.0
        self.joint_angles: Optional[Quaternion] = None
        self.max_upping_z: float = 0.0
        self.swivel_angle: Float32 | None = Float32()
        self.swivel_angle.data = 0.0
        self.dig_xyz: Point | None = Point()
        self.delta_dig_distance: float | None = None    #Threshold for significant change in distance

        self.working_alt_down: float = 0.0              # 铲斗工作的绝对高程下限
        self.INITIALIZING_FLAG: bool = False
        self.bucket_point_stamped: PointStamped | None = PointStamped()    #geometry_msgs::PointStamped
        self.grid_map_: GridMap | None = None


        self.swivel_angle_flag: bool = True
        self.cutting_angle: float = 0.0             # 铲斗角度阈值
        self.delta_bucket_angles: float = 0.0
        self.pre_bucket_angles: float = 0.0
        # = hukaiting #
        
        # === xiongyan
        # 前馈关闭角度限制
        # self.ff_limit_swing_: float = 10.0
        # self.ff_limit_boom_: float = 10.0
        # self.ff_limit_arm_: float = 10.0
        # self.ff_limit_bucket_: float = 10.0
        # 手柄前馈
        # self.u_swing_feedforward_: float = 0.0
        # self.u_boom_feedforward_: float = 0.0
        # self.u_arm_feedforward_: float = 0.0
        # self.u_bucket_feedforward_: float = 0.0
        # 手柄前馈
        # self.u_swing_feedforward_sub_: float = 0.0
        # self.u_boom_feedforward_sub_: float = 0.0
        # self.u_arm_feedforward_sub_: float = 0.0
        # self.u_bucket_feedforward_sub_: float = 0.0
        # 反馈角度
        self.current_angle_boom_: float = 0.0
        self.current_angle_arm_: float = 0.0
        self.current_angle_bucket_: float = 0.0
        self.current_angle_MNQ_: float = 0.0
        # 反馈角速度
        self.current_vpitch_boom_: float = 0.0
        self.current_vpitch_arm_: float = 0.0
        self.current_vpitch_bucket_: float = 0.0
        # 反馈回转
        self.current_angle_swing_: float = 0.0
        self.current_velovity_swing_: float = 0.0
        # 目标角度
        # self.target_angle_swing_: float = 0.0
        # self.target_angle_boom_: float = 0.0
        # self.target_angle_arm_: float = 0.0
        # self.target_angle_bucket_: float = 0.0
        # 卸载点角度
        self.unload_angle_: float = 0.0
        # MPC开关
        self.mpc_switch_: bool = False
        self.mpc_switch2_: bool = False
        # 航向360-0跳变翻转 开关

        self.swing_clockwise_switch: bool = False

        # 提升阶段动臂最大角度
        self.load_traj_max_boom_: float = 0.0

        # 中值滤波缓存
        # self.window_: Deque[float] = deque()

        # 提升阶段末端角度  ### 上游规划发送
        # self.target_angle_swing_3_: float = 0.0
        self.target_angle_boom_3_: float = 8.0
        # self.target_angle_arm_3_: float = -120
        # self.target_angle_bucket_3_: float = 0.0

        ## u_fused输出  ##############################
        self.u_swing_fused_: float = 0.0
        self.u_boom_fused_: float = 0.0
        self.u_arm_fused_: float = 0.0
        self.u_bucket_fused_: float = 0.0

        # bool target_received_; // 目标关节角度是否接收
        # bool current_received_; // 当前关节角度是否接收

        self.loop_rate_: int | None = None  # 循环频率
        self.last_time_: rospy.rostime.Time | None = None  # 上一次时间
        # self.u_arm_smooth_: float = 0.0
        self.k_: float = 4.0  # 积分增益，越大响应越快
        self.dt_: float = 0.02  # 控制周期（100Hz）
 
        self.stop_swing_angle_flag_: bool = False
        self.phase4_start_active: bool = False
        self.current_swing_angle_: float = 0.0
        self.bucket_is_upper_truck: bool = False
        self.sub_boom_enu: rospy.Subscriber | None = None
        self.sub_bucket_enu: rospy.Subscriber | None = None
        self.sub_truck_enu: rospy.Subscriber | None = None
        self.sub_truck_swive_angle: rospy.Subscriber | None = None
        self.delta_target_sub_current_angle_boom: float | None = None
        self.bucket_azimuth_angle: float = -180.0  # 铲斗方位角
        self.rtk_uu: float = 0.0
        # self.stop_dig_up_boom_flag: bool = False
        self.BUCKET_ANGLE_MIN: float = -116.0  # -116 * M_PI / 180
        self.BUCKET_ANGLE_MAX: float = 47.0  # 47 * M_PI / 180
        self.truck_swive_data_angle: float = 0.0
        self.raw_angle_bkt: float = 0.0
        self.bucket_attact_terrain_flag: bool = False
        self.ref_angle_swing_: float = 0.0
        self.diff_angle_swing_: float = 0.0
        self.unload_bucket_angle_limit_: float = 25.0
        self.unload_bucket_reach_target_angle_flag_: bool = False
        self.min_dig_swivel_angle_: float = 145.0  # 挖掘区域的最小航向角
        self.boom_enu_point: SinglePoint = SinglePoint()  # 铲斗端点位置
        self.bucket_enu_point: SinglePoint = SinglePoint()  # bucket端点位置
        self.truck_enu_point: SinglePoint = SinglePoint()  # 矿卡全局位置

        # self.max_delta_u_boom_: float = 40.0  # 新增变量：定义动臂手柄变化率的最大允许值
        # self.previous_u_boom_fused_ = 0.0  # 新增变量：记录前一个控制变量的值
        self.max_delta_u_arm_ = 15.0  # 新增变量：定义斗杆手柄变化率的最大允许值
        self.previous_u_arm_fused_ = 0.0  # 新增变量：记录前一个控制变量的值
        # self.max_delta_u_bucket_: float = 50.0  # 新增变量：定义铲斗手柄变化率的最大允许值
        # self.previous_u_bucket_fused_: float = 0.0  # 新增变量：记录前一个控制变量的值
        self.distance_bucket_point_and_ground=0.0
        # self.High_Slow_Switch_Values_to_bucket=0.0  # 回转限制铲斗
    

        # 新增PID部分变量
        self.ref_swing_angle_temp: float = 0.0
        self.dif_swing_angleadd: float = 0.0
        self.dif_swing_angle: float = 0.0
        self.dif_swing_angle_end: float = 0.0
        self.swing_pilot_fused_data_temp: float = 0.0
        self.swing_pilot_fused_data_temp2: float = 0.0
        # self.swing_pilot_fused_data_temp_end: float = 0.0
        self.calculate_swing_speed_fast_slow_: float = 0.0
        self.calculate_swing_speed_fast_slow_4: float = 0.0
        # [批III A] 已删死变量: record_current_angle_swing_(P2快照) / High_Slow_Switch_Values / _4 / _4_5
        #   —— 批III M1 后快慢判定只用 |e| 与 arc, 这些中点变量全文件只写不读(已逐处核实).
        # [批III B2] record_current_angle_swing_4(P4 入口 amendment 快照)亦已删:
        #   诊断 .y 改指向 swing_arc_diag(本次转动弧长), 不再需要该快照.
        # 新增arm_picth变量26.0125        
        self.arm_pitch: float = 0.0
        self.safety_counter = 0
        # 功能安全
        self.heartbeat = 0      # 0-255 心跳
        self.error_code = 0     # 0-7   错误代码
        self.fault_lock= threading.Lock()

        # 平地阶段(6阶段)PID控制
        self.boomPID_6 = FlatBoomPidController(kp=1000.0, ki=500.0, kd=0.0)

        # 提升卸载阶段计时器，用于区分是否是提升阶段还是卸载阶段
        # self.prev_seqactionmode = None      # 记录上一帧的模式
        self.prev_seqactionmode: float = 0.0 
        self.seqactionmodewx: float = 0.0   #王杏转发阶段
        
        # self.phase4_start_time = None       # 进入阶段4 的时间戳
        self.phase4_start_time: float = 0.0
        self.phase4_timer_active = False    # 是否正在阶段4 计时
        
        # 新增变量
        self.unload_local_point: PointStamped | None = PointStamped()  # geometry_msgs::PointStamped
        self.unload_local_pointdzh: PointStamped | None = PointStamped()  # geometry_msgs::PointStamped
        self.unload_local_point_2: PointStamped | None = PointStamped()  # geometry_msgs::PointStamped
        self.unload_point_received: bool = False    # /truck_center_unloadpoint 是否已收到有效数据
        self.unload_point_2_received: bool = False  # /truck_center_unloadpoint_2 是否已收到有效数据

        # /Sys_RGp_Unload 卸载点（只使用 X、Y 坐标）
        self.sys_unload_point_x: float = 0.0
        self.sys_unload_point_y: float = 0.0
        self.sys_unload_local_point: PointStamped | None = PointStamped()  # 转换到本体坐标系后的卸载点
        self.sys_unload_angle_: float = 0.0         # 由 X、Y 计算出的卸载点回转角度
        self.sys_unload_point_received: bool = False  # /Sys_RGp_Unload 是否已收到有效数据

        self.delta_unload_distance: float = 0.0
        self.unload_truck_full_flag_: bool = False
        self.truck_unload_pose_info_z:  float = 0.0

        # YAML 加载参数
        # 抹平高度参数
        self.stage6_bridge_the_gap: float = 0.0
        #齿尖距离矿卡修正参数     gridmap_avg_z
        self.gridmap_height_err: float = 0.0
        # 动臂铰点距离履带底部位置
        self.base_height: float = 0.0
        self.model_config: float = 0.0
        self.delta_local_unload_ground = PointStamped()
        self.delta_local_unload_ground.header.frame_id = 'base'
        # delta_local_unload_ground.point.z 的滑动均值滤波缓冲区, 窗口大小10
        self.unload_ground_z_buffer: Deque[float] = deque(maxlen=5)


    def _init_ros_interfaces(self):
        self.nh = rospy.get_param('~', {})

        self.bucket_attitude_angle_threshold = rospy.get_param('/bucket_attitude_angle_threshold', 2.4) 
        self.max_bucket_joint_angle = rospy.get_param('/max_bucket_joint_angle', 0.8)
        self.min_bucket_joint_angle = rospy.get_param('/min_bucket_pitch_angle', -0.8)
        self.max_bucket_joint_angle = 0.0
        self.delta_dig_pitch = rospy.get_param('/delta_dig_pitch', 3.0)
        self.delta_dig_distance = rospy.get_param('/delta_dig_distance', 1.0)
        self.working_alt_down = rospy.get_param('/working_alt_down', 0.0)
        self.cutting_angle = rospy.get_param('/dig_cutting_angle', 0.0)
        self.delta_unload_distance = rospy.get_param('/delta_unload_distance', 0)
        self.unload_height_offset = rospy.get_param('/unload_height_offset')
        while not rospy.has_param('/GP2mid/rear_cable_deg'):
            rospy.loginfo("Waiting for params")
            rospy.sleep(0.5)
        self.rear_cable_deg = rospy.get_param('/GP2mid/rear_cable_deg', 120.0)
        self.record_7_wxref_swing_angle = rospy.get_param('/GP2mid/front_lane_deg', 120.0)
        print("rear_cable_deg: {}".format(self.rear_cable_deg))
        self.angle_cable_lb_deg  = (self.rear_cable_deg - 50)%360
        self.angle_cable_ub_deg = (self.rear_cable_deg + 50)%360
        # print(f"angle_cable_ub_deg----angle_cable_ub_deg:{self.angle_cable_ub_deg}")
        # 抹平高度参数
        self.stage6_bridge_the_gap= rospy.get_param('/stage6_bridge_the_gap', 0.2)
        # print(f"抹平高度参数----stage6_bridge_the_gap:{self.stage6_bridge_the_gap}")
        #齿尖距离矿卡修正参数     gridmap_avg_z
        self.gridmap_height_err =  rospy.get_param('/gridmap_height_err', 0.0)
        self.base_height=  rospy.get_param('/base_height', 2.7)
        self.ref_bucket_cutting_angle = rospy.get_param('/ref_bucket_cutting_angle', 5)
        self.ref_bucket_cutting_angle_stage7 =rospy.get_param('/ref_bucket_cutting_angle_stage7', 0)
        self.model_config =rospy.get_param('/model_config', 0)
        print(f"0000000000   model_config:{self.model_config}")
        

        # rospy.loginfo("\033[1;31mInitialized action_data_fusion_node Node, parameters as follows:\033[0m")
        # rospy.loginfo("\033[1;33mbucket_attitude_angle_threshold: %f\033[0m", self.bucket_attitude_angle_threshold)
        # rospy.loginfo("\033[1;33mbucket_joint_angle: %f\033[0m", self.max_bucket_joint_angle)
        # rospy.loginfo("\033[1;33mmin_bucket_joint_angle: %f\033[0m", self.min_bucket_joint_angle)
        # rospy.loginfo("\033[1;33mdelta_dig_pitch: %f\033[0m", self.delta_dig_pitch)
        # rospy.loginfo("\033[1;33mdelta_dig_distance: %f\033[0m", self.delta_dig_distance)
        # rospy.loginfo("\033[1;33mworking_alt_down: %f\033[0m", self.working_alt_down)
        # rospy.loginfo("\033[1;33mcutting_angle: %f\033[0m", self.cutting_angle)

        self.pub_excavator_state = rospy.Publisher('/excavator_state', Int32, queue_size=1)
        self.pub_excavator_state_flag = rospy.Publisher('/excavator_state_flag', Bool, queue_size=1)
        self.pub_angular_velocity = rospy.Publisher('/angular_velocity', Float32, queue_size=1)
        self.pub_swivel_angle = rospy.Publisher('/swivel_angle', Float32, queue_size=1)
        self.pub_bucket_point = rospy.Publisher('/bucket_terrain_delta_position', PointStamped, queue_size=1)
        self.pub_bucket_real_point = rospy.Publisher('/bucket_real_position', PointStamped, queue_size=1)
        self.pub_unload_truck_full_flag = rospy.Publisher('/FlagTruckFull', Bool, queue_size=1)
        self.sub_ori_traj = rospy.Subscriber('/Sys_SCo_Traj', Pose, self.oriDeviceTrajCallback, queue_size=1)
        self.sub_ori_traj_stage2 = rospy.Subscriber('/2stage_traj_topic', Pose, self.stage2_TrajCallback, queue_size=1)
        self.sub_digpoint_angle = rospy.Subscriber('/Sys_RGp_SwWkAgl', Point, self.DigPoint_angleCallback, queue_size=1)
        self.sub_clean_digpoint = rospy.Subscriber('/clean_digPoint', Quaternion, self.clean_digPointCallback, queue_size=1)  # x：清台阶段挖掘点
        # self.action_data_pid_pub = rospy.Publisher('/pid_controller_joystick_topic', Quaternion, queue_size=10)
        self.u_fused_pub_ = rospy.Publisher('/fused_controller_joystick_topic', Quaternion, queue_size=1000)
        self.test_u_fused_pub_ = rospy.Publisher('/test_fused_controller_joystick_topic', Quaternion, queue_size=1000)
        self.sub_joint_angles = rospy.Subscriber('/joints_angle', Quaternion, self.joint_angles_callback, queue_size=1)
        self.sub_rtk_data = rospy.Subscriber('/rtk_can_msg', rtk_cgi610, self.ENUDataTopicCallback, queue_size=1)
        self.sub_max_upping_z = rospy.Subscriber('/loadTraj_maxZ', Float32, self.max_upping_z_callback, queue_size=1)
        self.sub_max_boom_angle = rospy.Subscriber('/loadTraj_maxBoom', Float32, self.max_boom_angle_callback, queue_size=1)
        self.sub_ef_tip_rotation = rospy.Subscriber('/RealBktPosXYZ', Point, self.EFTipRotationTopicCallback, queue_size=1)
        self.sub_grid_map = rospy.Subscriber('/excavation_gridmap1', GridMap, self.grid_map_callback, queue_size=1)

        self.joint_velocity_sub = rospy.Subscriber('/joint_velocity', Quaternion, self.joint_velocityTopicCallback, queue_size=10)
        self.Swing_clockwise_switch_sub = rospy.Subscriber('/swing_clockwise_flag', Bool, self.swing_clockwise_flag_TopicCallback, queue_size=1)
        self.Mpc_Switch_sub = rospy.Subscriber('/Mpc_Switch', Bool, self.Mpc_SwitchTopicCallback, queue_size=1)
        self.Mpc_Switch2_sub = rospy.Subscriber('/Mpc_Switch2', Bool, self.Mpc_Switch2TopicCallback, queue_size=1) #清台功能
        # self.Ref_angle_sub = rospy.Subscriber('/Sys_SCo_RefDeviceTraj', Pose, self.Ref_angleTopicCallback, queue_size=1)
        # self.controller_joystick_topic_lstm_sub = rospy.Subscriber('/controller_joystick_topic_lstm', Quaternion, self.controller_joystick_topic_lstmTopicCallback, queue_size=1)
        self.Sys_SeqAction_sub = rospy.Subscriber('/Sys_SeqAction', Float64, self.Sys_SeqActionTopicCallback, queue_size=1)
        self.SwingTopic_sub = rospy.Subscriber('/Swing_topic', Point, self.SwingTopicCallback, queue_size=1)
        self.heading2swing_topic_sub = rospy.Subscriber('/heading2swing_topic', Float32, self.heading2swingCallback, queue_size=1)
        # self.controller_joystick_sub = rospy.Subscriber('/controller_joystick_topic', Quaternion, self.controller_joystick_topicCallback, queue_size=1)
        # self.controller_PID_U0_sub = rospy.Subscriber('/U0', Quaternion, self.controller_PID_U0_topicCallback, queue_size=1)


        #  新增的卸载点订阅
        self.sub_unload_point = rospy.Subscriber('/truck_center_unloadpoint', Quaternion, self.unload_point_callback, queue_size=1) # X轴：正北 Y轴：正西
        self.sub_unload_point_2 = rospy.Subscriber('/truck_center_unloadpoint_2', Quaternion, self.unload_point_2_callback, queue_size=1) # X轴：正北 Y轴：正西
        self.sub_sys_rgp_unload = rospy.Subscriber('/Sys_RGp_Unload', Quaternion, self.Sys_RGp_UnloadCallback, queue_size=1)  # 读取 X、Y 用于计算卸载点
        self.delta_local_unload_ground_pub = rospy.Publisher('/delta_local_unload_ground', PointStamped, queue_size=1)
        self._rear_angle = rospy.Subscriber('/dig_region_reference_angles', Point, self.rear_cableCallback, queue_size=1)
        self.truck_unload_pose_info_sub = rospy.Subscriber('/truck_pose_topic',PoseStamped, self.truck_unload_pose_info_callback, queue_size=100)



        # self.u_feedforward_sub_ = rospy.Subscriber('/u_feedforward', Quaternion, self.u_feedforwardCallback, queue_size=1000)
        # self.ff_limit_sub_ = rospy.Subscriber('/ff_limit', Quaternion, self.ff_limitCallback, queue_size=1000)
        self.current_vpitch_sub_ = rospy.Subscriber('/joints_velocity', Quaternion, self.current_vpitch_msgCallback, queue_size=1000)
        # self.target_angle_sub_ = rospy.Subscriber('/target_angle', Pose, self.target_angleCallback, queue_size=1000)
        # self.dig_end_angle_sub_ = rospy.Subscriber('/UT_debugStartJoint', Pose, self.target_angle_3Callback, queue_size=1000)
        # rospy.loginfo("\033[1;33m excav control node init success:\033[0m")

        self.sub_boom_enu = rospy.Subscriber('/boom_anchor_enu', SinglePoint, self.boom_enu_callback, queue_size=1000)
        self.sub_bucket_enu = rospy.Subscriber('/ef_tip_enu_1', SinglePoint, self.bucket_enu_callback, queue_size=1000)
        self.sub_truck_enu = rospy.Subscriber('/truck_enu', SinglePoint, self.truck_enu_callback, queue_size=1000)
        self.sub_truck_swive_angle = rospy.Subscriber('/truck_swive_angle', Float32, self.truck_swive_callback, queue_size=1000)
        self.sub_arm_imu_topic = rospy.Subscriber('/imu_topic_arm', imu_syd, self.arm_imu_topic_callback, queue_size=1000)

        self.sub_vehicle_imu_topic = rospy.Subscriber('/imu_topic_vehicle', imu_syd, self.imuvehicleTopicCallback, queue_size=1000)

        self.loop_rate_ = 50
        self.last_time_ = rospy.Time.now()


    def DigPoint_angleCallback(self, msg: Point): 
        # self.current_angle_swing_ = msg.x
        self.digpoint_angle = self.normalize_angle(msg.x)  # [批II T1] 统一归一化到[0,360)

        # print(f"挖掘点角度digpoint_angle:{self.digpoint_angle}")

    def clean_digPointCallback(self, msg: Quaternion):
        """/clean_digPoint：x 为清台阶段挖掘点"""
        self.clean_digpoint_angle = self.normalize_angle(msg.x)  # [批II T1]
        self.clean_digpoint_received = True
        # print(f"清台阶段挖掘点clean_digpoint_angle:{self.clean_digpoint_angle}")

    def rear_cableCallback(self, msg: Point):
        # [批II T1] 线缆角统一归一化(lb/ub 下方仍 %360, 幂等)
        self.record_7_wxref_swing_angle = self.normalize_angle(msg.x)
        self.rear_cable_deg = self.normalize_angle(msg.y)
        print("self.rear_cable_deg = msg.y {}".format(self.rear_cable_deg))
        self.angle_cable_lb_deg  = (self.rear_cable_deg - 5)%360
        self.angle_cable_ub_deg = (self.rear_cable_deg + 5)%360

    def joint_angles_callback(self, msg: Quaternion):
        with self.data_mutex:
            if self.joint_angles is not None:
                self.pre_bucket_angles = self.joint_angles.z
            self.joint_angles = msg
            self.delta_bucket_angles = self.pre_bucket_angles - msg.z

            self.current_angle_boom_ = msg.x
            self.current_angle_arm_ = msg.y
            self.current_angle_bucket_ = msg.z
            self.current_angle_MNQ_ = msg.w
            self.current_arm_angle_radian = self.current_angle_arm_ * math.pi / 180.0

            # calculateBucketReference(current_arm_angle_radian)*180/M_PI;; 
            self.calculateBucketRef()

            self.pub_excavator_state.publish(self.excavator_state)
            self.pub_excavator_state_flag.publish(self.excavator_state_flag)
            self.pub_angular_velocity.publish(self.angular_velocity)

    def ENUDataTopicCallback(self, msg: rtk_cgi610):
        with self.data_mutex:
            self.rtk_heading = msg.heading
            self.rtk_uu = msg.uu
            # self.angular_velocity.data = msg.ang_z
            if self.swivel_angle_flag:
                self.dig_rtk_heading_angle = msg.heading

            self.swivel_angle.data = -msg.heading + 180.0
            if self.swivel_angle.data <= 0.0:
                self.swivel_angle.data += 360.0

    def max_upping_z_callback(self, msg: Float32):
        self.max_upping_z = msg.data

    def max_boom_angle_callback(self, msg: Float32):
        self.load_traj_max_boom_ = msg.data

    def truck_unload_pose_info_callback(self, msg: PoseStamped):
        self.truck_unload_pose_info_z = msg.pose.position.z
    
    def unload_point_callback(self, msg: Quaternion):
        self.delta_unload_distance = rospy.get_param('/delta_unload_distance', 0)
        self.unload_local_point.header.stamp = rospy.Time.now()
        self.unload_local_pointdzh.point.x = msg.x  #   原始
        self.unload_local_pointdzh.point.y = msg.y
        self.unload_local_pointdzh.point.z = msg.z
        self.unload_local_point.point.x = -msg.y  #  8.21
        self.unload_local_point.point.y = msg.x
        self.unload_local_point.point.z = msg.z
        self.unload_point_received = True

    def unload_point_2_callback(self, msg: Quaternion):
        self.unload_local_point_2.header.stamp = rospy.Time.now()
        self.unload_local_point_2.point.x = -msg.y  #   原始   3.027 -2.445
        self.unload_local_point_2.point.y = msg.x
        self.unload_local_point_2.point.z = msg.z
        self.unload_point_2_received = True

    def Sys_RGp_UnloadCallback(self, msg: Quaternion):
        """/Sys_RGp_Unload：读取 X、Y 坐标，用于计算卸载点"""
        self.sys_unload_point_x = msg.x
        self.sys_unload_point_y = msg.y
        # 与 /truck_center_unloadpoint 保持一致的坐标转换
        self.sys_unload_local_point.header.stamp = rospy.Time.now()
        self.sys_unload_local_point.point.x = -msg.y
        self.sys_unload_local_point.point.y = msg.x
        # 由原始 X、Y 计算卸载点回转角度
        self.sys_unload_angle_ = self.normalize_angle(math.atan2(-msg.y, -msg.x) * 180.0 / math.pi)
        self.sys_unload_point_received = True
        print(f"卸载点角度sys_unload_angle_:{self.sys_unload_angle_}")


    def EFTipRotationTopicCallback(self, msg):
        if hasattr(msg, 'point'):
            self.ef_tip_rotation_x = msg.point.x
            self.ef_tip_rotation_y = msg.point.y
            self.ef_tip_rotation_z = msg.point.z
        else:
            self.ef_tip_rotation_x = msg.x
            self.ef_tip_rotation_y = msg.y
            # self.ef_tip_rotation_z = msg.z - 0.9
            self.ef_tip_rotation_z = msg.z 

        # bucket_position_0 = -self.ef_tip_rotation_y
        # bucket_position_1 = self.ef_tip_rotation_x
        # bucket_position_2 = self.ef_tip_rotation_z
       
        # 原转换方式  将朱安源的转换到栅格地图坐标系下  0722修改
        bucket_position_0 = -self.ef_tip_rotation_y
        bucket_position_1 = self.ef_tip_rotation_x
        bucket_position_2 = self.ef_tip_rotation_z

        self.bucket_point_stamped.header.frame_id = 'base'
        self.bucket_point_stamped.header.stamp = rospy.Time.now()
        self.bucket_point_stamped.point.x = bucket_position_0
        self.bucket_point_stamped.point.y = bucket_position_1
        self.bucket_point_stamped.point.z = bucket_position_2

        if not hasattr(msg, 'point'):
            self.pub_bucket_real_point.publish(self.bucket_point_stamped)

    def grid_map_callback(self, msg: GridMap):
        with self.data_mutex:
            self.grid_map_ = msg
        self.excavator_state_process_data()

    def joint_velocityTopicCallback(self, msg: Quaternion):
        self.real_boom_angle_velocity = msg.y
        self.real_arm_angle_velocity = msg.z
        self.real_bucket_angle_velocity = msg.w

    def Mpc_SwitchTopicCallback(self, msg: Bool):
        self.mpc_switch_ = msg.data
    def Mpc_Switch2TopicCallback(self, msg: Bool):
        self.mpc_switch2_ = msg.data
    def swing_clockwise_flag_TopicCallback(self, msg: Bool):
        raw = bool(msg.data)
        self.swing_clockwise_switch = raw
        # [批V] 方向去抖: 首帧立即采纳(不延迟起始方向); 之后方向**改变**需连续
        #   SWING_FLAG_DEBOUNCE_N 次同值回调才采纳, 滤单帧误发/毛刺.
        #   去抖值懒初始化(不入 __init__): 控制器以 getattr 回退 raw, 离线测试恒 flag 零差异.
        if not hasattr(self, 'swing_flag_debounced_'):
            self.swing_flag_debounced_ = raw
            self.swing_flag_cand_ = raw
            self.swing_flag_cand_n_ = 0
        elif raw == self.swing_flag_debounced_:
            self.swing_flag_cand_ = raw
            self.swing_flag_cand_n_ = 0
        else:
            if raw == self.swing_flag_cand_:
                self.swing_flag_cand_n_ += 1
            else:
                self.swing_flag_cand_ = raw
                self.swing_flag_cand_n_ = 1
            if self.swing_flag_cand_n_ >= SWING_FLAG_DEBOUNCE_N:
                self.swing_flag_debounced_ = raw
                self.swing_flag_cand_n_ = 0
        # printf("self.swing_clockwise_switch:\n",self.swing_clockwise_switch)

    # def Ref_angleTopicCallback(self, msg: Pose):
    #     self.ref_swing_angle_limit = msg.orientation.x
    #     self.ref_boom_angle = msg.orientation.y
    #     self.ref_arm_angle = msg.orientation.z
    #     self.ref_bucket_angle = msg.orientation.w

    # def controller_joystick_topic_lstmTopicCallback(self, msg: Quaternion):
    #     self.feedforward_swing_pilot = msg.x
    #     self.feedforward_boom_pilot = msg.y
    #     self.feedforward_arm_pilot = msg.z
    #     self.feedforward_bucket_pilot = msg.w

    def Sys_SeqActionTopicCallback(self, msg: Float64):
        self.seqactionmode = msg.data

    def SwingTopicCallback(self, msg: Point):
        # self.current_angle_swing_ = msg.x
        self.current_velovity_swing_ = msg.y
        self.ref_angle_swing_ = self.normalize_angle(msg.z)  # [批II T1]
    def heading2swingCallback(self, msg: Float32):
        # [批II T1] 当前角归一化: 线缆功能安全扇区判据与 amendment 分段阈值均假设 cur∈[0,360)
        self.current_angle_swing_ = self.normalize_angle(msg.data)
        # print(f"current_angle_swing_:{self.current_angle_swing_}")


        

    # def controller_joystick_topicCallback(self, msg: Quaternion):
    #     self.fusion_controller_joystickx = msg.x
    #     self.fusion_controller_joysticky = msg.y
    #     self.fusion_controller_joystickz = msg.z
    #     self.fusion_controller_joystickw = msg.w
    
    def stage2_TrajCallback(self, msg: Pose):
        self.wxref_swing_angle_stage2_limit= msg.orientation.x
        # [批II T1] 单步±360 改为 %360 全归一化(该变量当前无读者, 防御性一致化)
        self.wxref_swing_angle_stage2_limit_ad = self.normalize_angle(self.wxref_swing_angle_stage2_limit)
        self.wxref_swing_angle_stage2 = self.wxref_swing_angle_stage2_limit_ad
        # print(f"回调输出2阶段wxref_swing_angle_stage2:{self.wxref_swing_angle_stage2}")

    def oriDeviceTrajCallback(self, msg: Pose):
        self.bucket_truck_distance= msg.position.x    #铲斗与矿卡上表面距离
        self.bucket_ground_distance= msg.position.y    #铲斗
        self.seqactionmodewx = msg.position.z 
        # print(f"王杏转发阶段seqactionmodewx:{self.seqactionmodewx}")
        # self.wxref_swing_angle = msg.orientation.x
        # self.wxref_boom_angle = msg.orientation.y
        # self.wxref_arm_angle = msg.orientation.z
        # self.wxref_bucket_angle = msg.orientation.w
        now = rospy.Time.now()
        dt = self.dt_
        if self.last_ori_traj_time_ is not None:
            dt_meas = (now - self.last_ori_traj_time_).to_sec()
            if dt_meas > 0.0 and dt_meas < 1.0:
                dt = dt_meas
        self.last_ori_traj_time_ = now

        if not self.wxref_traj_initialized_:
            self.wxref_limit_swing_angle = msg.orientation.x
            self.wxref_boom_angle = msg.orientation.y
            self.wxref_arm_angle = msg.orientation.z
            self.wxref_bucket_angle = msg.orientation.w
            self.wxref_traj_initialized_ = True
        self.wxref_limit_swing_angle = msg.orientation.x

        # [批II T1] 上游实测越界(swing_slow.bag: -92.02~389.47, 505/1216帧≥360):
        # 单步±360 改为 %360 全归一化(顺带修 C 缺口[360,540]);
        # 原始值保留在 wxref_limit_swing_angle 供诊断
        self.wxref_limit_ad_swing_angle = self.normalize_angle(self.wxref_limit_swing_angle)
        self.wxref_swing_angle = self.wxref_limit_ad_swing_angle


        # self.wxref_swing_angle_orig= msg.orientation.x
        self.wxref_boom_angle_orig= msg.orientation.y
        self.wxref_arm_angle_orig= msg.orientation.z
        self.wxref_bucket_angle_orig= msg.orientation.w
  
        # self.wxref_swing_angle = rate_limit_filter(self.wxref_limit_ad_swing_angle, self.wxref_swing_angle, dt, self.rate_limit.swing.up, self.rate_limit.swing.down)
        self.wxref_boom_angle = rate_limit_filter(msg.orientation.y, self.wxref_boom_angle, dt, self.rate_limit.boom.up, self.rate_limit.boom.down)
        self.wxref_arm_angle = rate_limit_filter(msg.orientation.z, self.wxref_arm_angle, dt, self.rate_limit.arm.up, self.rate_limit.arm.down)
        self.wxref_bucket_angle = rate_limit_filter(msg.orientation.w, self.wxref_bucket_angle, dt, self.rate_limit.bucket.up, self.rate_limit.bucket.down)
        # print(f"回调输出wxref_swing_angle:{self.wxref_swing_angle}")
        # print(f"wxref_limit_swing_angle:{self.wxref_limit_swing_angle}")


    # def controller_PID_U0_topicCallback(self, msg: Quaternion):
    #     self.k_p = msg.x
    #     self.k_d = msg.y
    #     self.maxOutput = msg.z

    # def u_feedforwardCallback(self, msg: Quaternion):
    #     self.u_swing_feedforward_sub_ = msg.x
    #     self.u_boom_feedforward_sub_ = msg.y
    #     self.u_arm_feedforward_sub_ = msg.z
    #     self.u_bucket_feedforward_sub_ = msg.w

    # def ff_limitCallback(self, msg: Quaternion):
    #     self.ff_limit_swing_ = msg.x
    #     self.ff_limit_boom_ = msg.y
    #     self.ff_limit_arm_ = msg.z
    #     self.ff_limit_bucket_ = msg.w

    def current_vpitch_msgCallback(self, msg: Quaternion):
        self.current_vpitch_boom_ = msg.y
        self.current_vpitch_arm_ = msg.z
        self.current_vpitch_bucket_ = msg.w

    # def target_angleCallback(self, msg: Pose):
    #     self.target_angle_swing_ = msg.orientation.x
    #     self.target_angle_boom_ = msg.orientation.y
    #     self.target_angle_arm_ = msg.orientation.z
    #     self.target_angle_bucket_ = msg.orientation.w

    # def target_angle_3Callback(self, msg: Pose):
    #     self.target_angle_swing_3_ = msg.orientation.x
    #     self.target_angle_boom_3_ = msg.orientation.y
    #     self.target_angle_arm_3_ = msg.orientation.z
    #     self.target_angle_bucket_3_ = msg.orientation.w

    def boom_enu_callback(self, msg: SinglePoint):
        self.boom_enu_point = msg

    def bucket_enu_callback(self, msg: SinglePoint):
        self.bucket_enu_point = msg

    def truck_enu_callback(self, msg: SinglePoint):
        self.truck_enu_point = msg

    def truck_swive_callback(self, msg: Float32):
        self.truck_swive_data_angle = self.normalize_angle(msg.data)  # [批II T1]

    def imuvehicleTopicCallback(self, msg: imu_syd):
        self.vehicle_pitch = msg.pitch
        self.angular_velocity.data = msg.ang_y
    
    def arm_imu_topic_callback(self, msg: imu_syd):
        self.arm_pitch = msg.pitch
        # self.angular_velocity.data = msg.ang_y

    def normalize_angle(self, angle):
        """将角度归一化到 [0, 360) 的范围内.
        [批II T1] 非有限值(inf/nan)原样透传: %360 对 inf 返回 nan 会掩盖故障,
        透传后由误差函数的 isfinite 守卫回退最短路径."""
        return angle % 360.0 if math.isfinite(angle) else angle
    def excavator_state_process_data(self):
        if self.mpc_switch_ == False:
            self.excavator_state.data = int(ExcavatorState.INITIALIZING)

        if not self.joint_angles:
            return

        delata_dig_position_working_alt_down = self.working_alt_down - self.dig_xyz.z
        bucket_attitude_angle = self.joint_angles.x + self.joint_angles.y + self.joint_angles.z
        # ================================= 栅格地图提取挖掘点附近的XYZ平均值 =========================================================
        gridmap_avg_z = 0.0
        mean_x = 0.0
        mean_y = 0.0

        if self.grid_map_ is not None and hasattr(self.grid_map_, 'layers') and ('elevation' in list(self.grid_map_.layers)):
            # ========= 对XY范围内的进行滤波提取范围内的点云 ===========
            position_x = self.bucket_point_stamped.point.x
            position_y = self.bucket_point_stamped.point.y
            x_min = position_x - 0.2
            x_max = position_x + 0.2
            y_min = position_y - 0.2
            y_max = position_y + 0.2

            # 计算平均高度
            sum_x = 0.0
            sum_y = 0.0
            sum_z = 0.0
            count = 0

            try:
                layer_index = list(self.grid_map_.layers).index('elevation')
                elevation_data = self.grid_map_.data[layer_index]
                rows = elevation_data.layout.dim[0].size
                cols = elevation_data.layout.dim[1].size
                resolution = self.grid_map_.info.resolution
                origin_x = self.grid_map_.info.pose.position.x
                origin_y = self.grid_map_.info.pose.position.y

                # grid_map_msgs 约定: 数据列优先(Fortran)序列化, dim[0]=x方向栅格数、
                # dim[1]=y方向; 且索引增大对应坐标减小。
                # 旧代码按图像式约定(idx=r*cols+c、索引增大坐标增大)换算，两个轴都反号,
                # 等效于把采样点绕地图原点旋转180度, 导致取到对称位置的高程
                elev = np.array(elevation_data.data, dtype=np.float32).reshape((rows, cols), order='F')
                ci = int(round((origin_x - position_x) / resolution)) + (rows - 1) // 2
                cj = int(round((origin_y - position_y) / resolution)) + (cols - 1) // 2

                # 取挖掘点周围±0.2m邻域的有效栅格求均值
                half_win = max(1, int(round(0.2 / resolution)))
                i0, i1 = max(0, ci - half_win), min(rows, ci + half_win + 1)
                j0, j1 = max(0, cj - half_win), min(cols, cj + half_win + 1)
                window = elev[i0:i1, j0:j1]
                valid = window[np.isfinite(window)]
                count = int(valid.size)
                if count > 0:
                    sum_z = float(valid.sum())
            except Exception:
                count = 0
                print(count)
            if count > 0:
                gridmap_avg_z = sum_z / count
                bucket_point_stamped_1 = PointStamped()
                bucket_point_stamped_1.header.frame_id = 'base'
                bucket_point_stamped_1.header.stamp = rospy.Time.now()

                bucket_point_stamped_1.point.x = self.ef_tip_rotation_z 
                bucket_point_stamped_1.point.y = self.ef_tip_rotation_z + self.base_height  #2.7
                
                # print(f"--------------地面高度base_height:{self.base_height}")  
                bucket_point_stamped_1.point.z = self.ef_tip_rotation_z - gridmap_avg_z+self.gridmap_height_err
                self.distance_bucket_point_and_ground= self.ef_tip_rotation_z - gridmap_avg_z        #增加一个固定偏差1.2m

                self.pub_bucket_point.publish(bucket_point_stamped_1)

                if self.ef_tip_rotation_z <= gridmap_avg_z:
                    self.bucket_attact_terrain_flag = True
                else:
                    self.bucket_attact_terrain_flag = False
            else:
                print('没有有效的高度数据。')
        else:
            print("Grid map 中不存在 'elevation' 图层。")
        
        # ================================= 栅格地图提取卸载点点附近的XYZ平均值 =========================================================
        gridmap_avg_z = 3.0

        cx = self.unload_local_pointdzh.point.x
        cy = self.unload_local_pointdzh.point.y
        
        cxdzh = self.unload_local_pointdzh.point.x
        cydzh = self.unload_local_pointdzh.point.y
            # self.unload_angle = normalizeAngle(std::atan2(-cy, -cx) * 180.0 / M_PI);
        self.unload_angle_ = self.normalize_angle(math.atan2(-cydzh, -cxdzh) * 180.0 / math.pi)
        # print(f"卸载点角度unload_angle_:{self.unload_angle_}")


         # ========= 以两个卸载点中心为圆心、两点间距为直径构建圆, 提取圆内的栅格高程 ===========
        unload_p1 = self.unload_local_point.point
        unload_p2 = self.unload_local_point_2.point
        # 圆心: 两个卸载.点的中心 (栅格地图坐标系下)
        position_x = (unload_p1.x + unload_p2.x) / 2.0
        position_y = (unload_p1.y + unload_p2.y) / 2.0

        # 铲斗(/RealBktPosXYZ)平面位置距卸载点中心2m范围内才提取栅格高程
        bucket_near_unload = math.hypot(self.bucket_point_stamped.point.x - position_x,
                                        self.bucket_point_stamped.point.y - position_y) <= 2.5

        if  self.unload_point_received and self.unload_point_2_received \
            and self.grid_map_ is not None and hasattr(self.grid_map_, 'layers') and ('elevation' in list(self.grid_map_.layers)):
            # and bucket_near_unload 
            
            # 半径: 两个卸载点距离的一半 (直径 = 两点间距)
            circle_radius = math.hypot(unload_p1.x - unload_p2.x, unload_p1.y - unload_p2.y) / 2.0

            # 计算平均高度
            sum_z = 0.0
            count = 0

            try:
                layer_index = list(self.grid_map_.layers).index('elevation')
                elevation_data = self.grid_map_.data[layer_index]
                rows = elevation_data.layout.dim[0].size
                cols = elevation_data.layout.dim[1].size
                resolution = self.grid_map_.info.resolution
                origin_x = self.grid_map_.info.pose.position.x
                origin_y = self.grid_map_.info.pose.position.y

                # grid_map_msgs 约定: 数据列优先(Fortran)序列化, dim[0]=x方向栅格数、
                # dim[1]=y方向; 且索引增大对应坐标减小。
                # 旧代码按图像式约定(idx=r*cols+c、索引增大坐标增大)换算，两个轴都反号,
                # 等效于把采样点绕地图原点旋转180度, 导致取到对称位置的高程
                elev = np.array(elevation_data.data, dtype=np.float32).reshape((rows, cols), order='F')
                ci = int(round((origin_x - position_x) / resolution)) + (rows - 1) // 2
                cj = int(round((origin_y - position_y) / resolution)) + (cols - 1) // 2

                # 两点重合时圆退化为点, 半径至少取一个栅格分辨率, 保证能覆盖中心栅格
                radius = max(circle_radius, 2*resolution)
                # 取圆外接正方形窗口, 再在其中筛选圆内栅格
                half_win = max(1, int(math.ceil(radius / resolution)) + 1)
                i0, i1 = max(0, ci - half_win), min(rows, ci + half_win + 1)
                j0, j1 = max(0, cj - half_win), min(cols, cj + half_win + 1)
                window = elev[i0:i1, j0:j1]

                # 窗口内各栅格的中心坐标 (索引增大对应坐标减小, 与ci/cj换算保持一致)
                x_coords = origin_x - (np.arange(i0, i1) - (rows - 1) // 2) * resolution
                y_coords = origin_y - (np.arange(j0, j1) - (cols - 1) // 2) * resolution
                gx, gy = np.meshgrid(x_coords, y_coords, indexing='ij')

                # 只保留落在圆内、且高程在卸载点下方2m以内 (unload_z - gridmap_avg_z - 2.0, unload_z - gridmap_avg_z) 的栅格求均值
                inside_circle = (gx - position_x) ** 2 + (gy - position_y) ** 2 <= radius ** 2
                z_upper = self.unload_local_point.point.z - self.unload_height_offset
                z_lower = z_upper - 2.5
                height_in_range = (window > z_lower) & (window < z_upper)
                valid = window[np.isfinite(window) & inside_circle & height_in_range]
                count = int(valid.size)
                # valid = window[np.isfinite(window) & inside_circle]
                # count = int(valid.size)
                if count > 0:
                    sum_z = float(valid.sum())
            except Exception:
                count = 0

            # print("count:", count)

            if count > 0:
                gridmap_avg_z = sum_z / count
                self.delta_local_unload_ground.header.stamp = rospy.Time.now()
                self.delta_local_unload_ground.point.x = self.unload_local_point.point.z - self.unload_height_offset
                self.delta_local_unload_ground.point.y = gridmap_avg_z
                raw_z_diff = self.unload_local_point.point.z - gridmap_avg_z - self.unload_height_offset
                self.unload_ground_z_buffer.append(raw_z_diff)
                filtered_z_diff = sum(self.unload_ground_z_buffer) / len(self.unload_ground_z_buffer)
                if(filtered_z_diff > -0.1):
                    self.delta_local_unload_ground.point.z = filtered_z_diff
                if(self.delta_local_unload_ground.point.z < self.delta_unload_distance):
                    self.unload_truck_full_flag_ = True
                else:
                    self.unload_truck_full_flag_ = False
                    
                self.delta_local_unload_ground_pub.publish(self.delta_local_unload_ground)
                self.pub_unload_truck_full_flag.publish(self.unload_truck_full_flag_)

        # 初始化阶段,挖机静止，等待各传感器、节点程序完成启机与初始化操作
        if self.INITIALIZING_FLAG == False:
            self.INITIALIZING_FLAG = True
            self.excavator_state.data = int(ExcavatorState.INITIALIZING)

        if gridmap_avg_z != 0.0:
            state = ExcavatorState(self.excavator_state.data)
            if state == ExcavatorState.INITIALIZING or state == ExcavatorState.FLATLAND:
                if (self.ef_tip_rotation_z < gridmap_avg_z - self.delta_dig_distance
                        and self.joint_angles.z < self.cutting_angle):
                    if self.dig_flag:
                        self.dig_flag = False
                        self.swivel_angle_flag = False
                        self.dig_rtk_heading_angle = self.rtk_heading
                        self.dig_vehicle_pitch = self.vehicle_pitch
                    self.excavator_state_flag.data = (self.vehicle_pitch - self.dig_vehicle_pitch >= self.delta_dig_pitch)
                    self.excavator_state.data = int(ExcavatorState.DIGGING)
            elif state == ExcavatorState.DIGGING:
                if (self.joint_angles.z < self.min_bucket_joint_angle
                        and self.ef_tip_rotation_z > gridmap_avg_z + self.delta_dig_distance):
                    self.dig_flag = True
                    self.excavator_state.data = int(ExcavatorState.UPPING)
            elif state == ExcavatorState.UPPING:
                if (self.joint_angles.x >= (self.load_traj_max_boom_ - 3.0)
                        and self.delta_bucket_angles <= -0.4):
                    self.excavator_state.data = int(ExcavatorState.UNLOADING)
            elif state == ExcavatorState.UNLOADING:
                # 复位阶段
                if (self.joint_angles.x >= self.cutting_angle
                        and self.joint_angles.x < (self.load_traj_max_boom_ - 3.0)):
                    self.excavator_state.data = int(ExcavatorState.RESETTING)
            elif state == ExcavatorState.RESETTING:
                if (self.joint_angles.z >= self.cutting_angle
                        and self.ef_tip_rotation_z < gridmap_avg_z):
                    self.excavator_state.data = int(ExcavatorState.FLATLAND)
            else:
                pass

    # 中值滤波函数
    def medianFilter(self, newData: float, window):
        # 添加新数据到窗口
        window.append(newData)
        # 保持窗口大小为3
        if len(window) > 3:
            window.popleft()
        # 如果窗口数据不足3个，返回当前数据
        if len(window) < 3:
            return newData
        # 创建临时向量进行排序
        temp = list(window)
        temp.sort()
        # 返回中值
        return temp[1]


    def SWingfeedforwardpdcontroller(self):
        

 
        # ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++#

        # [批III B2] 原 amendment 解缠计算已删(键 record_4_wxref/record_4_current_angle_swing_end):
        #   M1 后不参与快慢判定, B1 后不参与动臂联锁, 已无任何功能消费者.
        self.calculate_arm_pilot += 1
        self.calculate_boom3_pilot += 1


    
        

        self.randomnumberoutput = randomnumber()
        # printf("randomnumberoutput:%f\n",randomnumberoutput);
        self.ref_swing_angle = self.wxref_swing_angle + self.randomnumberoutput
        # wxref_swing_angle_stage2 替换 wxref_swing_angle

        # 新增PID部分
        # printf("seqactionmode:%d\n",seqactionmode);

        real_swing_angle_velocity_input = [-40, -40, -32, -18, -9, -2, 0, 2, 9, 18, 32, 40, 40]  # -左 +右dps = °/s 范围  -327dps 至 +327dps
        real_swing_angle_velocity_output = [10, 10, 10, 8, 7, 5, 0, 5, 7, 8, 10, 10, 10]  # jisuancuowu 
        self.ref_swing_angle_temp = abs(interpolate(self.current_velovity_swing_, real_swing_angle_velocity_input, real_swing_angle_velocity_output))
        # print(f"00000000000000000ref_swing_angle_temp_swing:{self.ref_swing_angle_temp}")
        # std::cout<<"interpolate(current_velovity_swing_, real_swing_angle_velocity_input, real_swing_angle_velocity_output):"<<interpolate(current_velovity_swing_, real_swing_angle_velocity_input, real_swing_angle_velocity_output)<<std::endl;

        # gentle_swing_input = [0, 1, 3, 5, 25, 30, 45, 90, 180, 360]
        # gentle_swing_output = [0, 0, 150, 400, 600, 800, 850, 1000, 1000, 1000]
        gentle_swing_input = [0, 1, 3, 5, 25, 30, 45, 90, 180, 360]
        gentle_swing_output = [0, 0, 150, 400, 600, 800, 850, 1000, 1000, 1000]

        gentle_swing_input_slow = [0, 1, 3, 5, 25, 30, 45, 90, 180, 360]
        gentle_swing_output_slow = [0, 0, 100, 400, 500, 500, 600, 600, 600, 600]

        # printf("ref_swing_angle_temp:%f\n",ref_swing_angle_temp);

        # [批II T2] 误差=按上游回转方向意图(本次转动起始|e|>20°且方向与最短相反→走长边;
        # 进入20°→一次性锁存切最短, 不再回长边). restart=阶段首帧 或 目标跳变>10°
        # ref_raw 传未加抖动的 wxref: 起始判定不受 randomnumber()(±1.5) 影响(批I R1 教训)
        _restart = (self.calculate_swing_speed_fast_slow_ < 1
                    or abs(angle_diff2normal_area(self.wxref_swing_angle - self.swing_ref_prev_))
                    > SWING_RETARGET_DEG)
        _flag_now = getattr(self, 'swing_flag_debounced_', self.swing_clockwise_switch)
        _flag_changed = (_flag_now != self.swing_dir_flag_prev_)
        self.swing_dir_flag_prev_ = _flag_now
        # [批V-限速] 捕获调用前方向状态, 供意图反向识别(仅趋近段 flag 改变致方向切换).
        _old_lock, _old_arc = self.swing_long_lock_, self.swing_arc_
        self.dif_swing_angleadd, self.swing_long_lock_, self.swing_arc_, self.swing_terminal_lock_ = swing_error_by_direction(
            self.ref_swing_angle, self.current_angle_swing_, _flag_now,
            self.wxref_swing_angle, self.swing_arc_, self.swing_long_lock_, _restart,
            self.swing_terminal_lock_, _flag_changed)
        self.swing_ref_prev_ = self.wxref_swing_angle
        # [批III B2] 纯诊断快照: 本阶段带符号误差与本次弧长(不参与控制)
        self.swing_err_signed_diag, self.swing_arc_diag = self.dif_swing_angleadd, self.swing_arc_
        print(f"00000000000000000dif_swing_angleadd:{self.dif_swing_angleadd}")
        print(f"00000000000000000ref_swing_angle:{self.ref_swing_angle}")
        

        self.dif_swing_angle = abs(self.dif_swing_angleadd)
        # [缺陷A修复] 移除 abs(|e|-|K(v)|) 速度补偿与 wrap 别名: 幅值=|最短路径差|
        self.dif_swing_angle_end = self.dif_swing_angle
        print(f"00000000000000000dif_swing_angle_end:{self.dif_swing_angle_end}")
        # print("self.dif_swing_angle_end: {}".format(self.dif_swing_angle_end))

        swing_pilot_fused_data_temp_high = interpolate(self.dif_swing_angle_end, gentle_swing_input, gentle_swing_output)
        swing_pilot_fused_data_temp_slow = interpolate(self.dif_swing_angle_end, gentle_swing_input_slow, gentle_swing_output_slow)
        # print(f"0000000000000000swing_pilot_fused_data_temp_high:{swing_pilot_fused_data_temp_high}")
        # print(f"0000000000000000swing_pilot_fused_data_temp_slow:{swing_pilot_fused_data_temp_slow}")

        # 放200处  calculate_swing_speed_fast_slow_= 0.0; 
        self.calculate_swing_speed_fast_slow_ += 1
        # [批III A] 原 counter<2 入口快照 record_current_angle_swing_=amendment 已删: 其唯一消费者是
        #   只写不读的 High_Slow_Switch_Values. counter 自增保留 —— restart 判据(counter<1)仍依赖它.

        # [批III M1] 快慢中点统一按"本次转动实际弧长 arc"计, 长边/最短路径同式(原 if/elif/else 三分支合并).
        # 旧最短路径式 record+(ref-record)*frac 混用解缠域(record/amendment)与归一化域(ref):
        # 跨零行程两者不同圈 → 中点落到运动反方向 → 恒判"已过中点"而全程慢表.
        # 实机 swing_slow.bag phase2 段1(t=22.457): snap=29.716 ref=267.976(上游原始-92.02) e=-91.840,
        #   amendment=-0.184(守卫键 record_4_wxref=29.473 是上一阶段残值, 故 cur>180 时取 cur-360),
        #   旧中点=+184.59(反方向) → 399帧仅4帧判快, 98.9%帧走慢表, 实机 u=-600 与慢表插值逐位相同(快表应1000).
        # arc 由 helper 在 restart 时确定: 长边=e_raw∓360, 最短路径=e_raw(见 swing_error_by_direction),
        #   故无需新增状态; 长边分支行为与批II T3 逐字一致.
        # [批III A] 中点变量 High_Slow_Switch_Values 已删(只写不读), 判定等价式即下式.
        use_fast_swing = abs(self.dif_swing_angleadd) > (1.0 - SWING_MIDPOINT_FRAC) * abs(self.swing_arc_)
        self.swing_pilot_fused_data_temp = swing_pilot_fused_data_temp_high if use_fast_swing else swing_pilot_fused_data_temp_slow
        self.swing_pilot_fused_data_temp2 = (0 - self.swing_pilot_fused_data_temp) if self.dif_swing_angleadd < 0 else self.swing_pilot_fused_data_temp

        # [震荡修复-组1 O1] 近目标(|e|<10°)幅值×0.5: 压单步冲量治到位超调 (离线扫参定, 待实机复核)
        if self.dif_swing_angle < 10.0:
            self.swing_pilot_fused_data_temp = self.swing_pilot_fused_data_temp * 0.5
            self.swing_pilot_fused_data_temp2 = (0 - self.swing_pilot_fused_data_temp) if self.dif_swing_angleadd < 0 else self.swing_pilot_fused_data_temp

        # [震荡修复-组1 O2] 速度阻尼(电气刹车) b档自适应门控: 巡航(|e|>=th)全速不阻尼; 近目标线性接入
        # th=max(15, 0.9*|v|) ≈ 刹车距离 v*(delay+tau), 不用标定实机vmax; 实机y与角度增量反向(bag 694/698)→真速度=-y
        vel_signed = -self.current_velovity_swing_
        brake_th = max(15.0, 0.9 * abs(vel_signed))
        brake_w = min(1.0, max(0.0, brake_th - self.dif_swing_angle))
        self.swing_pilot_fused_data_temp2 = self.swing_pilot_fused_data_temp2 - 24.0 * vel_signed * brake_w

        self.swing_integral_control = self.update_integral_swing_control(-250.0, 250, 15.0, self.dif_swing_angleadd, 6.0)
        self.u_swing_fused_ = self.swing_pilot_fused_data_temp2+ self.swing_integral_control
        # [震荡修复-组1 O3] 到位死区+滞环锁存: |e|<1且|v|<3锁存u=0; |e|>2解锁 (b档配套: 速度阈放宽以锁住小幅抖振)
        if self.dif_swing_angle < 1.0 and abs(vel_signed) < 3.0:
            self.swing_hold_latch_ = True
        elif self.dif_swing_angle > 2.0:
            self.swing_hold_latch_ = False
        if getattr(self, 'swing_hold_latch_', False):
            self.u_swing_fused_ = 0.0
            # [震荡修复-组1 O3] 锁存期间清积分(输出+累加器): 防 |e|<2 残差逐帧绕满, 解锁瞬间±250踢跳
            self.swing_integral_control = 0.0
            self.integral_swing_error = 0.0
        # [批V-限速] 意图反向输出限速: 仅 flag_changed 且非 restart 且方向切换(long_lock 翻转或 arc 符号翻转)
        #   才激活; 激活后最终 u 每帧最多变 SWING_REVERSAL_SLEW, 追上目标即解除. 恒 flag 永不激活(零回归).
        _reversal = (_flag_changed and not _restart
                     and (self.swing_long_lock_ != _old_lock
                          or (_old_arc != 0.0 and self.swing_arc_ != 0.0
                              and (_old_arc < 0.0) != (self.swing_arc_ < 0.0))))
        if _reversal:
            self.swing_slew_active_ = True
        if self.swing_slew_active_:
            _du = self.u_swing_fused_ - self.swing_u_prev_
            if abs(_du) > SWING_REVERSAL_SLEW:
                self.u_swing_fused_ = self.swing_u_prev_ + math.copysign(SWING_REVERSAL_SLEW, _du)
            else:
                self.swing_slew_active_ = False
        self.swing_u_prev_ = self.u_swing_fused_
        # self.u_swing_fused_ = self.swing_pilot_fused_data_temp2
        print(f"u_swing_fused_:{self.u_swing_fused_}")
        

        #回转积分增加

    def add_2_arm_state_contorll_function(self):
        dif_arm_anglepid2 = self.wxref_arm_angle - self.current_angle_arm_
        gentle_arm2_input = [-15, -10, -5, 0, 5, 10, 15]
        gentle_arm2_output = [200, 400, 1100, 1300, 1600, 1800, 2000]
        gentle_arm2_start_input = [-15, -10, -5, 0, 5, 10, 15]
        gentle_arm2_start_output = [200, 400, 1600, 1700, 1800, 1800, 2000]

        arm_pilot_fused_data_temp2 = interpolate(dif_arm_anglepid2, gentle_arm2_input, gentle_arm2_output)
        arm_pilot_fused_data_start2 = interpolate(dif_arm_anglepid2, gentle_arm2_start_input, gentle_arm2_start_output)
        # u_arm_fused_ = arm_pilot_fused_data_temp2 -1000.0;
        self.arm_pilot_fused_data_temp = arm_pilot_fused_data_temp2 - 1000.0
        self.u_arm_fused_ =self.arm_pilot_fused_data_temp
        if self.calculate_arm_pilot < 30:
            self.u_arm_fused_ = 0
        elif self.calculate_arm_pilot > 30 and self.calculate_arm_pilot < 300:
            self.u_arm_fused_ = arm_pilot_fused_data_start2 -1000
            if self.u_arm_fused_ < 600:
                self.u_arm_fused_ = 600
        else:
            self.u_arm_fused_ =self.arm_pilot_fused_data_temp
        # print(f"------arm_pilot_fused_data_temp:{self.arm_pilot_fused_data_temp}")

    def add_2_boom_state_contorll_function(self):
        dif_boom_anglepid2 = self.wxref_boom_angle - self.current_angle_boom_
        # gentle_boom2_input = [-15, -10, -5, 0, 5, 10, 15]
        # gentle_boom2_output = [600, 600, 600, 1000, 1400, 1600, 2000]
        #主要是动臂下降

        gentle_boom2_input = [-25, -25, -15,-5, 0, 5, 10, 15]
        gentle_boom2_output = [300, 300,500 ,700, 1000, 1400, 1600, 1800]

        boom_pilot_fused_data_temp2 = interpolate(dif_boom_anglepid2, gentle_boom2_input, gentle_boom2_output)

        # u_boom_fused_ = boom_pilot_fused_data_temp2 -1000.0;
        self.u_boom_fused_ = boom_pilot_fused_data_temp2 - 1000.0
        # [批III B1] 回转接近目标的判据改用归一化域最短误差 self.dif_swing_angle(=|dif_swing_angleadd|),
        # 与斗杆联锁 add_2_2stage_switch_3stage_arm_down_function 同源(那里本来就用 dif_swing_angle).
        # 旧式 abs(ref_swing_angle - amendment) 混用归一化域 ref 与解缠域 amendment:
        #   amendment 被守卫移位 ±360 时该差值∈(340,380), 恒 >20 → 整个到位窗口一帧都不触发.
        #   实机 swing_slow.bag phase2: 旧判据触发 12 帧 / 按最短误差应触发 17 帧 / 漏 5 / 误 0;
        #   漏的 5 帧全在 ref=29.473 到位时刻(amend=cur+360 → 旧差值≈360).
        #   注: 该 bag 低估影响 —— 跨零到 267.976 的慢段未进 20° 就被切相位, M1 修好后才真正到位.
        # 本函数仅在 phase2 分支紧接 SWingfeedforwardpdcontroller 之后调用(已核实唯一调用点),
        #   故 dif_swing_angle 为同帧新鲜值; 长边锁存期间 |e_long|>20 恒成立 → 不会误触发.
        # 阈值与 >0 下限逐字保留: 本次只换误差源, 不动判据结构.
        swing_dif_during2state = self.dif_swing_angle
        if swing_dif_during2state < 20 and swing_dif_during2state > 0:
            self.u_boom_fused_ = -800
# 铲斗控制
        self.dif_bucket_angle = self.wxref_bucket_angle - self.current_angle_bucket_
        

        # real_arm_angle_radian=real_arm_angle*(M_PI/180);
        #  ref_bucket_cutting_angle= calculateBucketReference(real_arm_angle_radian)*180/M_PI;



        self.dif_bucket_anglepid2 = self.ref_bucket_cutting_angle - self.current_angle_bucket_
        # print(f" 铲斗差值  self.dif_bucket_anglepid2:{self.dif_bucket_anglepid2}")

        gentle_bucket2_input = [-20, -15,    -10, -5, -3,     0,   3, 5,     10,   15,   20]
        gentle_bucket2_output = [0,    0,   300,  500, 800, 1000,1200,1600, 1700, 2000 , 2000]
        self.bucket_pilot_fused_data_temp2 = interpolate(self.dif_bucket_anglepid2, gentle_bucket2_input, gentle_bucket2_output)
        self.bucket_pilot_fused_data_temp_end = self.bucket_pilot_fused_data_temp2 - 1000.0
        # print(f"铲斗 interpolate ----self.bucket_pilot_fused_data_temp2:{self.bucket_pilot_fused_data_temp2}")
        # self.bucket_pilot_fused_data_temp_end = self.bucket_pilot_fused_data_temp2 - 1000.0
        # print(f"铲斗 计数 ----self.calculate_arm_pilot:{self.calculate_arm_pilot}")
        # if self.calculate_arm_pilot < 10:
        #     self.bucket_pilot_fused_data_temp_end = 0
        #     # print(f"铲斗 ----self.bucket_pilot_fused_data_temp_end:{self.bucket_pilot_fused_data_temp_end}")
        # else:
        #     self.bucket_pilot_fused_data_temp_end = self.bucket_pilot_fused_data_temp2 - 1000.0
        #     # print(f"铲斗 22222----self.bucket_pilot_fused_data_temp_end:{self.bucket_pilot_fused_data_temp_end}")
        # # self.u_bucket_fused_ = self.bucket_pilot_fused_data_temp_end
        #6转2限制铲斗在矿卡上方的输出
        dif_swing_angle_phase6to2_add=self.current_angle_swing_-self.unload_angle_
        print(f"6转2限制铲斗在矿卡上方的输出dif_swing_angle_phase6to2_add:{dif_swing_angle_phase6to2_add}")

        if dif_swing_angle_phase6to2_add > 360:
            self.dif_swing_angle_phase6to2=dif_swing_angle_phase6to2_add-360
        
        else:
            if dif_swing_angle_phase6to2_add <0:
                self.dif_swing_angle_phase6to2= dif_swing_angle_phase6to2_add+360
            else:
                self.dif_swing_angle_phase6to2= dif_swing_angle_phase6to2_add

        print(f"6转2限制铲斗在矿卡上方的输出dif_swing_angle_phase6to2:{self.dif_swing_angle_phase6to2}")
        print(f"6转2限制条件phase6to2_start_active_:{self.phase6to2_start_active}")

        if self.phase6to2_start_active==True and self.dif_swing_angle_phase6to2<20:
            self.u_bucket_fused_ = 0
            print(f"6转2限制铲斗在矿卡上方的输出self.u_bucket_fused_:{self.u_bucket_fused_}")
        else:
            self.u_bucket_fused_ = self.bucket_pilot_fused_data_temp_end
            print(f"6转2正常输出 self.u_bucket_fused_:{self.u_bucket_fused_}")

           
        # if self.dif_swing_angle_phase6to2 < :
        #     if self.u_boom_fused_ > -200:
        #             self.u_boom_fused_ = -200
        #     if self.u_boom_fused_ < -1000:
        #             self.u_boom_fused_ = -1000



        # if self.dif_swing_angle < 25:
        #     if self.u_boom_fused_ > -200:
        #             self.u_boom_fused_ = -200
        #     if self.u_boom_fused_ < -1000:
        #             self.u_boom_fused_ = -1000
            # print("swing_dif_during2state:", swing_dif_during2state)

            # print("￥￥￥￥￥回转接近目标:", self.u_boom_fused_)

    def add_2_2stage_switch_3stage_arm_down_function(self):
        if (self.distance_bucket_point_and_ground<0.6)and(self.dif_swing_angle<10):
            self.u_arm_fused_ = -1000
            # print(f"***************u_arm_fused_:{self.u_arm_fused_}")
            

       



        # print(f"u_boom_fused_:{self.u_boom_fused_}")
        # print(f"boom_pilot_fused_data_temp2:{boom_pilot_fused_data_temp2}")
        # print(f"dif_boom_anglepid2:{dif_boom_anglepid2}")
        # print(f"wxref_boom_angle:{self.wxref_boom_angle}")
        # print(f"current_angle_boom_:{self.current_angle_boom_}")

    def update_integral_control(self, min_integral: float, max_integral: float, integral_reset_threshold: float, dif_anglepid: float, k_i_bucket: float):
        # 初始化积分误差项
        # integral_bucket_error = 0
        
        # 设置积分项的上下限
        # 当误差较大时重置积分项（防止积分饱和）
        if abs(dif_anglepid) > integral_reset_threshold:
            self.integral_bucket_error = 0  # 重置积分项
        else:
            # 累加积分项，并进行限幅
            self.integral_bucket_error += dif_anglepid
        
            # print(f"integral_bucket_error:{self.integral_bucket_error}")
        
        # 计算积分控制项wewqeqqqqqss
        integral_control = k_i_bucket * self.integral_bucket_error
        integral_control_limt = max(min_integral, min(max_integral, integral_control))
        return integral_control_limt

    def update_integral_swing_control(self, min_integral: float, max_integral: float, integral_reset_threshold: float, dif_anglepid: float, k_i_bucket: float):
        # 初始化积分误差项
        # integral_bucket_error = 0
        
        # 设置积分项的上下限
        # 当误差较大时重置积分项（防止积分饱和）
        if abs(dif_anglepid) > integral_reset_threshold:
            self.integral_swing_error = 0  # 重置积分项
            integral_control_limt= 0 
        else:
            # 累加积分项，并进行限幅
            self.integral_swing_error += dif_anglepid
            # [问题1修复] 抗积分饱和(anti-windup): 累加器钳到输出限幅对应的误差界.
            #   原累加器无界: 巡航末尾|e|<15窗口绕大后输出顶在限幅, 误差反号需~1.5s才退绕
            #   (实机 swing_b3_1215 bag 去程超调3.5~3.8° + 1.5~2.1s无效滞留 + 退绕瞬间±400踢跳,
            #    重建积分与实测.w逐位吻合). 钳位只去掉隐藏超额, 稳态输出上限不变,
            #   误差反号后累加器从边界立即退绕(P4约0.16s反向). P4界=±200/15≈±13.33, P2界=±250/6≈±41.67.
            if k_i_bucket != 0:
                _acc_lo = min_integral / k_i_bucket
                _acc_hi = max_integral / k_i_bucket
                self.integral_swing_error = max(_acc_lo, min(_acc_hi, self.integral_swing_error))
        # 计算积分控制项wewqeqqqqqss
        integral_control = k_i_bucket * self.integral_swing_error
        integral_control_limt = max(min_integral, min(max_integral, integral_control))
        return  integral_control_limt
        # print(f"integral_control:{integral_control}")

        


    # def add_4_boom_state_contorll_function(self):
    #     # 第一种变化率的方式控制数据的变化
    #     new_u_boom_fused = self.u_boom_fused_
    #     # 计算新的变化量
    #     delta_u_boom = new_u_boom_fused - self.previous_u_boom_fused_

    #     # 限制变化量
    #     if delta_u_boom > self.max_delta_u_boom_:
    #         new_u_boom_fused = self.previous_u_boom_fused_ + self.max_delta_u_boom_
    #     # if (delta_u_boom < -max_delta_u_boom_)
    #     # {
    #     #     new_u_boom_fused = previous_u_boom_fused_ - max_delta_u_boom_;
    #     # }
    #     # 更新 u_boom_fused_
    #     self.u_boom_fused_ = new_u_boom_fused
    #     # 更新前一个控制变量的值
    #     self.previous_u_boom_fused_ = self.u_boom_fused_

    #     # 第二种积分的方式控制数据的变化
    #     # double error = u_boom_fused_ - u_boom_smooth_;
    #     # k = (std::abs(error) < 50 ? 0.5 : 1.0);
    #     # u_boom_smooth_ += k * error * dt;
    #     # u_boom_fused_ = u_boom_smooth_;

    def add_4_arm_state_contorll_function(self):
        # 第一种变化率的方式控制数据的变化
        new_u_arm_fused = self.u_arm_fused_
        # 计算新的变化量
        delta_u_arm = new_u_arm_fused - self.previous_u_arm_fused_

        # 限制变化量
        if delta_u_arm > self.max_delta_u_arm_:
            new_u_arm_fused = self.previous_u_arm_fused_ + self.max_delta_u_arm_
        elif delta_u_arm < -self.max_delta_u_arm_:
            new_u_arm_fused = self.previous_u_arm_fused_ - self.max_delta_u_arm_
        # 更新 u_arm_fused_
        self.u_arm_fused_ = new_u_arm_fused
        # 更新前一个控制变量的值
        self.previous_u_arm_fused_ = self.u_arm_fused_

        # 第二种变化率方式控制数据变化
        # double error = u_arm_fused_ - u_arm_smooth_;
        # k = (std::abs(error) < 50 ? 0.5 : 1.0);
        # u_arm_smooth_ += k * error * dt;
        # u_arm_fused_ = u_arm_smooth_;

    # def add_4_bucket_state_contorll_function(self):
    #     # 第一种变化率的方式控制数据的变化
    #     new_u_bucket_fused = self.u_bucket_fused_
    #     # 计算新的变化量
    #     delta_u_bucket = new_u_bucket_fused - self.previous_u_bucket_fused_

    #     # 限制变化量
    #     if delta_u_bucket > self.max_delta_u_bucket_:
    #         new_u_bucket_fused = self.previous_u_bucket_fused_ + self.max_delta_u_bucket_
    #     elif delta_u_bucket < -self.max_delta_u_bucket_:
    #         new_u_bucket_fused = self.previous_u_bucket_fused_ - self.max_delta_u_bucket_
    #     # 更新 u_bucket_fused_
    #     self.u_bucket_fused_ = new_u_bucket_fused
    #     # 更新前一个控制变量的值
    #     self.previous_u_bucket_fused_ = self.u_bucket_fused_

    #     # 第二种积分的方式控制数据的变化
    #     # double error = u_bucket_fused_ - u_bucket_smooth_;
    #     # k = (std::abs(error) < 50 ? 0.5 : 1.0);
    #     # u_bucket_smooth_ += k * error * dt;
    #     # u_bucket_fused_ = u_bucket_smooth_;

    def dzh_add_2_state_contorll_function(self):
        #  u_boom_fused_ = fusion_controller_joysticky;
        return

    def dzh_add_3_boom_state_contorll_function(self):
        self.calculate_boom3_pilot += 1


        if self.calculate_boom3_pilot < 100:
            self.wxref_boom3_angle = self.current_angle_boom_
        else:
            self.wxref_boom3_angle = self.wxref_boom_angle
        # print(f"------arm_pilot_fused_data_temp:{self.arm_pilot_fused_data_temp}")
        self.dif_boom_anglepid3 = self.wxref_boom3_angle - self.current_angle_boom_
        # print(f"boom 差值   dif_boom_anglepid3:{self.dif_boom_anglepid3}")

        print(f"boom 差值   model_config:{self.model_config}")
        if  self.model_config==0:
            print(f"0000000000   model_config:{self.model_config}")
        # 默认控制自调
            # gentle_boom3_input = [-20, -15, -10,  -5,    0,    3,    5,    15,  20 ,  25]
            # gentle_boom3_output = [200, 200, 600, 600, 1100,1500, 1700, 1800, 2000 , 2000]
            gentle_boom3_input = [-15, -10, -5, 0,5,10, 15, 20]
            gentle_boom3_output = [200, 600, 700, 1000,1400, 1500, 1800, 2000]
        elif  self.model_config==1:
        # 尹博士
            gentle_boom3_input = [-15, -10, -5, 0,5,10, 15, 20]
            gentle_boom3_output = [200, 600, 700, 1000,1300, 1500, 1800, 2000]
            print(f"11111111111  model_config:{self.model_config}")
        # # 吴青琳
        elif  self.model_config==2:
            gentle_boom3_input = [-15, -10, -5, 0, 10, 15, 20]
            gentle_boom3_output = [200, 600, 700, 950, 1500, 1800, 2000]
            print(f"222222222222  model_config:{self.model_config}")

        # 王宵
        elif  self.model_config==3:
            gentle_boom3_input = [-20, -15, -10,  -5,    0,    3,    5,    15,  20 ,  25]
            gentle_boom3_output = [200, 200, 600, 600, 1100,1250, 1500, 1800, 2000 , 2000]
            print(f"33333333333333  model_config:{self.model_config}")
        # # 郑万里
        # gentle_boom3_input = [-15, -10, -5, 0, 10, 15, 20]
        # gentle_boom3_output = [200, 600, 700, 800, 1500, 1800, 2000]

        # # 吴青琳
        # gentle_boom3_input = [-15, -10, -5, 0, 10, 15, 20]
        # gentle_boom3_output = [200, 600, 700, 950, 1500, 1800, 2000]


        # 王宵
        # gentle_boom3_input = [-20, -15, -10,  -5,    0,    3,    5,    15,  20 ,  25]
        # gentle_boom3_output = [200, 200, 600, 600, 1100,1250, 1500, 1800, 2000 , 2000]

        # 尹博士
        # gentle_boom3_input = [-15, -10, -5, 0,5,10, 15, 20]
        # gentle_boom3_output = [200, 600, 700, 1000,1300, 1500, 1800, 2000]

        ################################0625实机测试版本
        # gentle_boom3_input = [-5, -2, -1, 0,1,2, 3, 5]
        # gentle_boom3_output = [200, 600, 700, 1000,1300, 1500, 1800, 2000]
        ################################

        ################################0628 模型直接控制测试版本
        # gentle_boom3_input = [-0.1197, -0.0595, 0, 0.0595, 0.1197]
        # gentle_boom3_output = [ 0, 200, 1000, 1800, 2000]
        ################################

        boom_pilot_fused_data_temp3 = interpolate(self.dif_boom_anglepid3, gentle_boom3_input, gentle_boom3_output)
        boom_integral_control = self.update_integral_control(0.0, 200.0, 5.0, self.dif_boom_anglepid3, 2.0)
        # print(f"boom 积分 boom_integral_control:{boom_integral_control}")
        self.u_boom_fused_ = boom_pilot_fused_data_temp3-1000.0+boom_integral_control
        # print(f"boom 输出 u_boom_fused_:{self.u_boom_fused_}")

    def dzh_add_3_arm_state_contorll_function(self):
        self.dif_arm_anglepid3 = self.wxref_arm_angle - self.current_angle_arm_


        ################################0625实机测试版本
        gentle_arm3_input = [-20, -15, -10, -5,-1, 0, 1,5, 10, 15]
        gentle_arm3_output = [0.0, 0.0, 300.0, 400.0,600, 900,1300, 1300, 1400, 1400]

        # gentle_arm3_input = [-20, -15, -10, -5, 0, 1,5, 10, 15]
        # gentle_arm3_output = [0.0, 0.0, 300.0, 400.0, 500,1300, 1300, 1400, 1400]
        ################################

        ################################0628 模型直接控制测试版本
        # gentle_arm3_input = [-0.3099, -0.1203, 0, 0.1203 , 0.3099]
        # gentle_arm3_output = [ 0, 200, 1000, 1800, 2000]
        ################################

        arm_pilot_fused_data_temp3 = interpolate(self.dif_arm_anglepid3, gentle_arm3_input, gentle_arm3_output) 
        self.u_arm_fused_ = arm_pilot_fused_data_temp3- 1000.0
        # self.u_arm_fused_ = arm_pilot_fused_data_temp3-1000

    def dzh_add_3_state_contorll_function(self):
        self.dif_bucket_anglepid3 = self.wxref_bucket_angle - self.current_angle_bucket_


        # ###############################0625实机测试版本
        gentle_bucket_input = [-20, -15, -10, -5, 0, 5, 10, 15]
        gentle_bucket_output = [0, 0, 0, 200, 400, 1300, 1380, 1800]
        # ###############################

        ################################0628 模型直接控制测试版本
        # gentle_bucket_input = [-3.9637, -2.6225, 0, 2.6225, 3.9637]
        # gentle_bucket_output = [ 0, 200, 1000, 1800, 2000]
        ################################

        self.bucket_pilot_fused_data_temp3 = interpolate(self.dif_bucket_anglepid3, gentle_bucket_input, gentle_bucket_output)
        # 积分环节
        bucket_integral_control = self.update_integral_control(-400.0, 0.0, 50.0, self.dif_bucket_anglepid3, 2.0)

        # 合并比例控制和积分控制
        combined_output = self.bucket_pilot_fused_data_temp3 - 1000.0 + bucket_integral_control

        self.u_bucket_fused_ = combined_output


       

    def dzh_add_4_state_contorll_function(self):
        # std::cout<<"dzh_add_4_state_contorll_function"<<std::endl;
        # if(current_angle_boom_ < 40)
        # {
        #
        #     u_boom_fused_ = fusion_controller_joysticky + 1000;
        # }
        # eles
        # {
        #
        #     u_boom_fused_ = fusion_controller_joysticky ;
        # }

        # ///boom pid
        # print(f"---------------------铲斗轨迹 wxref_bucket_angle:{self.wxref_bucket_angle}")
        self.dif_boom_anglepid4 = self.wxref_boom_angle - self.current_angle_boom_
        # print(f"---------------------wxref_boom_angle:{self.wxref_boom_angle}")
        # print(f"---------------------动臂current_angle_boom_:{self.current_angle_boom_}")
        # print(f"---------------------dif_boom_anglepid4:{self.dif_boom_anglepid4}")
      

        gentle_boom4_input = [-20, -15, -5,-3,      0, 10, 15, 20]
        gentle_boom4_output = [400, 500, 600, 800,  1500, 1900, 2000, 2000]
        self.boom_pilot_fused_data_temp4 = interpolate(self.dif_boom_anglepid4, gentle_boom4_input, gentle_boom4_output)
        self.u_boom_fused_ = self.boom_pilot_fused_data_temp4 - 1000.0

        # /////////////////////////////////
        self.unload_bucket_reach_target_angle_flag_ = True if self.current_angle_bucket_ > self.unload_bucket_angle_limit_ else False

        if self.wxref_bucket_angle > 25:
            self.wxref_bucket_angle = 25.0
        if self.wxref_bucket_angle < -120:
            self.wxref_bucket_angle = -120.0
        self.dif_bucket_anglepid4 = self.wxref_bucket_angle - self.current_angle_bucket_

        # print(f"c铲斗差值   ---------dif_bucket_anglepid4:{self.dif_bucket_anglepid4}")
        # print(f"c铲斗dangqian   ---------current_angle_bucket_:{self.current_angle_bucket_}")
        # print(f"c铲斗dangqian   ---------wxref_bucket_angle:{self.wxref_bucket_angle}")
        # 快
        # gentle_bucket4_input = [-15, -10, -5, 0, 5,10, 15, 30,40,90]
        # gentle_bucket4_output = [100, 100, 600, 800, 1100,1500, 1800, 1800, 2000, 2000]

        # gentle_bucket4_input = [-90, -40, -30, -15, -10, -5, 0, 5,10, 15, 70, 90,180]
        # gentle_bucket4_output = [0, 0, 200, 400, 400, 400,   800, 1100,1500, 1800, 1800, 1500, 1500]

        if abs(self.dif_arm_anglepid4 )> 20:
            gentle_bucket4_input = [-90, -40, -30, -15, -10, -5, 0, 5,10, 15, 30, 40,90]
            gentle_bucket4_output = [0, 0, 200, 400, 400, 400,   800, 1100,1500, 1500, 1500, 1500, 1500]
            #    print(f"1111111111111u_bucket_fused_:{self.u_bucket_fused_}")
        else:
            gentle_bucket4_input = [-90, -40, -30, -15, -10, -5, 0, 5,10, 15, 30, 70,90]
            gentle_bucket4_output = [0, 0, 200, 400, 400, 400,   800, 1000,1600, 1800, 1900, 2000, 2000]

        # gentle_bucket4_unload_input = [-15, -10, -5, 0, 5,10, 15, 30,40,90]
        # gentle_bucket4_unload_output = [100, 100, 600, 0, 1200,1600, 1800, 1800, 2000, 2000]

        # gentle_bucket4_input = [-15, -10, -5, 0, 5,10, 15, 20]
        # gentle_bucket4_output = [500, 500, 600, 800, 1100,1500, 1500, 1500]

        self.bucket_pilot_fused_data_temp4 = interpolate(self.dif_bucket_anglepid4, gentle_bucket4_input, gentle_bucket4_output)
        self.u_bucket_fused_ = self.bucket_pilot_fused_data_temp4 - 1000.0

        self.calculate_bucket_pilot += 1
        if self.calculate_bucket_pilot < 250 and self.phase5to4_start_active != True:
            if self.u_bucket_fused_ > 0:
               self.u_bucket_fused_ = -200
            #    print(f"1111111111111u_bucket_fused_:{self.u_bucket_fused_}")
            else:
               self.u_bucket_fused_ = self.bucket_pilot_fused_data_temp4 - 1000.0
            #    print(f"222222222222u_bucket_fused_:{self.u_bucket_fused_}")
        else:
            self.u_bucket_fused_ = self.bucket_pilot_fused_data_temp4 - 1000.0
        print(f"3333333333333u_bucket_fused_:{self.u_bucket_fused_}")



    def dzh_add_5_state_contorll_function(self):
        # if(current_angle_boom_ < 40)
        # {
        #
        #     u_boom_fused_ = fusion_controller_joysticky + 1000;
        # }
        # eles
        # {
        #
        #     u_boom_fused_ = fusion_controller_joysticky ;
        # }

        # ///boom pid
        # print(f"---------------------铲斗轨迹 wxref_bucket_angle:{self.wxref_bucket_angle}")
        dif_boom_anglepid5 = self.wxref_boom_angle - self.current_angle_boom_
        print(f"---------------------wxref_boom_angle:{self.wxref_boom_angle}")
        print(f"---------------------动臂current_angle_boom_:{self.current_angle_boom_}")
        print(f"---------------------dif_boom_anglepid4:{dif_boom_anglepid5}")
      

        gentle_boom5_input = [-20, -15, -5, 0, 2, 15, 20]
        gentle_boom5_output = [0, 0, 800, 1600, 1900, 2000, 2000]
        boom_pilot_fused_data_temp5 = interpolate(dif_boom_anglepid5, gentle_boom5_input, gentle_boom5_output)
        self.u_boom_fused_ = boom_pilot_fused_data_temp5 - 1000.0

        # /////////////////////////////////
        self.unload_bucket_reach_target_angle_flag_ = True if self.current_angle_bucket_ > self.unload_bucket_angle_limit_ else False

        if self.wxref_bucket_angle > 30:
            self.wxref_bucket_angle = 27.0
        dif_bucket_anglepid5 = self.wxref_bucket_angle - self.current_angle_bucket_
        # 快

        gentle_bucket5_input = [-15, -10, -5, 0, 5,10, 15, 30,40,90]
        gentle_bucket5_output = [100, 100, 600, 800, 1100,1500, 1800, 1800, 2000, 2000]

        # gentle_bucket4_input = [-15, -10, -5, 0, 5,10, 15, 20]
        # gentle_bucket4_output = [500, 500, 600, 800, 1100,1500, 1500, 1500]

        bucket_pilot_fused_data_temp5 = interpolate(dif_bucket_anglepid5, gentle_bucket5_input, gentle_bucket5_output)
        self.u_bucket_fused_ = bucket_pilot_fused_data_temp5 - 1000.0

        # self.calculate_bucket_5_pilot += 1
        # if self.calculate_bucket_pilot < 100:
        #     if self.u_bucket_fused_ > 0:
        #        self.u_bucket_fused_ = 0
        #        print(f"1111111111111u_bucket_fused_:{self.u_bucket_fused_}")
        #     else:
        #        self.u_bucket_fused_ = bucket_pilot_fused_data_temp4 - 1000.0
        #        print(f"222222222222u_bucket_fused_:{self.u_bucket_fused_}")
        # else:
        #     self.u_bucket_fused_ = bucket_pilot_fused_data_temp4 - 1000.0
        #     print(f"3333333333333u_bucket_fused_:{self.u_bucket_fused_}")

    def dzh_add_5_arm_state_contorll_function(self):

        # self.calculate_arm4_pilot += 1
      
        # if self.calculate_arm4_pilot < 50:
        #     # now = rospy.Time.now()
        #     # dt = (now - self.last_sys_sco_traj_time_).to_sec() if self.last_sys_sco_traj_time_ is not None else 0.0
        #     # self.last_sys_sco_traj_time_ = now
        #     dt = 0.02
        #     if self.wxref_arm_angle_after_filter is None:
        #         self.wxref_arm_angle_after_filter = self.wxref_arm_angle
        #     self.wxref_arm_angle_after_filter = rate_limit_filter(self.wxref_arm_angle, self.wxref_arm_angle_after_filter, dt, max_rate_up=3)
        # else:
        #     self.wxref_arm_angle_after_filter = self.wxref_arm_angle
        self.wxref_arm_angle_after_filter = self.wxref_arm_angle
        print(f"---------------------5阶段斗杆轨迹 wxref_arm_angle_after_filter:{self.wxref_arm_angle_after_filter}")
        dif_arm_anglepid5 = self.wxref_arm_angle_after_filter - self.current_angle_arm_
        # print(f"---------------------5阶段斗杆差值 dif_arm_anglepid5:{dif_arm_anglepid5}")
        # print(f"---------------------5阶段斗杆 current_angle_arm_:{self.current_angle_arm_}")

        # print(f"4444444444444444444斗杆差值dif_arm_anglepid4:{self.dif_arm_anglepid4}")
        # print(f"wxref_arm_angle_after_filter:{self.wxref_arm_angle_after_filter}")
        # print(f"current_angle_arm_:{self.current_angle_arm_}")
        # print(f"current_angle_bucket_:{self.current_angle_bucket_}")
        # print(f"current_angle_swing_:{self.current_angle_swing_}")

        

        # self.dif_arm_anglepid4 = self.wxref_arm_angle - self.current_angle_arm_ 
        # 原有提升卸载阶段控制插值，现用作卸载阶段插值
        gentle_arm4_input = [-15, -10, -5, 0, 5, 10, 15]
        gentle_arm4_output = [800, 800, 800, 1220, 1600, 1800, 1800]
        # arm_pilot_fused_data_temp4 = interpolate(self.dif_arm_anglepid4, gentle_arm4_input, gentle_arm4_output)
        # 提升阶段斗杆插值
        gentle_arm4_up_input = [-15, -10, -5, 0, 5, 10, 15]
        gentle_arm4_up_output = [400, 400, 800, 1000, 1100, 1100, 1100]


        # if (time.time() - self.phase4_start_time <= 3.0 and
        #     time.time() - self.phase4_start_time > 0 ):
        #     # 用的是[400, 400, 800, 1000, 1100, 1200, 1300]插值

            
        #     arm_pilot_fused_data_temp4 = interpolate(dif_arm_anglepid4, gentle_arm4_up_input, gentle_arm4_up_output)
        #     # print(f"-------------3s 成立 arm_pilot_fused_data_temp4:{arm_pilot_fused_data_temp4}")
        #     # print("-----提升------")
        # else:
        #     # 用的是 [400, 400, 800, 1220, 1800, 2000, 2000]插值
        #     arm_pilot_fused_data_temp4 = interpolate(dif_arm_anglepid4, gentle_arm4_input, gentle_arm4_output)
        #     # print(f"-------------3s else arm_pilot_fused_data_temp4:{arm_pilot_fused_data_temp4}")
        #     # print("-----卸载-----:", arm_pilot_fused_data_temp4)
        # # print(f"---------------------计时phase4_start_time:{time.time()}")
        arm_pilot_fused_data_temp4 = interpolate(dif_arm_anglepid5, gentle_arm4_input, gentle_arm4_output)
            
        self.u_arm_fused_ = arm_pilot_fused_data_temp4 - 1000.0
        # print(f"---------------------5阶段斗杆输出 u_arm_fused_:{self.u_arm_fused_}")

        if self.arm_pitch <-100:
            if self.u_arm_fused_ > 500:
                self.u_arm_fused_ = 500
                # print(f"---------------------4阶段斗杆arm_pitch <-100 u_arm_fused_:{self.u_arm_fused_}")
            if self.u_arm_fused_ < -300:
                self.u_arm_fused_ = -300  
                # print(f"---------------------4阶段斗杆arm_pitch >-100 u_arm_fused_:{self.u_arm_fused_}")          
        else:
            if self.u_arm_fused_ > 1000:
                self.u_arm_fused_ = 1000
            if self.u_arm_fused_ < -1000:
                self.u_arm_fused_ = -1000
        




    def dzh_add_4_arm_state_contorll_function(self):

        # self.calculate_arm4_pilot += 1
      
        # if self.calculate_arm4_pilot < 50:
        #     # now = rospy.Time.now()
        #     # dt = (now - self.last_sys_sco_traj_time_).to_sec() if self.last_sys_sco_traj_time_ is not None else 0.0
        #     # self.last_sys_sco_traj_time_ = now
        #     dt = 0.02
        #     if self.wxref_arm_angle_after_filter is None:
        #         self.wxref_arm_angle_after_filter = self.wxref_arm_angle
        #     self.wxref_arm_angle_after_filter = rate_limit_filter(self.wxref_arm_angle, self.wxref_arm_angle_after_filter, dt, max_rate_up=3)
        # else:
        #     self.wxref_arm_angle_after_filter = self.wxref_arm_angle
        self.wxref_arm_angle_after_filter = self.wxref_arm_angle
        # print(f"---------------------4阶段斗杆轨迹 wxref_arm_angle_after_filter:{self.wxref_arm_angle_after_filter}")
        self.dif_arm_anglepid4 = self.wxref_arm_angle_after_filter - self.current_angle_arm_
        # print(f"---------------------4阶段斗杆差值 dif_arm_anglepid4:{self.dif_arm_anglepid4}")
        # print(f"---------------------4阶段斗杆 current_angle_arm_:{self.current_angle_arm_}")
        # print(f"---------------------4阶段斗杆 wxref_arm_angle_after_filter:{self.wxref_arm_angle_after_filter}")

        # print(f"4444444444444444444斗杆差值dif_arm_anglepid4:{self.dif_arm_anglepid4}")
        # print(f"wxref_arm_angle_after_filter:{self.wxref_arm_angle_after_filter}")
        # print(f"current_angle_arm_:{self.current_angle_arm_}")
        # print(f"current_angle_bucket_:{self.current_angle_bucket_}")
        # print(f"current_angle_swing_:{self.current_angle_swing_}")

        

        # self.dif_arm_anglepid4 = self.wxref_arm_angle - self.current_angle_arm_ 
        # 原有提升卸载阶段控制插值，现用作卸载阶段插值
        # gentle_arm4_input = [-15, -10, -5, 0, 5, 10, 15]
        # gentle_arm4_output = [800, 800, 800, 1220, 1400, 1600, 1600]

        # gentle_arm4_input = [-15, -10, -5, 0, 5, 10, 15]
        # gentle_arm4_output = [800, 800, 800, 1220, 1400, 1500, 1600]


        gentle_arm4_input = [-15, -10, -5, 0, 5, 10, 15]
        gentle_arm4_output = [800, 800, 800, 1220, 1600, 1700, 1800]
        # arm_pilot_fused_data_temp4 = interpolate(self.dif_arm_anglepid4, gentle_arm4_input, gentle_arm4_output)
        # 提升阶段斗杆插值
        gentle_arm4_up_input = [-15, -10, -5, 0, 5, 10, 15]
        gentle_arm4_up_output = [400, 400, 800, 1000, 1200, 1300, 1400] 


        if (time.time() - self.phase4_start_time <= 3.0 and
            time.time() - self.phase4_start_time > 0 ):
            # 用的是[400, 400, 800, 1000, 1100, 1200, 1300]插值

            
            arm_pilot_fused_data_temp4 = interpolate(self.dif_arm_anglepid4, gentle_arm4_up_input, gentle_arm4_up_output)
        else:
            # 用的是 [400, 400, 800, 1220, 1800, 2000, 2000]插值
            arm_pilot_fused_data_temp4 = interpolate(self.dif_arm_anglepid4, gentle_arm4_input, gentle_arm4_output)
            
        self.u_arm_fused_ = arm_pilot_fused_data_temp4 - 1000.0
        # print(f"---------------------4阶段斗杆输出 u_arm_fused_:{self.u_arm_fused_}")

        if self.arm_pitch <-100:
            if self.u_arm_fused_ > 500:
                self.u_arm_fused_ = 500
                # print(f"---------------------4阶段斗杆arm_pitch <-100 u_arm_fused_:{self.u_arm_fused_}")
            if self.u_arm_fused_ < -300:
                self.u_arm_fused_ = -300  
                # print(f"---------------------4阶段斗杆arm_pitch >-100 u_arm_fused_:{self.u_arm_fused_}")          
        else:
            if self.u_arm_fused_ > 1000:
                self.u_arm_fused_ = 1000
            if self.u_arm_fused_ < -1000:
                self.u_arm_fused_ = -1000
                
        # print(f"---------------------4阶段斗杆回转current_angle_swing_:{self.current_angle_swing_}")
        # print(f".------------------------------------u_arm_fused_     {self.u_arm_fused_}")
# 
        # self.add_4_arm_state_contorll_function()

        # real_arm_angle_radian=real_arm_angle*(M_PI/180);
        #  ref_bucket_cutting_angle= calculateBucketReference(real_arm_angle_radian)*180/M_PI;
      
        # if self.calculate_arm4_pilot < 20:
        #      if self.u_arm_fused_ > 0:
        #         self.u_arm_fused_ = 0



    def dzh_add_4_swing_state_contorll_function(self):

        # if self.seqactionmode == 5:
        #         self.record_2_wxref_swing_angle= self.record_3_wxref_swing_angle
        #         self.record_2_current_angle_swing_end=self.record_3_current_angle_swing_end

        # [批III B2] 原 amendment 解缠计算已删(键 record_2_wxref/record_2_current_angle_swing_end)

        real_swing_angle_velocity_input = [-40, -40, -32, -18, -9, -2, 0, 2, 9, 18, 32, 40, 40]  # -左 +右dps = °/s 范围  -327dps 至 +327dps
        real_swing_angle_velocity_output = [15, 15, 15, 10, 5, 2, 0, 2, 5, 10, 15, 15, 15]  # jisuancuowu 

        ref_swing_angle_temp_4 = abs(interpolate(self.current_velovity_swing_, real_swing_angle_velocity_input, real_swing_angle_velocity_output))
        print(f"4阶段--角速度current_velovity_swing_:{self.current_velovity_swing_}")
        
        # [批II T2] 误差=按上游回转方向意图(同 P2); allow_long=False 用于 phase5:
        # 该段计数器每帧重置会使锁存失效, 故保持/卸载段一律最短路径(批I R3)
        _restart4 = (self.calculate_swing_speed_fast_slow_4 < 1
                     or abs(angle_diff2normal_area(self.wxref_swing_angle - self.swing_ref_prev_4))
                     > SWING_RETARGET_DEG)
        _flag_now4 = getattr(self, 'swing_flag_debounced_', self.swing_clockwise_switch)
        _flag_changed4 = (_flag_now4 != self.swing_dir_flag_prev_4)
        self.swing_dir_flag_prev_4 = _flag_now4
        # [批V-限速] 捕获调用前方向状态(同 P2).
        _old_lock4, _old_arc4 = self.swing_long_lock_4, self.swing_arc_4
        dif_swing_angleadd_4, self.swing_long_lock_4, self.swing_arc_4, self.swing_terminal_lock_4 = swing_error_by_direction(
            self.wxref_swing_angle, self.current_angle_swing_, _flag_now4,
            self.wxref_swing_angle, self.swing_arc_4, self.swing_long_lock_4, _restart4,
            self.swing_terminal_lock_4, _flag_changed4, self.seqactionmode != 5)
        self.swing_ref_prev_4 = self.wxref_swing_angle
        # [批III B2] 纯诊断快照: 本阶段带符号误差与本次弧长(不参与控制)
        self.swing_err_signed_diag, self.swing_arc_diag = dif_swing_angleadd_4, self.swing_arc_4

        dif_swing_angle_4 = abs(dif_swing_angleadd_4)
        print(f"4阶段-------------wxref_swing_angle:{self.wxref_swing_angle}")
        print(f"4阶段-------------dif_swing_angleadd_4:{dif_swing_angleadd_4}")
        


        # print(f"777777777777777wxref_swing_angle:{self.wxref_swing_angle}")
        # print(f"current_angle_arm_:{self.current_angle_arm_}")
        # print(f"current_angle_bucket_:{self.current_angle_bucket_}")
        # print(f"current_angle_swing_:{self.current_angle_swing_}")
        # cankaojiaodu xianfu
        # [缺陷A修复] 移除 abs 速度补偿: 幅值=|最短路径差|
        dif_swing_angle_end_4 = dif_swing_angle_4

        # print(f"---------------------4阶段斗杆轨迹 wxref_arm_angle_after_filter:{self.wxref_arm_angle_after_filter}")
        armdiff_anglepid4 = self.wxref_arm_angle - self.current_angle_arm_
        # gentle_swing_angle_input = [0,       30,    45, 65,    80,   100,  140, 180, 360]
        # gentle_swing_angle_output = [0.55, 0.55, 0.55,  0.55, 0.50, 0.50,0.50,  0.55, 0.55]
                
        gentle_swing_angle_input = [0,       30,    45, 65,    80,   100,  140, 180, 360]
        gentle_swing_angle_output = [0.55, 0.55, 0.55,  0.55, 0.52, 0.52,0.52,  0.55, 0.55]
        

        gentle_swing_input = [0, 1, 3, 5, 25, 30, 45, 90, 180, 360]
        gentle_swing_output = [0, 0, 200, 450, 600, 750, 900, 1000, 1000, 1000]

        gentle_armdiff_input = [0, 10, 30, 50, 70, 90]
        gentle_armdiff_output = [0, 0, 50, 100, 200, 200]

        # 90度参数

        # gentle_swing_input = [0, 1, 3, 5, 25, 30, 45, 90, 180, 360]
        # gentle_swing_output = [0, 0, 200, 450, 600, 850, 900, 1000, 1000, 1000]

        # gentle_swing_input = [0, 1, 3, 10, 25, 30, 45, 90, 180, 360]
        # gentle_swing_output = [0, 0, 200, 350, 500, 700, 700, 700, 700, 700]

        # gentle_swing_input_slow = [0, 1, 3, 10, 25, 30, 45, 90, 180, 360]
        # gentle_swing_output_slow = [0, 0, 100, 150, 200, 300, 400, 700, 700, 700]

        gentle_swing_input_slow = [0, 1, 3, 5, 15, 30, 35, 45,90, 180, 360]
        gentle_swing_output_slow = [0, 0, 100, 300, 400, 400, 500,550, 600, 700, 700]

        gentle_swing_input_slow_5= [-10,  0,  1,  3,    5, 15, 30,  35,   45,  90, 180, 360]
        gentle_swing_output_slow_5 = [0,  0,  0, 100, 300, 400, 400, 450,500, 500, 500, 500]

        # gentle_swing_input_slow_7 = [0, 1, 3, 5, 15, 30, 35, 45,90, 180, 360]
        # gentle_swing_output_slow_7 = [0, 0, 150, 300, 400, 400, 400,400, 600, 700, 700]
                # 对异常的差值划归到[-180,+180)之间，正常的差值不作更改
        print("Before  self.dif_swing_angle_end_: {}".format(dif_swing_angle_end_4))
        # [缺陷A修复] 不再 wrap 别名: 幅值已为|最短路径差|
        print("dif_swing_angle_end_4: {}".format(dif_swing_angle_end_4))

        swing_pilot_fused_data_temp_high = interpolate(dif_swing_angle_end_4, gentle_swing_input, gentle_swing_output)
        swing_pilot_fused_data_temp_slow = interpolate(dif_swing_angle_end_4, gentle_swing_input_slow, gentle_swing_output_slow)
        swing_pilot_fused_data_temp_slow_5 = interpolate(dif_swing_angle_end_4, gentle_swing_input_slow_5, gentle_swing_input_slow_5)
        armdiff_swing_pilot_fused_data_temp = interpolate(armdiff_anglepid4, gentle_armdiff_input, gentle_swing_output)
        # swing_pilot_fused_data_temp_slow_7 = interpolate(dif_swing_angle_end_4, gentle_swing_input_slow_7, gentle_swing_output_slow_7)

        # 放200处  calculate_swing_speed_fast_slow_= 0.0; 
        self.calculate_swing_speed_fast_slow_4 += 1
        # [批III B2] 原 counter<2 入口快照 record_current_angle_swing_4=amendment 已删.
        #   counter 自增保留 —— restart 判据(counter<1)仍依赖它.

        # print(f"swing_angle_percent:{swing_angle_percent}")
        if self.seqactionmode == 5:
            self.calculate_swing_speed_fast_slow_4 =0
            # [清理] phase5门控降嵌套: if/else 改条件表达式 (语义不变)
            swing_pilot_fused_data_temp_4 = 0 if self.current_angle_boom_ < 12 else swing_pilot_fused_data_temp_slow
            print(f"5阶段 swing_pilot_fused_data_temp_4:{swing_pilot_fused_data_temp_4}")
        else:
            # [批III M1] 同 P2: 百分比与中点统一按实际弧长 arc 计, 长边/最短路径合并(原 if/else 消除).
            # 旧最短路径式用 comp=min/max(wxref, truck_swive) 与解缠域 record/amendment 相减,
            # 跨零不同圈 → 中点错位 → 恒慢表. 实机 swing_slow.bag phase4(t=44.364):
            #   snap4=320.526 wxref=29.473 truck_swive=379.473→%360=19.473 → comp=max=29.473,
            #   |snap4-comp|=291.05→percent=0.55 → 旧中点=160.45, 而 amendment∈[320,387](守卫键
            #   record_2_wxref=267.976 是上一阶段残值) → 恒判慢; 实机 e=46.967 时 u=552.19
            #   与慢表插值 552.19 逐位相同(快表应 904.4). 全段 70.1% 帧走慢表.
            # 注: truck_swive 入口已 %360(批II T1), 其自身无缺陷; 问题是与解缠域混用, 故不再参与快慢判定.
            swing_angle_err = abs(self.swing_arc_4)
            swing_angle_percent = interpolate(swing_angle_err, gentle_swing_angle_input, gentle_swing_angle_output)
            # [批III A] 中点变量 High_Slow_Switch_Values_4 已删(只写不读), 判定等价式即下式.
            use_fast_4 = abs(dif_swing_angleadd_4) > (1.0 - swing_angle_percent) * abs(self.swing_arc_4)
            swing_pilot_fused_data_temp_4 = swing_pilot_fused_data_temp_high if use_fast_4 else swing_pilot_fused_data_temp_slow

            # [震荡修复-组1 O1] 近目标(|e|<10°)幅值×0.5: 压单步冲量治到位超调 (离线扫参定, 待实机复核)
            if dif_swing_angle_4 < 10.0:
                swing_pilot_fused_data_temp_4 = swing_pilot_fused_data_temp_4 * 0.5

        # [清理A3] 符号if/else降为条件表达式 (保留原运算顺序, 浮点逐字不变)
        swing_pilot_fused_data_temp2_4 = (0 - swing_pilot_fused_data_temp_4 - armdiff_swing_pilot_fused_data_temp - 100.0) if dif_swing_angleadd_4 < 0 else (swing_pilot_fused_data_temp_4 + armdiff_swing_pilot_fused_data_temp)

        # [震荡修复-组1 O2] 速度阻尼(电气刹车) b档自适应门控: 巡航(|e|>=th)全速不阻尼; 近目标线性接入
        # th=max(15, 0.9*|v|) ≈ 刹车距离 v*(delay+tau), 不用标定实机vmax; 实机y与角度增量反向(bag 694/698)→真速度=-y
        vel_signed = -self.current_velovity_swing_
        brake_th = max(15.0, 0.9 * abs(vel_signed))
        brake_w = min(1.0, max(0.0, brake_th - dif_swing_angle_4))
        swing_pilot_fused_data_temp2_4 = swing_pilot_fused_data_temp2_4 - 24.0 * vel_signed * brake_w


        # [清理] 死分支删除: A修复后 |e|<=180, >180 永不成立; 原两分支同值
        swing_pilot_fused_data_temp_end_4 = swing_pilot_fused_data_temp2_4

        # self.swing_integral_control_4 = self.update_integral_swing_control(-250, 250, 13.0, dif_swing_angleadd_4, 10.0)
        self.swing_integral_control_4 = self.update_integral_swing_control(-200, 200, 15.0, dif_swing_angleadd_4, 15.0)
        self.u_swing_fused_ = (swing_pilot_fused_data_temp_end_4+ self.swing_integral_control_4)
        # [震荡修复-组1 O3] 到位死区+滞环锁存: |e|<1且|v|<3锁存u=0; |e|>2解锁 (b档配套: 速度阈放宽以锁住小幅抖振)
        # [清理A4] 滞环进入/解锁降为条件表达式链 (带内保持上帧latch, 语义不变)
        self.swing_hold_latch_ = True if (dif_swing_angle_4 < 1.0 and abs(vel_signed) < 3.0) else (False if dif_swing_angle_4 > 2.0 else getattr(self, 'swing_hold_latch_', False))
        if getattr(self, 'swing_hold_latch_', False):
            self.u_swing_fused_ = 0.0
            # [震荡修复-组1 O3] 锁存期间清积分(输出+累加器): 防 |e|<2 残差逐帧绕满, 解锁瞬间±200踢跳
            self.swing_integral_control_4 = 0.0
            self.integral_swing_error = 0.0
        # [批V-限速] 意图反向输出限速(同 P2, _4 状态): phase5 计数器每帧重置→_restart4 恒真→永不激活.
        _reversal4 = (_flag_changed4 and not _restart4
                      and (self.swing_long_lock_4 != _old_lock4
                           or (_old_arc4 != 0.0 and self.swing_arc_4 != 0.0
                               and (_old_arc4 < 0.0) != (self.swing_arc_4 < 0.0))))
        if _reversal4:
            self.swing_slew_active_4 = True
        if self.swing_slew_active_4:
            _du4 = self.u_swing_fused_ - self.swing_u_prev_4
            if abs(_du4) > SWING_REVERSAL_SLEW:
                self.u_swing_fused_ = self.swing_u_prev_4 + math.copysign(SWING_REVERSAL_SLEW, _du4)
            else:
                self.swing_slew_active_4 = False
        self.swing_u_prev_4 = self.u_swing_fused_
        # self.u_swing_fused_ = swing_pilot_fused_data_temp_end_4
        print(f"回转输出u_swing_fused_:{self.u_swing_fused_}")  
        self.calculate_arm4_pilot += 1
        # if self.calculate_arm4_pilot<200:
        #     self.record_4_wxref_swing_angle= self.wxref_swing_angle
        #     self.record_4_current_angle_swing_end=self.current_angle_swing_
        # else:
        #     if self.current_angle_bucket_ > -60.0:
        #         if self.record_4_swing_clockwise_switch==self.swing_clockwise_switch:
        #             self.record_4_wxref_swing_angle= self.wxref_swing_angle   
        #             self.record_4_current_angle_swing_end=self.current_angle_swing_
        #             self.record_4_4_wxref_swing_angle=self.wxref_swing_angle
        #         else:
        #             self.record_4_wxref_swing_angle= self.record_4_4_wxref_swing_angle
        #             self.record_4_current_angle_swing_end=self.current_angle_swing_
        #     else:
        #         self.record_4_wxref_swing_angle= self.wxref_swing_angle
        #         self.record_4_current_angle_swing_end=self.current_angle_swing_
        # print(f"4阶段记录record_4_wxref_swing_angle:{self.record_4_wxref_swing_angle}") 
        # print(f"4阶段记录record_4_current_angle_swing_end:{self.record_4_current_angle_swing_end}") 




        # # 提升阶段斗杆插值
        # gentle_arm4_up_input = [-15, -10, -5, 0, 5, 10, 15]
        # gentle_arm4_up_output = [400, 400, 800, 1000, 1100, 1200, 1200]
        # arm_pilot_fused_data_temp4 = interpolate(self.dif_arm_anglepid4, gentle_arm4_up_input, gentle_arm4_up_output)
        # print("-----提升------")
            
        
# 6阶段 动臂、铲斗
    def dzh_add_6_state_contorll_function(self):
        # gentle_boom6_input = [-2.00, -1.00, -0.50,    0.10, 0.15, 0.45,  1.00,2.00]
        # gentle_boom6_output = [2000, 1500, 1500, 1400, 1000, 800,600, 650]
        bucket_truck_distance_add=self.bucket_truck_distance-self.stage6_bridge_the_gap

        gentle_boom6_input = [-2.00, -1.00, -0.50,    0.10, 0.15,0.25, 0.45,  1.00,2.00]
        gentle_boom6_output = [1700, 1500,    1500,   1400,    1300, 700,600,500, 500]
        boom_pilot_fused_data_temp6 = interpolate(bucket_truck_distance_add, gentle_boom6_input, gentle_boom6_output)
        self.u_boom_fused_ = boom_pilot_fused_data_temp6 - 1000.0

        self.wxref_arm_angle_after_filter = self.wxref_arm_angle
        # print(f"666666wxref_arm_angle_after_filter_:{self.wxref_arm_angle_after_filter}") 
        self.dif_arm_anglepid6 = self.wxref_arm_angle_after_filter - self.current_angle_arm_        
        if self.dif_arm_anglepid6<0:
            if self.current_angle_bucket_ <-70 and self.current_angle_arm_>-120:
            # if self.current_angle_arm_ >-50 and self.current_angle_arm_<20:
            # if self.current_angle_bucket_ >-50 and self.current_angle_bucket_<0:
                self.u_boom_fused_ = boom_pilot_fused_data_temp6 - 1000.0   
            else:
                self.u_boom_fused_ = -200
        else:
            self.u_boom_fused_ = boom_pilot_fused_data_temp6 - 1000.0 

        # print(f"self.u_boom_fused_1111:{self.u_boom_fused_}")

        # print(f"self.bucket_truck_distance1111:{self.bucket_truck_distance}")
         
        self.ref_bucket_cutting_angle6 = -125-self.current_angle_arm_-self.current_angle_boom_
        print(f"6666666666666666 self.ref_bucket_cutting_angle6:{self.ref_bucket_cutting_angle6}")
        # self.ref_bucket_cutting_angle6 = 0

        self.dif_bucket_anglepid6 = self.ref_bucket_cutting_angle6 - self.current_angle_bucket_
        # print(f"self.dif_bucket_anglepid6:{self.dif_bucket_anglepid6}")
        # print(f"self.ref_bucket_cutting_angle6:{self.ref_bucket_cutting_angle6}")
# 
        gentle_bucket6_input = [-15, -10, -5,-3, 0,3, 5,10, 15, 20]
        gentle_bucket6_output = [200, 400, 600,1000, 1000, 1000,1400, 1500, 1500, 1500]

        self.bucket_pilot_fused_data_temp6 = interpolate(self.dif_bucket_anglepid6, gentle_bucket6_input, gentle_bucket6_output)
        # print(f"self.bucket_pilot_fused_data_temp6:{self.bucket_pilot_fused_data_temp6}")
        self.u_bucket_fused_ = self.bucket_pilot_fused_data_temp6 - 1000.0
# 6阶段 斗杆
    def dzh_add_6_arm_state_contorll_function(self):
        self.wxref_arm_angle_after_filter = self.wxref_arm_angle
        # print(f"666666wxref_arm_angle_after_filter_:{self.wxref_arm_angle_after_filter}") 
        self.dif_arm_anglepid6 = self.wxref_arm_angle_after_filter - self.current_angle_arm_
        # print(f"7777777-dif_arm_anglepid6:{self.dif_arm_anglepid6}") 

        # self.dif_arm_anglepid4 = self.wxref_arm_angle - self.current_angle_arm_ 

        # 原有提升卸载阶段控制插值，现用作卸载阶段插值
        gentle_arm6_input = [-15, -10, -5, 0, 5, 10, 15]
        gentle_arm6_output = [400, 400, 500, 1200, 1400, 1450, 1500]
        gentle_arm6_distance_input = [-2.00, -1.00, -0.50,    0.10, 0.15,0.20, 0.45,  1.00,2.00]
        gentle_arm6_distance_output = [0, 0,         -100,     -100, -100, -100,-100,0, 0]
        # arm_pilot_fused_data_temp6 = interpolate(self.dif_arm_anglepid6, gentle_arm6_input, gentle_arm6_output)

        # self.dif_boom_anglepid4 = self.wxref_boom_angle - self.current_angle_boom_
        

        if self.dif_arm_anglepid6<0:
            arm_pilot_fused_data_temp6 = interpolate(self.dif_arm_anglepid6, gentle_arm6_input, gentle_arm6_output)
            self.u_arm_fused_ = arm_pilot_fused_data_temp6 - 1000.0
        else:
            if abs(self.dif_arm_anglepid6)<2:
                self.u_arm_fused_=0
            else:
                bucket_truck_distance_add=self.bucket_truck_distance-self.stage6_bridge_the_gap
                arm_pilot_fused_data_temp6 = interpolate(self.dif_arm_anglepid6, gentle_arm6_input, gentle_arm6_output)
                arm_pilot_fused_data_temp7 = interpolate(bucket_truck_distance_add, gentle_arm6_distance_input, gentle_arm6_distance_output)
                

                self.u_arm_fused_ = arm_pilot_fused_data_temp6 -arm_pilot_fused_data_temp7-1000.0

        # self.u_arm_fused_ = arm_pilot_fused_data_temp6 - 1000.0
# 7阶段  
    def dzh_add_7_state_contorll_function(self):
        # gentle_boom6_input = [-2.00, -1.00, -0.50,    0.10, 0.15, 0.45,  1.00,2.00]
        # gentle_boom6_output = [2000, 1500, 1500, 1400, 1000, 800,600, 650]
        bucket_ground_distance_add=self.bucket_ground_distance  #这个高度需要触底去量s 
        print(bucket_ground_distance_add)

        gentle_boom7_input = [-2.00, -1.00, -0.50,    0.10, 0.15,0.20, 0.45,  1.00,2.00]
        gentle_boom7_output = [1500, 1450, 1400, 1000, 900, 700,550,500, 500]
        boom_pilot_fused_data_temp7 = interpolate(bucket_ground_distance_add, gentle_boom7_input, gentle_boom7_output)
        self.u_boom_fused_ = boom_pilot_fused_data_temp7 - 1000.0
        # dif_swing_angle

        # self.wxref_arm_angle_after_filter = self.wxref_arm_angle
        # # print(f"666666wxref_arm_angle_after_filter_:{self.wxref_arm_angle_after_filter}") 
        # self.dif_arm_anglepid7 = self.wxref_arm_angle_after_filter - self.current_angle_arm_        
        # if self.dif_arm_anglepid7<0:
        #     if self.current_angle_bucket_ <-50 and self.current_angle_arm_<-90:
        #         self.u_boom_fused_ = boom_pilot_fused_data_temp7 - 1000.0   
        #     else:
        #         self.u_boom_fused_ = -200
        # else:
        #     self.u_boom_fused_ = boom_pilot_fused_data_temp7 - 1000.0 

        # print(f"self.u_boom_fused_1111:{self.u_boom_fused_}")

        # print(f"self.bucket_truck_distance1111:{self.bucket_truck_distance}")

        self.dif_bucket_anglepid7 = self.ref_bucket_cutting_angle_stage7 - self.current_angle_bucket_
        # print(f"self.ref_bucket_cutting_angle777:{self.dif_bucket_anglepid7}")
# 
        gentle_bucket7_input = [-15, -10, -5,-3, 0,3, 5,10, 15, 20]
        gentle_bucket7_output = [0, 0, 400,1000, 1000, 1000,1400, 1600, 2000, 2000]

        bucket_pilot_fused_data_temp7 = interpolate(self.dif_bucket_anglepid7, gentle_bucket7_input, gentle_bucket7_output)
        self.u_bucket_fused_ = bucket_pilot_fused_data_temp7 - 1000.0
# 7阶段 斗杆
    def dzh_add_7_arm_state_contorll_function(self):
        self.wxref_arm_angle_after_filter = self.wxref_arm_angle
        self.dif_arm_anglepid7 = self.wxref_arm_angle_after_filter - self.current_angle_arm_

        gentle_arm7_input = [-15, -10, -5, 0, 5, 10, 15]
        gentle_arm7_output = [400, 500, 500, 700, 1400, 1450, 1500]
        gentle_arm7_distance_input = [-2.00, -1.00, -0.50,    0.10, 0.15,0.20, 0.45,  1.00,2.00]
        gentle_arm7_distance_output = [0, 0, -100, -100, -100, -100,-100,0, 0]

        print("dif_arm_anglepid7:{}".format(self.dif_arm_anglepid7))
        print("wxref_arm_after:{}".format(self.wxref_arm_angle_after_filter))
        if self.dif_arm_anglepid7<0:
            arm_pilot_fused_data_temp7 = interpolate(self.dif_arm_anglepid7, gentle_arm7_input, gentle_arm7_output)
            self.u_arm_fused_ = arm_pilot_fused_data_temp7 - 1000.0
        else:
            if abs(self.dif_arm_anglepid7)<2:
                # self.u_arm_fused_=0
                pass
            else:
                bucket_ground_distance_add=self.bucket_ground_distance
                arm_pilot_fused_data_temp7 = interpolate(self.dif_arm_anglepid7, gentle_arm7_input, gentle_arm7_output)
                arm_pilot_fused_data_temp8 = interpolate(bucket_ground_distance_add, gentle_arm7_distance_input, gentle_arm7_distance_output)
                

                self.u_arm_fused_ = arm_pilot_fused_data_temp7 -arm_pilot_fused_data_temp8-1000.0
        print("u_arm_fused_: {}".format(self.u_arm_fused_))


 

    def stop_swing_main(self):
        # Point3D bucket_pos = {5.0, -2.2, 2.3};
        truck_pos_x = 601062.4
        truck_pos_y = 3475450.76
        truck_pos_z = 17.5
        # Point3D boom_pos = {0.0, 0.0, 0.0};

        current_angular_velocity = 30.0
        current_angular_acceleration = 50.0
        stop_angle = 0.0

        boom_pos_x = self.boom_enu_point.point.x
        boom_pos_y = self.boom_enu_point.point.y
        boom_pos_z = self.boom_enu_point.point.z
        bucket_pos_x = self.bucket_enu_point.point.x
        bucket_pos_y = self.bucket_enu_point.point.y
        bucket_pos_z = self.bucket_enu_point.point.z - 1.0
        # Point3D truck_pos = {truck_enu_point.point.x, truck_enu_point.point.y, truck_enu_point.point.z};

        stop_swing = False

        stop_angle = current_angular_velocity * current_angular_velocity / (2 * current_angular_acceleration)
        angleDeg = self.compute_Angle(bucket_pos_x - boom_pos_x, bucket_pos_y - boom_pos_y, truck_pos_x - boom_pos_x, truck_pos_y - boom_pos_y)

        if abs(angleDeg) < 15:
            self.delta_target_sub_current_angle_boom = self.wxref_boom_angle - self.current_angle_boom_
            delta_height = bucket_pos_z - truck_pos_z
            # std::cout<<"delta_target_sub_current_angle_boom:    "<<delta_target_sub_current_angle_boom<<std::endl;
            if delta_height > 0.0:
                stop_swing = False
                self.bucket_is_upper_truck = True
            else:
                self.bucket_is_upper_truck = False
                stop_swing = True

        self.stop_swing_angle_flag_ = stop_swing
        if self.seqactionmode == 3:
            self.current_swing_angle_ = angleDeg + self.current_angle_swing_

    # def stop_dig_up_boom(self):
    #     if self.seqactionmode == 3:  # 挖掘阶段
    #         # 当铲斗齿尖挖掘到绝对高程下限时，停止挖掘，提升动臂
    #         if self.working_alt_down >= self.bucket_enu_point.point.z:
    #             self.stop_dig_up_boom_flag = True
    #         else:
    #             self.stop_dig_up_boom_flag = False

    # 实时计算铲斗切削角
    def calculateBucketReference(self, arm_angle):
        boom_length = 5703.58
        arm_length = 2929.94
        bucket_length = 1464.4056
        pi = math.pi
        angle_bucket_toe = 50 * pi / 180

        cos_val = math.cos(pi + arm_angle)
        cos_angle_bucket_toe = math.cos(50 * pi / 180)

        numerator1 = arm_length - boom_length * cos_val
        numerator2 = bucket_length * cos_angle_bucket_toe
        denominator = math.sqrt(boom_length * boom_length + arm_length * arm_length - 2 * boom_length * arm_length * cos_val)
        
        # 数值安全检查 - 非常重要！
        ratio1 = numerator1 / denominator
        if ratio1 > 1.0:
            ratio1 = 1.0
            rospy.logwarn("acos parameter clamped to 1.0 (was: %f)", numerator1/denominator)
        elif ratio1 < -1.0:
            ratio1 = -1.0
            rospy.logwarn("acos parameter clamped to -1.0 (was: %f)", numerator1/denominator)
        
        ratio2 = numerator2 / denominator
        if ratio2 > 1.0:
            ratio2 = 1.0
            rospy.logwarn("acos parameter clamped to 1.0 (was: %f)", numerator2/denominator)
        elif ratio2 < -1.0:
            ratio2 = -1.0
            rospy.logwarn("acos parameter clamped to -1.0 (was: %f)", numerator2/denominator)
        
        bucket_angle = math.acos(ratio1) + math.acos(ratio2) + angle_bucket_toe - 20 * pi / 180 - pi
        bucket_angle_level = math.acos(ratio1) + math.acos(ratio2) + angle_bucket_toe - 20 * pi / 180 - pi   #dai xiugai 

    def calculateBucketRef(self):
        angle_prot = 5.0
        self.raw_angle_bkt = self.bucket_azimuth_angle - self.current_angle_boom_ - self.current_angle_arm_ - angle_prot
        if self.raw_angle_bkt < self.BUCKET_ANGLE_MIN:
            self.raw_angle_bkt = self.BUCKET_ANGLE_MIN
        elif self.raw_angle_bkt > self.BUCKET_ANGLE_MAX:
            self.raw_angle_bkt = self.BUCKET_ANGLE_MAX

    def initializeInterpolationCurves(self):
        # 回转关节插值点 (手柄输入 -> 控制输出)
        self.swing_input_points = [-1.0, -0.5, 0.0, 0.5, 1.0]
        self.swing_output_points = [-0.8, -0.3, 0.0, 0.3, 0.8]

    def truck_pos_compute(self):
        if not self.truck_enu_point:
            return
            
        truck_pos = {
            'x': self.truck_enu_point.point.x,
            'y': self.truck_enu_point.point.y,
            'z': self.truck_enu_point.point.z
        }
        
        # 注意：这里需要根据实际需求实现坐标变换逻辑
        # 原C++代码使用了Eigen库，Python中可以使用numpy或类似实现
        truck_delta_pos_1 = {'x': -6.0, 'y': -1.0, 'z': -0.5}
        
        # 构建平移向量（简化版本，实际需要完整的旋转矩阵变换）
        truck_translation_last = [
            truck_pos['x'] + truck_delta_pos_1['x'],
            truck_pos['y'] + truck_delta_pos_1['y'],
            truck_pos['z'] + truck_delta_pos_1['z'],
            1.0
        ]
        
        # TODO: 实现完整的坐标变换逻辑
        # 需要根据车身IMU数据构建旋转矩阵
        # transform_rotation.prerotate(AngleAxisd(truck_roll, Vector3d::UnitX()))
        # transform_rotation.prerotate(AngleAxisd(-truck_pitch, Vector3d::UnitY()))
        # transform_rotation.prerotate(AngleAxisd(trcuk_heading, Vector3d::UnitZ()))

        
        # TODO: 实现完整的坐标变换逻辑
        # 需要根据车身IMU数据构建旋转矩阵
        trcuk_heading = 0.0
        truck_roll = 0.0
        truck_pitch = 0.0
        cx = math.cos(truck_roll)
        sx = math.sin(truck_roll)
        cy = math.cos(-truck_pitch)
        sy = math.sin(-truck_pitch)
        cz = math.cos(trcuk_heading)
        sz = math.sin(trcuk_heading)

        rx = np.array([
            [1.0, 0.0, 0.0, 0.0],
            [0.0, cx, -sx, 0.0],
            [0.0, sx, cx, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ])
        ry = np.array([
            [cy, 0.0, sy, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [-sy, 0.0, cy, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ])
        rz = np.array([
            [cz, -sz, 0.0, 0.0],
            [sz, cz, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ])

        transform_rotation = rz @ ry @ rx
        truck_translation_current = transform_rotation @ np.array(truck_translation_last)

        # 加上矿卡rtk的坐标，得到全局坐标系下的位置坐标

        return

    def compute_Angle(self, x1, y1, x2, y2):
        # 点积与叉积
        dot = x1 * x2 + y1 * y2
        cross = x1 * y2 - y1 * x2

    

        # 使用 atan2 获取带符号的角度（弧度）
        angleRad = math.atan2(cross, dot)

        # 转换为角度制
        angleDeg = angleRad * 180.0 / math.pi

        return angleDeg

    def run(self):
        
        if self.mpc_switch_ or self.mpc_switch2_:
            # mpc_switch2_ 自动循环状态机：内部驱动 seqactionmode（4卸载->2复位->7清台->3挖掘->4卸载->2复位->7清台）
            # if self.mpc_switch2_:
            #     self._mpc_switch2_update() #备用函数  清空一次记录值 
            print(f"222222jieduan:{self.seqactionmode}")
            if self.prev_seqactionmode == 3.5 and self.seqactionmode == 4:
                self.phase4_start_time = time.time()
                # self.phase4_start_active = True
            elif self.prev_seqactionmode == 5.5 and self.seqactionmode == 4:
                self.phase5to4_start_active = True
            elif self.prev_seqactionmode == 6 and self.seqactionmode == 2:
                self.phase6to2_start_active = True
            
            if self.seqactionmode != 4:
                self.phase5to4_start_active = False
            if self.seqactionmode != 2:
                self.phase6to2_start_active = False

            # 线缆功能安全，进入拖电线缆区域，停止动作并向功能安全节点请求接管。
            print("self.angle_cable_lb_deg.{}".format(self.angle_cable_lb_deg))
            print("self.angle_cable_ub_deg.{}".format(self.angle_cable_ub_deg))
            if self.angle_cable_lb_deg < self.angle_cable_ub_deg:
                if (self.current_angle_swing_ > self.angle_cable_lb_deg and
                    self.current_angle_swing_ < self.angle_cable_ub_deg):
                    is_in_sector = True
                    # self.u_swing_fused_ = 0
                    # self.u_boom_fused_ = 0
                    # self.u_arm_fused_ = 0
                    # self.u_bucket_fused_ = 0
                    # self._add_fault(self.FAULT_CABLE_TAKEOVER)
                    pass
                else:
                    is_in_sector = False
        #           self._clear_fault(self.FAULT_CABLE_TAKEOVER)
            else:
                if ((self.current_angle_swing_ > 0 and self.current_angle_swing_ < self.angle_cable_ub_deg) or 
                    (self.current_angle_swing_ > self.angle_cable_lb_deg and self.current_angle_swing_ < 360)):
                    is_in_sector = True
                else:
                    is_in_sector = False
        #           self._clear_fault(self.FAULT_CABLE_TAKEOVER)

            # 阶段跳转检测
            override_4_enable = False
            if self.prev_seqactionmode == 2 and self.seqactionmode == 3:
                if is_in_sector == True:
                    override_4_enable = True
            if self.seqactionmode != 4 and self.seqactionmode != 3:
                override_4_enable = False
            self.prev_seqactionmode = self.seqactionmode

            if self.mpc_switch2_ and self.seqactionmode == 7:

                self.dzh_add_7_arm_state_contorll_function()
                self.dzh_add_7_state_contorll_function()
                self.u_swing_fused_ = 0
                # self.dzh_add_7_swing_state_contorll_function()
                # self.calculate_swing_speed_fast_slow_ = 0.0
                # self.record_4_wxref_swing_angle = self.wxref_swing_angle
                # self.record_4_current_angle_swing_end = self.current_angle_swing_
                # self.swing_integral_control = 0.0
                # self.swing_integral_control_4 = 0.0
                # self.calculate_arm_pilot = 0
                print(f"[mpc_switch2] 7阶段(清台) seqactionmode:{self.seqactionmode}")

            elif self.seqactionmode == 2:

                # print("#222222222", self.record_2_wxref_swing_angle_end)
                
                self.calculate_arm4_pilot = 0
                self.rate_limit.set_joints(boom=(6, 50), arm=(1000, 1000.0)) 
                # self.wxref_arm_angle_after_filter = None

                # 清台循环：2阶段回转解缠的起始角参考
                if self.mpc_switch2_:
                    if self.record_1_state == 1:
                        # 第一个循环存在1阶段：沿用1阶段记录的当前回转角，不覆盖
                        pass
                    else:
                        # 无1阶段的循环：起始角取清台阶段 卸载 角
                        self.record_4_current_angle_swing_end = self.sys_unload_angle_

                
                self.SWingfeedforwardpdcontroller()
                self.add_2_arm_state_contorll_function()
                self.add_2_boom_state_contorll_function()
                
                self.add_2_2stage_switch_3stage_arm_down_function()

                if self.mpc_switch2_:
                    if self.u_boom_fused_ >= 400:
                        self.u_boom_fused_ = 400
                    elif self.u_boom_fused_ <= -400:
                        self.u_boom_fused_ = -400
                    if self.u_arm_fused_ <= -300:
                        self.u_arm_fused_ = -300
                self.calculate_swing_speed_fast_slow_4 = 0.0
                self.calculate_bucket_pilot= 0.0
                self.record_2_wxref_swing_angle= self.digpoint_angle
                self.record_2_current_angle_swing_end=self.current_angle_swing_
                self.swing_integral_control_4= 0.0
                self.record_5_state=0
                print(f"2222wxref_swing_angle:{self.wxref_swing_angle}")
                
            elif self.seqactionmode == 3:

                self.rate_limit.set_joints(boom=(15.0, 10.0), arm=(9, 1000.0), bucket=(1000, 1000.0))  
                # print(f"3jieduan:{self.u_boom_fused_}")
               
                # print("3阶段 #3333333333", self.record_2_wxref_swing_angle_end)
                # print("3阶段 #3333333333", self.record_2_wxref_swing_angle_end)
                
                self.calculate_arm4_pilot = 0
                self.calculate_bucket_pilot= 0.0
                # self.wxref_arm_angle_after_filter = None
                # self.Dig_state_controller()
                self.dzh_add_3_boom_state_contorll_function()
                # self.xy_add_3_state_contorll_function()
                self.dzh_add_3_arm_state_contorll_function()
                self.calculate_arm_pilot = 0
                
                self.dzh_add_3_state_contorll_function()
                self.calculate_swing_speed_fast_slow_ = 0.0
                self.calculate_swing_speed_fast_slow_4 = 0.0
                self.swing_integral_control_4= 0.0
                if self.record_1_state == 1:
                    self.record_2_wxref_swing_angle=self.current_angle_swing_
                    self.record_2_current_angle_swing_end=self.current_angle_swing_ 
                else:
                    self.record_2_wxref_swing_angle= self.digpoint_angle
                    self.record_2_current_angle_swing_end=self.current_angle_swing_
                
                if self.mpc_switch2_:
                    if self.record_1_state == 1:
                        # 第一个循环存在1阶段：沿用1阶段记录的当前回转角，不覆盖
                        pass
                    else:
                        # 无1阶段的循环：起始角取清台阶段 挖掘 角
                        self.record_2_wxref_swing_angle = self.clean_digpoint_angle
                # self.record_2_wxref_swing_angle= self.digpoint_angle
                # self.record_2_current_angle_swing_end=self.current_angle_swing_
                self.record_3_wxref_swing_angle= self.digpoint_angle
                self.record_3_current_angle_swing_end=self.current_angle_swing_   # 5进4 
                print(f"3jieduan3333333record_2_wxref_swing_angle:{self.digpoint_angle}")
                print(f"3jiedua33333333record_2_wxref_swing_angle:{self.current_angle_swing_}")
                self.record_4_state=0
                self.record_5_state=0
                self.u_swing_fused_ = 0


            elif self.seqactionmode == 4:
                if self.record_5_state == 5:
                    self.record_2_wxref_swing_angle=self.record_5_wxref_swing_angle
                    self.record_2_current_angle_swing_end=self.record_5_current_angle_swing_end 

                # 清台循环：4阶段为清台起始阶段
                # 回转解缠的起始角取清台阶段当前角
                if self.mpc_switch2_:
                    self.record_2_current_angle_swing_end = self.clean_digpoint_angle
                    if self.record_1_state == 1:
                        self.record_2_wxref_swing_angle=self.current_angle_swing_
                        self.record_2_current_angle_swing_end=self.current_angle_swing_ 
                self.rate_limit.set_joints(boom=(3000, 60), arm=(600, 1000.0), bucket=(45.0, 60.0)) 
                self.calculate_arm4_pilot += 1
                self.dzh_add_4_swing_state_contorll_function()
                self.dzh_add_4_arm_state_contorll_function()
                # self.dzh_add_4_swing_state_contorll_function()
                self.dzh_add_4_state_contorll_function()
                self.calculate_arm_pilot = 0
                self.calculate_swing_speed_fast_slow_ = 0.0
                 
                self.record_4_wxref_swing_angle= self.unload_angle_

                # 清台阶段记录清台的卸载为2阶段起始角
                if self.mpc_switch2_:
                    if self.record_1_state == 1:
                        # 第一个循环存在1阶段：沿用1阶段记录的当前回转角，不覆盖
                        pass
                    else:
                        # 无1阶段的循环：起始角取清台阶段卸载角
                        self.record_4_wxref_swing_angle = self.sys_unload_angle_
                
                #  self.record_4_wxref_swing_angle= self.wxref_swing_angle
                self.record_4_current_angle_swing_end=self.current_angle_swing_ 
                self.swing_integral_control= 0.0
                self.record_4_swing_clockwise_switch=self.swing_clockwise_switch
                self.record_4_state=4
                self.record_1_state =0
                # print(f"44444444jieduan:{self.u_boom_fused_}")
                # unload_angle_
                print(f"---卸载点---unload_angle_:{self.unload_angle_}")
                print(f"---车尾角---unload_angle_:{self.truck_swive_data_angle}")
                
                print(f"---方向---swing_clockwise_switch:{self.swing_clockwise_switch}")
                print(f"444444444444444record_4_wxref_swing_angle:{self.record_4_wxref_swing_angle}")
                print(f"444444444444record_4_current_angle_swing_end:{self.record_4_current_angle_swing_end}")

                # elif self.u_swing_fused_ and override_4_enable == True:
                #     pass

            elif self.seqactionmode == 5:
                self.rate_limit.set_joints(boom=(3000,8), arm=(600, 1000.0), bucket=(45.0, 20.0))  
                
                self.dzh_add_5_arm_state_contorll_function()
                self.dzh_add_4_swing_state_contorll_function()
                self.dzh_add_5_state_contorll_function()
                self.calculate_arm_pilot = 0
                self.calculate_bucket_pilot= 0.0
                self.calculate_swing_speed_fast_slow_ = 0.0
                
            
                # self.record_5_wxref_swing_angle= self.wxref_swing_angle
                self.record_5_wxref_swing_angle= self.current_angle_swing_
                self.record_5_current_angle_swing_end=self.current_angle_swing_   # 5进4 
                self.swing_integral_control= 0.0
                self.record_5_state=5
                self.record_1_state =0
            
            elif self.seqactionmode == 6:
                self.dzh_add_6_arm_state_contorll_function()
                self.dzh_add_6_state_contorll_function()
                self.u_swing_fused_ = 0.0
                self.record_7_wxref_swing_angle= self.wxref_swing_angle
                self.record_7_current_angle_swing_end=self.current_angle_swing_
                self.calculate_arm_pilot = 0
                self.calculate_bucket_pilot= 0.0
                # self.record_6_state=6


                print(f"6666666666record_7_wxref_swing_angle:{self.record_7_wxref_swing_angle}")
                print(f"66666666666record_7_current_angle_swing_end:{self.record_7_current_angle_swing_end}")
        
                self.swing_integral_control_7= 0.0



            elif self.seqactionmode == 5.5 or self.seqactionmode == 3.5 or self.seqactionmode == 4.5 :
                self.u_swing_fused_ = 0.0
                self.u_boom_fused_ = 0.0
                self.u_arm_fused_ = 0.0
                self.u_bucket_fused_ = 0.0
                print(f"5.55555555u_swing_fused_:{self.u_swing_fused_}")
            elif self.seqactionmode == 2.5:
                pass

            elif self.seqactionmode == 1:

                self.record_4_wxref_swing_angle= self.current_angle_swing_
                self.record_4_current_angle_swing_end=self.current_angle_swing_

                print(f"1111111111111111record_4_wxref_swing_angle:{self.record_4_wxref_swing_angle}")
                print(f"111111111111111record_4_wxref_swing_angle:{self.record_4_wxref_swing_angle}")
                self.u_swing_fused_ = 0.0
                self.u_boom_fused_ = 0.0
                self.u_arm_fused_ = 0.0
                self.u_bucket_fused_ = 0.0

                self.calculate_arm4_pilot = 0
                self.swing_integral_control= 0.0
                self.swing_integral_control_4=0.0
                self.swing_integral_control_7= 0.0
                self.record_4_state=0
                self.calculate_arm_pilot = 0
                self.record_1_state=1

                # self.wxref_arm_angle_after_filter = None

                # self.calculate_arm_pilot = 0
                # self.calculate_bucket_pilot= 0.0
                # self.calculate_swing_speed_fast_slow_ = 0.0
                # self.calculate_swing_speed_fast_slow_4 = 0.0
            else:
                self.rate_limit.set_joints(boom=(3000, 1000.0), arm=(600, 1000.0))  
                self.calculate_arm4_pilot = 0
                # self.wxref_arm_angle_after_filter = None

                self.calculate_arm_pilot = 0
                self.calculate_bucket_pilot= 0.0
                self.calculate_swing_speed_fast_slow_ = 0.0
                self.calculate_swing_speed_fast_slow_4 = 0.0

            # 限幅
            if self.u_swing_fused_ > 1000:
                self.u_swing_fused_ = 1000
            if self.u_swing_fused_ < -1000:
                self.u_swing_fused_ = -1000
            if self.u_boom_fused_ > 1000:
                self.u_boom_fused_ = 1000
            if self.u_boom_fused_ < -1000:
                self.u_boom_fused_ = -1000
            if self.u_arm_fused_ > 1000:
                self.u_arm_fused_ = 1000
            if self.u_arm_fused_ < -1000:
                self.u_arm_fused_ = -1000
            if self.u_bucket_fused_ > 1000:
                self.u_bucket_fused_ = 1000
            if self.u_bucket_fused_ < -1000:
                self.u_bucket_fused_ = -1000
            if is_in_sector and is_in_sector is not None:
                self.u_swing_fused_ = 0
                self.u_boom_fused_ = 0
                self.u_arm_fused_ = 0
                self.u_bucket_fused_ = 0

            # 回转中值滤波
            # if self.seqactionmode != 2:
            #     self.u_swing_fused_ = self.medianFilter(self.u_swing_fused_, self.window_)
        else:
            self.u_swing_fused_ = 0.0
            self.u_boom_fused_ = 0.0
            self.u_arm_fused_ = 0.0
            self.u_bucket_fused_ = 0.0
        self.last_seqactionmode = self.seqactionmode


        u_fused_msg = Quaternion()
        u_fused_msg.x = self.u_swing_fused_
        u_fused_msg.y = self.u_boom_fused_
        u_fused_msg.z = self.u_arm_fused_
        u_fused_msg.w = self.u_bucket_fused_
        self.u_fused_pub_.publish(u_fused_msg)
        # test_topic
        test_u_fused_msg = Quaternion()
        # [批III B2] 诊断语义变更(对外接口, 已确认): 原 .x=解缠角 amendment / .y=P4 amendment 快照
        #   改为当前阶段的"带符号误差 e_dir"与"本次转动弧长 arc" —— M1 后这两个量才真正决定
        #   快慢表与方向, 排查价值高于已退场的解缠角. 老 bag 的 .x/.y 仍是旧语义, 回放脚本需区分.
        test_u_fused_msg.x = self.swing_err_signed_diag
        test_u_fused_msg.y = self.swing_arc_diag
        test_u_fused_msg.z = self.record_4_wxref_swing_angle
        test_u_fused_msg.w = self.swing_integral_control_4     
        self.test_u_fused_pub_.publish(test_u_fused_msg)


    #功能安全相关内容
     # ---------- 故障码管理 ----------
    def _add_fault(self, fault_bit):
        with self.fault_lock:
            self.error_code |= fault_bit

    def _clear_fault(self, fault_bit):
        with self.fault_lock:
            self.error_code &= ~fault_bit
    def pack_data(self):
        with self.fault_lock:
            # 低十六位故障码
            error_asL16 = self.error_code & 0xFFFF
            hb = self.heartbeat
            self.heartbeat = (self.heartbeat + 1) % 256
        return ((hb & 0xFF)<< 16) | error_asL16
    def publish_10hz_task(self):
        """10Hz 发布任务（后台线程执行）"""
        # 初始化 10Hz 发布器
        pub = rospy.Publisher("/action_controlSafety_topic", UInt32, queue_size=10)
        msg = UInt32()         
        # 10Hz 专用 Rate（独立于主线程的 50Hz）
        loop_rate_10hz = rospy.Rate(10)  # 10Hz

        # 后台线程循环，直到 ROS 节点退出
        while not rospy.is_shutdown():
            try:
                
                msg.data = self.pack_data()
                pub.publish(msg)

                # rospy.loginfo("heartbeat=%d, error=%d", heartbeat, error_code)
                loop_rate_10hz.sleep()  # 休眠至 10Hz 周期
            except rospy.ROSInterruptException:
                break
