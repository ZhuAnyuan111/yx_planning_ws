# -*- coding: utf-8 -*-
"""极简轨迹执行节点（simple_traj_exec）

设计口径（相对旧 action_fused_node 的取舍）：
  保留：
    - 输出协议不变: /fused_controller_joystick_topic (Quaternion,
      x/y/z/w = swing/boom/arm/bucket 手柄量, 范围 ±1000, 中位 0)
    - 误差->手柄量 分段线性插值曲线（每关节独立, yaml 可配）
    - 抗饱和积分（误差超阈值清零 + 输出限幅, 默认仅回转启用）
    - 参考角速率限制（deg/s, 防止上游目标跳变直接打满手柄）
    - 误差死区（近目标输出 0, 防液压抖振）
    - 功能安全字 /action_controlSafety_topic (UInt32, 10Hz,
      高16位心跳 0-255 循环 | 低16位故障掩码), 与旧节点格式一致
  新增（补旧节点安全洞）：
    - 轨迹 / 关节反馈 / 回转反馈 断流门控: 超时立即四轴清零并上报故障位
    - 使能开关未打开时输出恒零
  保留（辅助测量输出, 不参与控制门控）：
    - /bucket_real_position (PointStamped): 齿尖本体系坐标,
      来自 /RealBktPosXYZ (x=-raw.y, y=raw.x, z=raw.z), 与旧节点一致
    - /bucket_terrain_delta_position (PointStamped): 齿尖离地高度,
      x=齿尖z, y=齿尖z+base_height, z=齿尖z-邻域地面均高+gridmap_height_err,
      地面均高取 /excavation_gridmap1 中齿尖XY±0.2m邻域有效栅格均值
  删除：
    - /Sys_SeqAction 阶段状态机及全部分阶段控制律
    - record_N_* 解缠快照寄存器 / 回转方向标志分支
    - 卸载点圆域高程 / 满厢检测 / 物理状态机 等其余感知职能
  注意（已知取舍）：
    - 回转误差取最短路径 ((target-current+180)%360)-180，
      不区分上游期望的旋转方向；若上游轨迹本身连续（相邻帧差 <180°），
      最短路径即等价于跟随轨迹方向。
"""

import math
import threading
from dataclasses import dataclass, field
from typing import Dict, List, Optional

import numpy as np
import rospy
from std_msgs.msg import Bool, Float32, UInt32
from geometry_msgs.msg import Pose, Quaternion, Point, PointStamped
from grid_map_msgs.msg import GridMap


JOINTS = ('swing', 'boom', 'arm', 'bucket')

# 故障位定义（低16位掩码）
FAULT_TRAJ_TIMEOUT = 0x01      # /Sys_SCo_Traj 断流
FAULT_JOINT_TIMEOUT = 0x02     # /joints_angle 断流
FAULT_SWING_TIMEOUT = 0x04     # /heading2swing_topic 断流
FAULT_DISABLED = 0x08          # 使能开关未打开


def interpolate(x: float, xs: List[float], ys: List[float]) -> float:
    """分段线性插值, 区间外取端点值（与旧节点 interpolate 行为一致）。"""
    if not xs or not ys or len(xs) != len(ys):
        return 0.0
    if x <= xs[0]:
        return ys[0]
    if x >= xs[-1]:
        return ys[-1]
    i = 0
    while i < len(xs) - 1 and xs[i + 1] <= x:
        i += 1
    x0, x1 = xs[i], xs[i + 1]
    y0, y1 = ys[i], ys[i + 1]
    return y0 + (y1 - y0) * (x - x0) / (x1 - x0)


def shortest_angle_diff(target: float, current: float) -> float:
    """回转最短路径误差, 归一化到 [-180, 180)。"""
    return (target - current + 180.0) % 360.0 - 180.0


def clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


@dataclass
class JointConfig:
    """单关节控制配置。curve 输出为 0~2000 原始刻度, 1000 为中位。"""
    curve_input: List[float] = field(default_factory=list)
    curve_output: List[float] = field(default_factory=list)
    deadband: float = 0.3          # deg, |误差|小于该值输出 0
    rate_up: float = 1000.0        # deg/s, 参考角上行速率限制
    rate_down: float = 1000.0      # deg/s, 参考角下行速率限制
    ki: float = 0.0                # 积分增益, 0 = 关闭积分
    i_limit: float = 250.0         # 积分输出限幅（手柄刻度）
    i_reset_threshold: float = 15.0  # deg, 误差超过该值清零积分


# 默认曲线：取自旧节点实机验证过的插值表（见 config/simple_exec.yaml 注释）
DEFAULT_CONFIGS: Dict[str, JointConfig] = {
    'swing': JointConfig(
        curve_input=[-180, -90, -45, -30, -25, -5, -3, -1, 0, 1, 3, 5, 25, 30, 45, 90, 180],
        curve_output=[0, 0, 100, 250, 400, 550, 800, 1000, 1000, 1000, 1200, 1450, 1600, 1750, 1900, 2000, 2000],
        deadband=0.5, ki=6.0, i_limit=250.0, i_reset_threshold=15.0),
    'boom': JointConfig(
        # 注意: 0 误差处输出 1500(+500), 为旧节点 4 阶段的动臂重力保持偏置
        curve_input=[-20, -15, -5, -3, 0, 10, 15, 20],
        curve_output=[400, 500, 600, 800, 1500, 1900, 2000, 2000],
        deadband=0.3),
    'arm': JointConfig(
        curve_input=[-15, -10, -5, 0, 5, 10, 15],
        curve_output=[800, 800, 800, 1220, 1600, 1700, 1800],
        deadband=0.3),
    'bucket': JointConfig(
        curve_input=[-20, -15, -10, -5, -3, 0, 3, 5, 10, 15, 20],
        curve_output=[0, 0, 300, 500, 800, 1000, 1200, 1600, 1700, 2000, 2000],
        deadband=0.3),
}


class SimpleTrajExecNode:
    def __init__(self):
        self._mutex = threading.Lock()
        self._fault_lock = threading.Lock()

        # ---- 参数 ----
        self._loop_rate = float(rospy.get_param('~loop_rate', 50.0))
        self._traj_timeout = float(rospy.get_param('~traj_timeout', 0.5))
        self._feedback_timeout = float(rospy.get_param('~feedback_timeout', 0.5))
        self._require_enable = bool(rospy.get_param('~require_enable', True))
        self._output_limit = float(rospy.get_param('~output_limit', 1000.0))
        # 齿尖离地高度测量参数（与旧节点同名, 全局参数）
        self._base_height = float(rospy.get_param('/base_height', 2.7))
        self._gridmap_height_err = float(rospy.get_param('/gridmap_height_err', 0.0))
        self._terrain_window = float(rospy.get_param('~terrain_window', 0.2))
        self._configs = self._load_joint_configs()

        # ---- 输入状态 ----
        self._target: Dict[str, float] = {j: 0.0 for j in JOINTS}
        self._current: Dict[str, float] = {j: 0.0 for j in JOINTS}
        self._traj_stamp: Optional[rospy.Time] = None
        self._joint_stamp: Optional[rospy.Time] = None
        self._swing_stamp: Optional[rospy.Time] = None
        self._enabled = False

        # ---- 齿尖离地高度测量状态 ----
        self._tip_x = 0.0   # /RealBktPosXYZ 原始 x
        self._tip_y = 0.0
        self._tip_z = 0.0
        self._tip_received = False
        self._grid_map: Optional[GridMap] = None

        # ---- 控制器状态 ----
        self._ref_filtered: Dict[str, Optional[float]] = {j: None for j in JOINTS}
        self._integral: Dict[str, float] = {j: 0.0 for j in JOINTS}
        self._u: Dict[str, float] = {j: 0.0 for j in JOINTS}
        self._last_tick: Optional[rospy.Time] = None

        # ---- 功能安全 ----
        self._heartbeat = 0
        self._error_code = 0

        # ---- ROS 接口 ----
        self._pub_u = rospy.Publisher(
            '/fused_controller_joystick_topic', Quaternion, queue_size=10)
        rospy.Subscriber('/Sys_SCo_Traj', Pose, self._traj_cb, queue_size=1)
        rospy.Subscriber('/joints_angle', Quaternion, self._joints_cb, queue_size=1)
        rospy.Subscriber('/heading2swing_topic', Float32, self._swing_cb, queue_size=1)
        rospy.Subscriber('/Mpc_Switch', Bool, self._enable_cb, queue_size=1)

        # 齿尖离地高度测量（辅助输出, 不参与控制门控）
        self._pub_bucket_real = rospy.Publisher(
            '/bucket_real_position', PointStamped, queue_size=1)
        self._pub_terrain_delta = rospy.Publisher(
            '/bucket_terrain_delta_position', PointStamped, queue_size=1)
        rospy.Subscriber('/RealBktPosXYZ', Point, self._tip_cb, queue_size=1)
        rospy.Subscriber('/excavation_gridmap1', GridMap, self._grid_cb, queue_size=1)

        rospy.loginfo('simple_traj_exec started: loop=%.0fHz traj_timeout=%.2fs '
                      'feedback_timeout=%.2fs require_enable=%s',
                      self._loop_rate, self._traj_timeout,
                      self._feedback_timeout, self._require_enable)

    # ------------------------------------------------------------------ 参数
    def _load_joint_configs(self) -> Dict[str, JointConfig]:
        configs: Dict[str, JointConfig] = {}
        params = rospy.get_param('~joints', {})
        for joint in JOINTS:
            default = DEFAULT_CONFIGS[joint]
            p = params.get(joint, {})
            cfg = JointConfig(
                curve_input=list(p.get('curve_input', default.curve_input)),
                curve_output=list(p.get('curve_output', default.curve_output)),
                deadband=float(p.get('deadband', default.deadband)),
                rate_up=float(p.get('rate_up', default.rate_up)),
                rate_down=float(p.get('rate_down', default.rate_down)),
                ki=float(p.get('ki', default.ki)),
                i_limit=float(p.get('i_limit', default.i_limit)),
                i_reset_threshold=float(p.get('i_reset_threshold',
                                              default.i_reset_threshold)),
            )
            if len(cfg.curve_input) != len(cfg.curve_output) or len(cfg.curve_input) < 2:
                rospy.logwarn('joint %s curve invalid, fallback to default', joint)
                cfg = default
            configs[joint] = cfg
        return configs

    # ------------------------------------------------------------------ 回调
    def _traj_cb(self, msg: Pose):
        with self._mutex:
            self._target['swing'] = msg.orientation.x
            self._target['boom'] = msg.orientation.y
            self._target['arm'] = msg.orientation.z
            self._target['bucket'] = msg.orientation.w
            self._traj_stamp = rospy.Time.now()

    def _joints_cb(self, msg: Quaternion):
        with self._mutex:
            self._current['boom'] = msg.x
            self._current['arm'] = msg.y
            self._current['bucket'] = msg.z
            self._joint_stamp = rospy.Time.now()

    def _swing_cb(self, msg: Float32):
        with self._mutex:
            self._current['swing'] = msg.data
            self._swing_stamp = rospy.Time.now()

    def _enable_cb(self, msg: Bool):
        with self._mutex:
            self._enabled = bool(msg.data)

    def _tip_cb(self, msg: Point):
        """/RealBktPosXYZ: 齿尖位置, 转到本体系并发布 /bucket_real_position。
        转换与旧节点一致: base.x=-raw.y, base.y=raw.x, base.z=raw.z。"""
        with self._mutex:
            self._tip_x = msg.x
            self._tip_y = msg.y
            self._tip_z = msg.z
            self._tip_received = True
        out = PointStamped()
        out.header.frame_id = 'base'
        out.header.stamp = rospy.Time.now()
        out.point.x = -msg.y
        out.point.y = msg.x
        out.point.z = msg.z
        self._pub_bucket_real.publish(out)

    def _grid_cb(self, msg: GridMap):
        with self._mutex:
            self._grid_map = msg
        self._compute_terrain_delta()

    def _compute_terrain_delta(self):
        """齿尖 XY ±terrain_window 邻域地面均高 -> /bucket_terrain_delta_position。
        栅格索引沿用旧节点已修正的约定: 列优先(Fortran)序列化,
        dim[0]=x方向栅格数, dim[1]=y方向, 索引增大对应坐标减小。"""
        with self._mutex:
            grid = self._grid_map
            tip_received = self._tip_received
            tip_x, tip_y, tip_z = self._tip_x, self._tip_y, self._tip_z
        if grid is None or not tip_received:
            return
        if 'elevation' not in list(grid.layers):
            rospy.logwarn_throttle(5.0, 'grid map has no elevation layer')
            return
        # 齿尖本体系平面位置（与 /bucket_real_position 同源）
        position_x = -tip_y
        position_y = tip_x
        try:
            layer_index = list(grid.layers).index('elevation')
            elevation_data = grid.data[layer_index]
            rows = elevation_data.layout.dim[0].size
            cols = elevation_data.layout.dim[1].size
            resolution = grid.info.resolution
            origin_x = grid.info.pose.position.x
            origin_y = grid.info.pose.position.y
            elev = np.array(elevation_data.data, dtype=np.float32).reshape(
                (rows, cols), order='F')
            ci = int(round((origin_x - position_x) / resolution)) + (rows - 1) // 2
            cj = int(round((origin_y - position_y) / resolution)) + (cols - 1) // 2
            half_win = max(1, int(round(self._terrain_window / resolution)))
            i0, i1 = max(0, ci - half_win), min(rows, ci + half_win + 1)
            j0, j1 = max(0, cj - half_win), min(cols, cj + half_win + 1)
            window = elev[i0:i1, j0:j1]
            valid = window[np.isfinite(window)]
            count = int(valid.size)
            if count == 0:
                rospy.logwarn_throttle(5.0, 'no valid elevation near bucket tip')
                return
            gridmap_avg_z = float(valid.sum()) / count
        except Exception as exc:  # noqa: BLE001 栅格解析失败不影响控制主链路
            rospy.logwarn_throttle(5.0, 'terrain sampling failed: %s', exc)
            return

        out = PointStamped()
        out.header.frame_id = 'base'
        out.header.stamp = rospy.Time.now()
        out.point.x = tip_z
        out.point.y = tip_z + self._base_height
        out.point.z = tip_z - gridmap_avg_z + self._gridmap_height_err
        self._pub_terrain_delta.publish(out)

    # ------------------------------------------------------------------ 主循环
    def spin(self):
        rate = rospy.Rate(self._loop_rate)
        while not rospy.is_shutdown():
            self._tick()
            rate.sleep()

    def _tick(self):
        now = rospy.Time.now()
        with self._mutex:
            target = dict(self._target)
            current = dict(self._current)
            traj_age = None if self._traj_stamp is None else (now - self._traj_stamp).to_sec()
            joint_age = None if self._joint_stamp is None else (now - self._joint_stamp).to_sec()
            swing_age = None if self._swing_stamp is None else (now - self._swing_stamp).to_sec()
            enabled = self._enabled or not self._require_enable

        dt = 1.0 / self._loop_rate
        if self._last_tick is not None:
            dt_meas = (now - self._last_tick).to_sec()
            if 0.0 < dt_meas < 1.0:
                dt = dt_meas
        self._last_tick = now

        # ---- 安全门控: 任一输入不新鲜或未使能 => 四轴清零 ----
        faults = 0
        if traj_age is None or traj_age > self._traj_timeout:
            faults |= FAULT_TRAJ_TIMEOUT
        if joint_age is None or joint_age > self._feedback_timeout:
            faults |= FAULT_JOINT_TIMEOUT
        if swing_age is None or swing_age > self._feedback_timeout:
            faults |= FAULT_SWING_TIMEOUT
        if not enabled:
            faults |= FAULT_DISABLED

        if faults:
            self._set_faults(faults)
            self._reset_controller()
            self._publish_zero()
            return

        self._set_faults(0)

        # ---- 逐关节: 速率限制 -> 误差 -> 插值 + 积分 -> 死区 -> 限幅 ----
        for joint in JOINTS:
            cfg = self._configs[joint]
            ref = self._rate_limit(joint, target[joint], current[joint], cfg, dt)
            if joint == 'swing':
                err = shortest_angle_diff(ref, current[joint])
            else:
                err = ref - current[joint]

            if abs(err) < cfg.deadband:
                self._u[joint] = 0.0
                continue  # 死区内冻结积分, 输出 0

            u = interpolate(err, cfg.curve_input, cfg.curve_output) - 1000.0
            u += self._update_integral(joint, err, cfg)
            self._u[joint] = clamp(u, -self._output_limit, self._output_limit)

        msg = Quaternion()
        msg.x = self._u['swing']
        msg.y = self._u['boom']
        msg.z = self._u['arm']
        msg.w = self._u['bucket']
        self._pub_u.publish(msg)

    def _rate_limit(self, joint: str, target: float, current: float,
                    cfg: JointConfig, dt: float) -> float:
        """参考角速率限制。首帧直接落到目标; 回转沿最短路径逼近。"""
        prev = self._ref_filtered[joint]
        if prev is None:
            self._ref_filtered[joint] = target
            return target
        if joint == 'swing':
            delta = shortest_angle_diff(target, prev)
        else:
            delta = target - prev
        delta = clamp(delta, -cfg.rate_down * dt, cfg.rate_up * dt)
        ref = prev + delta
        self._ref_filtered[joint] = ref
        return ref

    def _update_integral(self, joint: str, err: float, cfg: JointConfig) -> float:
        """抗饱和积分: 误差超阈值清零, 输出限幅。ki=0 时关闭。"""
        if cfg.ki == 0.0:
            return 0.0
        if abs(err) > cfg.i_reset_threshold:
            self._integral[joint] = 0.0
        else:
            self._integral[joint] += err
        return clamp(cfg.ki * self._integral[joint], -cfg.i_limit, cfg.i_limit)

    def _reset_controller(self):
        for joint in JOINTS:
            self._integral[joint] = 0.0
            self._ref_filtered[joint] = None
            self._u[joint] = 0.0

    def _publish_zero(self):
        self._pub_u.publish(Quaternion())  # x=y=z=w=0

    # ------------------------------------------------------------------ 功能安全
    def _set_faults(self, faults: int):
        with self._fault_lock:
            if faults != self._error_code:
                rospy.logwarn_throttle(
                    1.0, 'simple_traj_exec fault mask: 0x%04X -> 0x%04X',
                    self._error_code, faults)
            self._error_code = faults

    def publish_10hz_task(self):
        """10Hz 功能安全字发布（后台线程）, 格式与旧节点一致:
        高16位心跳(0-255循环) | 低16位故障掩码。"""
        pub = rospy.Publisher('/action_controlSafety_topic', UInt32, queue_size=10)
        rate = rospy.Rate(10)
        msg = UInt32()
        while not rospy.is_shutdown():
            try:
                with self._fault_lock:
                    hb = self._heartbeat
                    self._heartbeat = (self._heartbeat + 1) % 256
                    msg.data = ((hb & 0xFF) << 16) | (self._error_code & 0xFFFF)
                pub.publish(msg)
                rate.sleep()
            except rospy.ROSInterruptException:
                break