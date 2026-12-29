#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""批II 实机 bag 几何回放对照 (只读 bag, 不改节点源码).

用法: source /opt/ros/noetic/setup.bash && python3 replay_swing_bag_batchII.py [bag路径 ...]

与批I 回放的差别(上游协议变更导致判据必须重建):
  1) 上游已限定 ref∈[0,360), "目标越界"不再是长边意图证据 → 改用上游回转方向 flag;
  2) 入口归一化由单步±360 改为 %360 → **ref 改值帧**(实测 106/522)属预期差异, 不再要求逐位全等;
  3) 长边由"本次转动起始 |e|>20° 且方向与最短相反"触发, 进入 20° 一次性锁存切最短.

方法(开环几何回放): OLD(pre_batchI 备份, 恒最短路径) 与 NEW(live) 由同一真实序列驱动,
  但**各端用自己版本的入口归一化**(OLD 单步±360 / NEW %360), 以真实反映行为差.
  cur=/heading2swing_topic, vel=/Swing_topic.y, ref=/Sys_SCo_Traj.orientation.x,
  flag=/swing_clockwise_flag, phase=/Sys_SeqAction, boom/arm=/joints_angle.x/.y, truck=/truck_swive_angle.
  阶段切换按节点 run() 语义重置计数器并写 record_4_*/record_2_* = 上一阶段末帧 ref/cur.
  逐帧 random.seed(i) 后两端各调一次(P2 抖动同 draws, 消除伪差异).

判据:
  A) 归一化未改值 且 非长边帧: u 逐帧全等(零回归)
  B) 长边帧: 允许差异, 但 sign(u_new)==sign(arc) 且 |u_new|<=U_BOUND
  C) 归一化改值(非长边)帧: 允许差异, 但 |u_new|<=U_BOUND 且 |e|>20° 时 sign(u_new)==sign(e)
     (|e|<=20° 不判符号: O2 电气刹车项 -24*vel_signed*w 与积分可合法反号, 属制动而非方向错误)
  D) amendment 差异仅允许旧版漏赋值缝隙点
  E) 独立 oracle(方向意图+一次性锁存) 与 live 状态逐帧一致(P2 比 e/lock/arc, P4 比 lock/arc)
  F) 参考项(非判据): 与实机 u 同号率
U_BOUND=2100 为**结构上界**(回转表max 1000 + 臂差表max 1000 + P4 偏置 100);
  节点限幅缺陷L 本批不动, 故不能用 1000 作判据(OLD 自身 max|u| 已达 1100).
输出长边触发帧明细(逐帧独立判定预估 2/13 帧; 真实运行含锁存+10°跳变阈, 实测更少).
"""
import random
import sys
from collections import defaultdict

import rosbag

import probe_swing_infinite_rotation as P

OLD = '/home/zhuay/yx_planning_ws/src/action_fused_pyws/backup/action_fused_node_pre_batchI_20261124.py'
NEW = P.NODE_SRC
P2 = 'SWingfeedforwardpdcontroller'
P4 = 'dzh_add_4_swing_state_contorll_function'
LOCK_DEG = 20.0
RETARGET_DEG = 10.0
ARC_TOL = 3.0
U_BOUND = 2100.0      # 结构上界: 回转表1000 + 臂差表1000 + P4偏置100(限幅缺陷L 本批不动)
SIGN_DEG = 20.0       # 符号判据仅对 |e|>20° 生效(近目标刹车/积分可合法反号)
BAGS = sys.argv[1:] or [
    '/home/zhuay/yx_planning_ws/src/action_fused_pyws/swing_1209_1622.bag',
    '/home/zhuay/yx_planning_ws/src/action_fused_pyws/swing_fix_1209_1707.bag']


def short(d):
    return (d + 180.0) % 360.0 - 180.0


def at(series, ts):
    if not series or ts < series[0][0]:
        return None
    lo, hi = 0, len(series) - 1
    while lo < hi:
        m = (lo + hi + 1) // 2
        if series[m][0] <= ts:
            lo = m
        else:
            hi = m - 1
    return series[lo][1]


def norm_ref_old(x):
    """OLD(pre_batchI) 入口单步归一化, 逐字保真."""
    if x > 540:
        return x - 360
    if x < -180:
        return x + 360
    return x


def norm_ref_new(x):
    """NEW(批II T1) 入口 %360 全归一化."""
    return x % 360.0


def build(path):
    funcs, ns, nodes = P.extract_controller_funcs(path)
    uf, _, un = P.extract_funcs(P.UTIL_SRC, ['angle_diff2normal_area'])
    funcs.update(uf)
    nodes.update(un)
    ns['angle_diff2normal_area'] = uf['angle_diff2normal_area']
    for fn in funcs.values():
        fn.__globals__.update(ns)
    return funcs, P.collect_self_attrs(nodes)


def load(bag):
    S = defaultdict(list)
    with rosbag.Bag(bag) as b:
        for topic, msg, t in b.read_messages():
            ts = t.to_sec()
            if topic == '/heading2swing_topic':
                S['cur'].append((ts, msg.data))
            elif topic == '/Swing_topic':
                S['vel'].append((ts, msg.y))
            elif topic == '/Sys_SCo_Traj':
                S['ref'].append((ts, msg.orientation.x))
            elif topic == '/swing_clockwise_flag':
                S['flag'].append((ts, msg.data))
            elif topic == '/Sys_SeqAction':
                S['ph'].append((ts, msg.data))
            elif topic == '/joints_angle':
                S['boom'].append((ts, msg.x))
                S['arm'].append((ts, msg.y))
            elif topic == '/truck_swive_angle':
                S['truck'].append((ts, msg.data))
            elif topic == '/fused_controller_joystick_topic':
                S['u'].append((ts, msg.x))
    return S


class DirOracle:
    """独立 oracle: [批V] 趋近段实时跟随 flag(仅 flag 改变才重判) + 进20°一次性锁最短,
    自持锁存/弧长/终点锁/prev_flag 状态(不复用 live 实现)."""

    def __init__(self):
        self.lock = False
        self.arc = 0.0
        self.prev = 0.0
        self.term = False
        self.prev_flag = None

    def step(self, ref, cur, flag, ref_raw, counter_before, allow_long):
        es = short((ref % 360.0) - (cur % 360.0))
        restart = (counter_before < 1
                   or abs(short(ref_raw - self.prev)) > RETARGET_DEG)
        self.prev = ref_raw
        flag_changed = (bool(flag) != self.prev_flag)
        self.prev_flag = bool(flag)
        if not allow_long:
            self.lock, self.arc, self.term = False, es, False
            return es
        er = short((ref_raw % 360.0) - (cur % 360.0))   # 阈值判定用无抖动误差(与 live 同源)
        if restart:
            self.term = False
            want_long = abs(er) > LOCK_DEG and ((er < 0) != bool(flag))
            self.arc = (er - 360.0 if er > 0.0 else er + 360.0) if want_long else er
            self.lock = want_long
        if abs(er) <= LOCK_DEG:
            self.term = True
        if self.term:
            self.lock = False
            return es
        # 趋近段: 仅 flag 改变才重判(恒 flag 保持 arc/lock, 与批II 逐位一致)
        if flag_changed:
            want_long = (er < 0) != bool(flag)
            if want_long != self.lock:
                self.arc = (er - 360.0 if er > 0.0 else er + 360.0) if want_long else er
                self.lock = want_long
        if self.lock:
            el = es
            if self.arc < 0.0 < es:
                el = es - 360.0
            elif self.arc > 0.0 > es:
                el = es + 360.0
            if not restart and abs(el) > abs(self.arc) + ARC_TOL:
                self.lock = False
                return es
            return el
        return es


def gap_point(s, ph, cur):
    """旧版漏赋值缝隙(独立 oracle): 命中时 OLD 保持残值而 NEW 恒赋值, 属预期修复差异."""
    k = 'record_4' if ph == 2.0 else 'record_2'
    x = getattr(s, k + '_wxref_swing_angle')
    re = x - 360 if x > 360 else (x + 360 if x < 0 else x)
    rec = getattr(s, k + '_current_angle_swing_end')
    fl = bool(s.swing_clockwise_switch)
    if fl and re > 225 and 0 < rec < 180 and cur in (0.0, 180.0):
        return True
    if (not fl) and re < 135 and 180 < rec < 360 and cur in (180.0, 360.0):
        return True
    return False


def replay(bag):
    S = load(bag)
    if not S['cur']:
        print('  无 cur 样本, 跳过')
        return True
    fo, ao = build(OLD)
    fn, an = build(NEW)
    so = P.make_stub(fo, ao)
    sn = P.make_stub(fn, an)
    orc2, orc4 = DirOracle(), DirOracle()   # P2/P4 各自持锁存(与 live 两套状态同源)
    t0 = S['cur'][0][0]
    rows = []
    for ts, cur in S['cur']:
        ph = at(S['ph'], ts)
        ref_raw = at(S['ref'], ts)
        if ph is None or ref_raw is None:
            continue
        rows.append((ts, ph, ref_raw, cur, at(S['vel'], ts) or 0.0,
                     at(S['flag'], ts), at(S['boom'], ts), at(S['arm'], ts),
                     at(S['truck'], ts), at(S['u'], ts)))
    stat = defaultdict(int)
    bad, intent_bad, oracle_bad, detail = [], [], [], []
    prev_ph, last_ref, last_cur = None, None, None
    max_u_o = max_u_n = 0.0
    sign_same = sign_tot = 0
    for i, (ts, ph, ref_raw, cur, vel, flag, boom, arm, truck, u_real) in enumerate(rows):
        if ph not in (2.0, 4.0, 5.0):
            prev_ph = ph
            last_ref, last_cur = norm_ref_new(ref_raw), cur
            continue
        ref_o, ref_n = norm_ref_old(ref_raw), norm_ref_new(ref_raw)
        changed = ref_o != ref_n
        for s, ref in ((so, ref_o), (sn, ref_n)):
            if ph != prev_ph:
                s.calculate_swing_speed_fast_slow_ = 0
                s.calculate_swing_speed_fast_slow_4 = 0
                if last_ref is not None:
                    s.record_4_wxref_swing_angle = last_ref
                    s.record_2_wxref_swing_angle = last_ref
                    s.record_4_current_angle_swing_end = last_cur
                    s.record_2_current_angle_swing_end = last_cur
            s.seqactionmode = ph
            s.swing_clockwise_switch = bool(flag)
            s.wxref_swing_angle = ref
            s.current_angle_swing_ = cur
            s.current_velovity_swing_ = vel
            s.current_angle_boom_ = 30.0 if boom is None else boom
            s.current_angle_arm_ = 0.0 if arm is None else arm
            s.truck_swive_data_angle = ref % 360.0 if truck is None else truck
        # 计数器快照必须在阶段重置**之后**、控制器调用**之前**取(与 live restart 判据同源)
        cnt_before = (sn.calculate_swing_speed_fast_slow_ if ph == 2.0
                      else sn.calculate_swing_speed_fast_slow_4)
        random.seed(i)
        (fo[P2] if ph == 2.0 else fo[P4])(so)
        random.seed(i)
        (fn[P2] if ph == 2.0 else fn[P4])(sn)
        uo, un = so.u_swing_fused_, sn.u_swing_fused_
        # 独立 oracle(用 live 本帧实际 ref: P2 含抖动)
        ref_used = sn.ref_swing_angle if ph == 2.0 else ref_n
        orc = orc2 if ph == 2.0 else orc4
        e_orc = orc.step(ref_used, cur, bool(flag), ref_n, cnt_before, ph != 5.0)
        lock_n = bool(sn.swing_long_lock_ if ph == 2.0 else sn.swing_long_lock_4)
        arc_n = sn.swing_arc_ if ph == 2.0 else sn.swing_arc_4
        if lock_n != orc.lock or abs(arc_n - orc.arc) > 1e-9:
            oracle_bad.append(('state', round(ts - t0, 2), ph, lock_n, orc.lock, arc_n, orc.arc))
        if ph == 2.0 and abs(sn.dif_swing_angleadd - e_orc) > 1e-9:
            oracle_bad.append(('e', round(ts - t0, 2), ph, sn.dif_swing_angleadd, e_orc))
        # [批III 债·待重定] B2 后 live amendment 已退场, sn 无该属性 → 本判据 D 暂不可跑;
        #   重定(legacy guard + stub 补属性)属批III 债清理, 超出批V 范围, 已请示暂缓.
        if getattr(so, 'amendment_current_angle_swing', 0.0) != getattr(sn, 'amendment_current_angle_swing', 0.0):
            if gap_point(so, ph, cur):
                stat['diff_amd_gap'] += 1
            else:
                stat['diff_amd_other'] += 1
                bad.append(('amd', round(ts - t0, 2), ph, ref_n, cur,
                            getattr(so, 'amendment_current_angle_swing', 0.0),
                            getattr(sn, 'amendment_current_angle_swing', 0.0)))
        max_u_o = max(max_u_o, abs(uo))
        max_u_n = max(max_u_n, abs(un))
        stat['frames'] += 1
        stat['norm_changed'] += changed
        stat['long'] += lock_n
        if lock_n:
            stat['long_ph%s' % int(ph)] += 1
            detail.append((round(ts - t0, 2), int(ph), round(ref_n, 3), round(cur, 3),
                           bool(flag), round(orc.arc, 2), round(e_orc, 2),
                           round(uo, 1), round(un, 1)))
        if uo != un:
            if lock_n:
                stat['diff_long'] += 1
                if (un > 0) != (orc.arc > 0) and abs(orc.arc) > 1.0:
                    intent_bad.append(('sign', round(ts - t0, 2), ph, orc.arc, un))
                if abs(un) > U_BOUND:
                    intent_bad.append(('unbounded', round(ts - t0, 2), ph, un))
            elif changed:
                stat['diff_norm'] += 1
                if abs(un) > U_BOUND:
                    intent_bad.append(('unbounded_norm', round(ts - t0, 2), ph, un))
                if abs(e_orc) > SIGN_DEG and (un > 0) != (e_orc > 0):
                    intent_bad.append(('sign_norm', round(ts - t0, 2), ph, e_orc, un))
            else:
                stat['diff_regress'] += 1
                bad.append(('regress', round(ts - t0, 2), ph, ref_n, cur, uo, un))
        if u_real is not None:
            sign_tot += 1
            sign_same += ((un > 0) == (u_real > 0))
        prev_ph = ph
        last_ref, last_cur = ref_n, cur
    ok = (stat['diff_regress'] == 0 and stat['diff_amd_other'] == 0
          and not intent_bad and not oracle_bad)
    print('  帧=%d 归一化改值帧=%d 长边触发帧=%d (phase2=%d phase4=%d phase5=%d)'
          % (stat['frames'], stat['norm_changed'], stat['long'],
             stat['long_ph2'], stat['long_ph4'], stat['long_ph5']))
    print('  u差异: 零回归域(必须0)=%d 归一化改值帧=%d 长边帧=%d'
          % (stat['diff_regress'], stat['diff_norm'], stat['diff_long']))
    print('  amendment差异: 缝隙点(预期修复)=%d 非缝隙(必须0)=%d'
          % (stat['diff_amd_gap'], stat['diff_amd_other']))
    print('  oracle一致性违例=%d | 方向/有界性违例=%d' % (len(oracle_bad), len(intent_bad)))
    print('  max|u| OLD=%.1f NEW=%.1f | 与实机u同号率=%d/%d(参考项)'
          % (max_u_o, max_u_n, sign_same, sign_tot))
    if detail:
        print('  长边触发帧明细(t, phase, ref, cur, flag, arc, e, u_old, u_new):')
        for d in detail:
            print('    %s' % (d,))
    if bad:
        print('  非法差异例(前5): %s' % bad[:5])
    if intent_bad:
        print('  方向/有界性违例(前5): %s' % intent_bad[:5])
    if oracle_bad:
        print('  oracle违例(前5): %s' % oracle_bad[:5])
    print('  判定: %s' % ('PASS' if ok else 'FAIL'))
    return ok


def main():
    allok = True
    for bag in BAGS:
        print('== %s' % bag.split('/')[-1])
        allok = replay(bag) and allok
    print('=' * 90)
    print('批II bag 几何回放对照: %s' % ('全部 PASS' if allok else '存在 FAIL'))
    return 0 if allok else 1


if __name__ == '__main__':
    sys.exit(main())