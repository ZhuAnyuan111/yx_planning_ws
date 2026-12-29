#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[历史资产 / 已移出验收门禁] 批I 实机 bag 几何回放对照 (只读 bag, 不改节点源码).

失效原因(代码事实): 本脚本的 five_keys oracle 与判据 A/B/C 均以"ref 越界"为长边证据;
  批II 改用上游回转方向 flag + 20° 一次性锁存, 且入口已统一 %360 归一化
  → 越界帧不再存在, 判据 A/B 的划分失效, oracle 与 live 语义不再对应.
  本文件保留作批I 的历史证据, **不删除、不参与当前门禁**.
  如需运行: PROBE_NODE_SRC=<S1 中间态副本> python3 replay_swing_bag_batchI.py
当前回放请改用: replay_swing_bag_batchII.py (DirOracle 双实例 P2/P4, U_BOUND=2100 结构上界).

以下为批I 当时的原始说明(未改动, 仅存档):
批I 实机 bag 几何回放对照 (只读 bag, 不改节点源码).

用法: source /opt/ros/noetic/setup.bash && python3 replay_swing_bag_batchI.py [bag路径 ...]

方法(开环几何回放):
  OLD(pre_batchI 备份) 与 NEW(live) 两端控制器由**同一真实序列**驱动:
  cur=/heading2swing_topic, vel=/Swing_topic.y, ref=/Sys_SCo_Traj.orientation.x(经节点同款单步归一化),
  flag=/swing_clockwise_flag, phase=/Sys_SeqAction, boom/arm=/joints_angle.x/.y, truck=/truck_swive_angle.
  两端各自维护内部状态(amendment 残值/快慢计数器/积分/入口快照), 逐帧比较 u_swing_fused_.
  阶段切换时按节点语义重置计数器并写入 record_4_*/record_2_*(上一阶段末帧 ref/cur).

代码事实(核实): wxref_swing_angle_stage2 虽由 /2stage_traj_topic 计算但从未被采用,
  各阶段控制器实际均用 /Sys_SCo_Traj → 回放对 phase2 亦用 ref4(本 bag 中 /2stage_traj_topic 恒 0).

判据:
  A) ref∈[0,360) 帧: u 逐帧全等 (卷绕目标域不得改判)
  B) ref 越界但五键不齐帧: u 逐帧全等
  C) ref 越界且五键齐备帧: 允许差异, 但 sign(u_new) 必须与上游单调意图 sign(ref-cur) 一致,
     且 |u_new| <= 1000 (有界, 不得满驱动发散)
  D) 参考项(非判据): 与实机 u 的同号率 —— 开环回放缺内部状态保真, 仅作量级参考

oracle 与 live 签名对齐(加固后): 键1 用 ref_raw=未加抖动 wxref(R1), phase5 禁长边 allow_long=False(R3);
  而 d/e_short 用 live 本帧实际 ref —— P2 为 wxref+randomnumber() 抖动后的 ref_swing_angle.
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


def norm_ref(x):
    """节点 oriDeviceTrajCallback 同款单步归一化(>540 / <-180), 逐字保真."""
    if x > 540:
        return x - 360
    if x < -180:
        return x + 360
    return x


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


def five_keys(ref, cur, flag, entry, ref_raw, allow_long=True):
    """S1 长边五键(与 live swing_error_with_intent 同判据, 独立实现作 oracle).
    第1键用 ref_raw(未加抖动): 防 P2 抖动把卷绕 wxref 推出[0,360)伪造意图(R1).
    allow_long=False: phase5 每帧重置计数器→entry=当前角→键5 恒真退化, 故禁长边(R3).
    第5键: 剩余弧长 |d| <= 意图总弧长 |ref-entry%360| 且同向 —— 越过目标后的超调必须短边回收."""
    es = short((ref % 360.0) - (cur % 360.0))
    if not allow_long or 0.0 <= ref_raw < 360.0:
        return False, es
    d = ref - cur
    while d > 360.0:
        d -= 360.0
    while d < -360.0:
        d += 360.0
    hit = abs(d) > 180.0 and abs(es) > 20.0 and ((d < 0) == bool(flag))
    if hit:
        total = ref - (entry % 360.0)
        while total > 360.0:
            total -= 360.0
        while total < -360.0:
            total += 360.0
        hit = abs(d) <= abs(total) + 1e-9 and ((d < 0) == (total < 0))
    return hit, (d if hit else es)


def entry_of(s, ph):
    """取 live 本帧实际使用的 entry(阶段入口角别名), 调用**后**读:
    live 判据为 counter_before<1 ? amendment : 快照; 调用后 counter_after=counter_before+1,
    故 counter_after<2 等价; 且此时快照若刚写入则其值==amendment==本帧 entry, 否则快照未变.
    phase5 调用后计数器被置0 → 取 amendment, 与 live(counter_before=0) 一致."""
    if ph == 2.0:
        cnt, snap = s.calculate_swing_speed_fast_slow_, s.record_current_angle_swing_
    else:
        cnt, snap = s.calculate_swing_speed_fast_slow_4, s.record_current_angle_swing_4
    return s.amendment_current_angle_swing if cnt < 2 else snap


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
    t0 = S['cur'][0][0]
    rows = []
    for ts, cur in S['cur']:
        ph = at(S['ph'], ts)
        ref_raw = at(S['ref'], ts)
        if ph is None or ref_raw is None:
            continue
        rows.append((ts, ph, norm_ref(ref_raw), cur, at(S['vel'], ts) or 0.0,
                     at(S['flag'], ts), at(S['boom'], ts), at(S['arm'], ts),
                     at(S['truck'], ts), at(S['u'], ts)))
    stat = defaultdict(int)
    bad = []
    intent_bad = []
    prev_ph = None
    last_ref = None
    last_cur = None
    max_u_o = max_u_n = 0.0
    sign_same = sign_tot = 0
    for i, (ts, ph, ref, cur, vel, flag, boom, arm, truck, u_real) in enumerate(rows):
        if ph not in (2.0, 4.0, 5.0):
            prev_ph = ph
            last_ref, last_cur = ref, cur
            continue
        for s in (so, sn):
            if ph != prev_ph:
                # 阶段入口: 计数器归零 + record_* = 上一阶段末帧 ref/cur (节点 run() 语义)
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
        # 逐帧同种子: P2 的 randomnumber() 抖动为外生量, 两端必须同 draws,
        # 否则交替调用共享全局 RNG 会造成伪差异(已实测: 未同种子时 66 帧伪分歧)
        random.seed(i)
        (fo[P2] if ph == 2.0 else fo[P4])(so)
        random.seed(i)
        (fn[P2] if ph == 2.0 else fn[P4])(sn)
        uo, un = so.u_swing_fused_, sn.u_swing_fused_
        if so.amendment_current_angle_swing != sn.amendment_current_angle_swing:
            if gap_point(so, ph, cur):
                stat['diff_amd_gap'] += 1
            else:
                stat['diff_amd_other'] += 1
                bad.append(('amd', round(ts - t0, 2), ph, ref, cur,
                            so.amendment_current_angle_swing, sn.amendment_current_angle_swing))
        max_u_o = max(max_u_o, abs(uo))
        max_u_n = max(max_u_n, abs(un))
        # P2 的 live ref 含抖动(ref_swing_angle), P4 直接用 wxref → d/e_short 必须用 live 实际 ref
        ref_used = sn.ref_swing_angle if ph == 2.0 else ref
        hit, e_intent = five_keys(ref_used, cur, bool(flag), entry_of(sn, ph),
                                  ref, ph != 5.0)
        out = not (0.0 <= ref < 360.0)
        stat['frames'] += 1
        stat['out'] += out
        stat['hit'] += hit
        if uo != un:
            if not out:
                stat['diff_wrapped'] += 1
                bad.append(('wrapped', round(ts - t0, 2), ph, ref, cur, uo, un))
            elif not hit:
                stat['diff_out_nohit'] += 1
                bad.append(('out_nohit', round(ts - t0, 2), ph, ref, cur, uo, un))
            else:
                stat['diff_hit'] += 1
                if (un > 0) != (e_intent > 0) and abs(e_intent) > 1.0:
                    intent_bad.append((round(ts - t0, 2), ph, ref, cur, e_intent, un))
                if abs(un) > 1000.0:
                    intent_bad.append(('unbounded', round(ts - t0, 2), ph, ref, cur, un))
        if u_real is not None:
            sign_tot += 1
            sign_same += ((un > 0) == (u_real > 0))
        prev_ph = ph
        last_ref, last_cur = ref, cur
    ok = (stat['diff_wrapped'] == 0 and stat['diff_out_nohit'] == 0
          and stat['diff_amd_other'] == 0 and not intent_bad)
    print('  帧=%d 越界ref帧=%d 五键命中=%d | u差异: 卷绕域=%d 越界未命中=%d 命中=%d'
          % (stat['frames'], stat['out'], stat['hit'], stat['diff_wrapped'],
             stat['diff_out_nohit'], stat['diff_hit']))
    print('  amendment差异: 缝隙点(预期修复)=%d 非缝隙(必须0)=%d'
          % (stat['diff_amd_gap'], stat['diff_amd_other']))
    print('  max|u| OLD=%.1f NEW=%.1f | 与实机u同号率=%d/%d(参考项)'
          % (max_u_o, max_u_n, sign_same, sign_tot))
    if bad:
        print('  非法差异例(前5): %s' % bad[:5])
    if intent_bad:
        print('  意图/有界性违例(前5): %s' % intent_bad[:5])
    print('  判定: %s' % ('PASS' if ok else 'FAIL'))
    return ok


def main():
    allok = True
    for bag in BAGS:
        print('== %s' % bag.split('/')[-1])
        allok = replay(bag) and allok
    print('=' * 90)
    print('bag 几何回放对照: %s' % ('全部 PASS' if allok else '存在 FAIL'))
    return 0 if allok else 1


if __name__ == '__main__':
    sys.exit(main())