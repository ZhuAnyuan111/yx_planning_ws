#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""swing_slow.bag 只读分析: 定位 phase2/phase4 回转慢的原因。

不发布任何指令、不修改节点。直接用 bag 中的实机输出 /fused_controller_joystick_topic.x,
按代码查表与 O1/O2/O3 公式做逐项分解, 并与实测角速度交叉校验。

用法: python3 analyze_swing_slow.py <bag> [csv_out]
"""
import sys
import math
import bisect
from collections import defaultdict

import rosbag

# ---- 查表(逐字取自 action_fused_node.py) ----
P2_IN = [0, 1, 3, 5, 25, 30, 45, 90, 180, 360]
P2_FAST = [0, 0, 150, 400, 600, 800, 850, 1000, 1000, 1000]
P2_SLOW = [0, 0, 100, 400, 500, 500, 600, 600, 600, 600]
P4_FAST = [0, 0, 200, 450, 600, 750, 900, 1000, 1000, 1000]
P4_SLOW_IN = [0, 1, 3, 5, 15, 30, 35, 45, 90, 180, 360]
P4_SLOW = [0, 0, 100, 300, 400, 400, 500, 550, 600, 700, 700]

MID_FRAC = 0.65


def itp(x, xs, ys):
    if len(xs) == 0 or len(ys) == 0 or len(xs) != len(ys):
        return 0.0
    if x <= xs[0]:
        return ys[0]
    if x >= xs[-1]:
        return ys[-1]
    i = 0
    while i < len(xs) - 1 and xs[i + 1] <= x:
        i += 1
    return ys[i] + (ys[i + 1] - ys[i]) * (x - xs[i]) / (xs[i + 1] - xs[i])


def wrap180(d):
    return (d + 180.0) % 360.0 - 180.0


def norm360(a):
    return a % 360.0


class Series:
    """时间序列 + 零阶保持取值"""

    def __init__(self):
        self.t = []
        self.v = []

    def add(self, t, v):
        self.t.append(t)
        self.v.append(v)

    def at(self, t):
        i = bisect.bisect_right(self.t, t) - 1
        return self.v[i] if i >= 0 else None

    def __len__(self):
        return len(self.t)


def pct(vals, q):
    if not vals:
        return float('nan')
    s = sorted(vals)
    k = min(len(s) - 1, max(0, int(round(q * (len(s) - 1)))))
    return s[k]


def stat(name, vals, unit=''):
    if not vals:
        print('  %-22s (无数据)' % name)
        return
    print('  %-22s n=%-5d min=%8.2f p25=%8.2f 中位=%8.2f p75=%8.2f max=%8.2f %s'
          % (name, len(vals), min(vals), pct(vals, .25), pct(vals, .5),
             pct(vals, .75), max(vals), unit))


def main():
    bag_path = sys.argv[1]
    csv_out = sys.argv[2] if len(sys.argv) > 2 else '/tmp/swing_slow_frames.csv'

    S = {k: Series() for k in (
        'phase', 'ref', 'cur', 'vel', 'flag', 'u', 'ub', 'ua', 'uk',
        'amend', 'snap4', 'tgt4', 'int4', 'swive', 'boom', 'arm', 'bucket',
        'mpc', 'mpc2', 'safety')}

    t0 = None
    with rosbag.Bag(bag_path) as bag:
        for topic, msg, t in bag.read_messages():
            ts = t.to_sec()
            if t0 is None:
                t0 = ts
            tt = ts - t0
            if topic == '/Sys_SeqAction':
                S['phase'].add(tt, msg.data)
            elif topic == '/Sys_SCo_Traj':
                S['ref'].add(tt, msg.orientation.x)
            elif topic == '/heading2swing_topic':
                S['cur'].add(tt, msg.data)
            elif topic == '/Swing_topic':
                S['vel'].add(tt, msg.y)
            elif topic == '/swing_clockwise_flag':
                S['flag'].add(tt, bool(msg.data))
            elif topic == '/fused_controller_joystick_topic':
                S['u'].add(tt, msg.x)
                S['ub'].add(tt, msg.y)
                S['ua'].add(tt, msg.z)
                S['uk'].add(tt, msg.w)
            elif topic == '/test_fused_controller_joystick_topic':
                S['amend'].add(tt, msg.x)
                S['snap4'].add(tt, msg.y)
                S['tgt4'].add(tt, msg.z)
                S['int4'].add(tt, msg.w)
            elif topic == '/truck_swive_angle':
                S['swive'].add(tt, msg.data)
            elif topic == '/joints_angle':
                S['boom'].add(tt, msg.x)
                S['arm'].add(tt, msg.y)
                S['bucket'].add(tt, msg.z)
            elif topic == '/Mpc_Switch':
                S['mpc'].add(tt, bool(msg.data))
            elif topic == '/Mpc_Switch2':
                S['mpc2'].add(tt, bool(msg.data))
            elif topic == '/action_controlSafety_topic':
                S['safety'].add(tt, msg.data)

    print('=' * 78)
    print('bag: %s' % bag_path)
    for k in ('phase', 'ref', 'cur', 'vel', 'u', 'amend', 'swive', 'flag'):
        print('  %-8s 帧数=%d' % (k, len(S[k])))
    if len(S['u']) == 0:
        print('无输出帧, 退出')
        return

    # ---- 真实角速度: cur 差分(跨零解缠) ----
    real_w = []
    for i in range(1, len(S['cur'])):
        dt = S['cur'].t[i] - S['cur'].t[i - 1]
        if dt > 1e-6:
            real_w.append((S['cur'].t[i], wrap180(S['cur'].v[i] - S['cur'].v[i - 1]) / dt))
    rw_t = [a for a, _ in real_w]
    rw_v = [b for _, b in real_w]

    def real_w_at(t):
        i = bisect.bisect_right(rw_t, t) - 1
        return rw_v[i] if i >= 0 else None

    # ---- 参考推进速率 ----
    ref_rate = []
    for i in range(1, len(S['ref'])):
        dt = S['ref'].t[i] - S['ref'].t[i - 1]
        if dt > 1e-6:
            ref_rate.append((S['ref'].t[i], wrap180(S['ref'].v[i] - S['ref'].v[i - 1]) / dt))
    rr_t = [a for a, _ in ref_rate]
    rr_v = [b for _, b in ref_rate]

    def ref_rate_at(t):
        i = bisect.bisect_right(rr_t, t) - 1
        return rr_v[i] if i >= 0 else None

    # ---- 阶段分布 ----
    print('\n【阶段分布】(按输出帧)')
    ph_cnt = defaultdict(int)
    for t in S['u'].t:
        ph_cnt[S['phase'].at(t)] += 1
    for ph in sorted(ph_cnt, key=lambda x: (x is None, x)):
        print('  phase=%-6s 帧=%-5d 约%.1fs' % (ph, ph_cnt[ph], ph_cnt[ph] / 50.0))

    print('\n【使能与安全】')
    print('  Mpc_Switch  True帧=%d / %d' % (sum(1 for v in S['mpc'].v if v), len(S['mpc'])))
    print('  Mpc_Switch2 True帧=%d / %d' % (sum(1 for v in S['mpc2'].v if v), len(S['mpc2'])))
    print('  flag True帧=%d / %d' % (sum(1 for v in S['flag'].v if v), len(S['flag'])))
    sv = set(S['safety'].v)
    print('  safety 取值=%s' % sorted(sv)[:8])

    # ---- 逐帧分解 ----
    rows = []
    for t in S['u'].t:
        ph = S['phase'].at(t)
        ref = S['ref'].at(t)
        cur = S['cur'].at(t)
        vel = S['vel'].at(t)
        fl = S['flag'].at(t)
        u = S['u'].at(t)
        if None in (ph, ref, cur, vel, u):
            continue
        ref_n, cur_n = norm360(ref), norm360(cur)
        e = wrap180(ref_n - cur_n)
        ae = abs(e)
        vs = -vel                      # vel_signed = -y
        th = max(15.0, 0.9 * abs(vs))
        bw = min(1.0, max(0.0, th - ae))
        brake = 24.0 * vs * bw
        rw = real_w_at(t)
        rr = ref_rate_at(t)
        rows.append(dict(t=t, ph=ph, ref=ref_n, cur=cur_n, e=e, ae=ae,
                         vel=vel, vs=vs, th=th, bw=bw, brake=brake, u=u,
                         rw=rw, rr=rr, flag=fl,
                         amend=S['amend'].at(t), snap4=S['snap4'].at(t),
                         tgt4=S['tgt4'].at(t), int4=S['int4'].at(t),
                         swive=S['swive'].at(t), boom=S['boom'].at(t)))

    with open(csv_out, 'w') as f:
        f.write('t,phase,ref,cur,e,abs_e,vel_y,vel_signed,brake_th,brake_w,'
                'brake_term,u_real,real_dps,ref_dps,flag,amend,snap4,tgt4,'
                'int4,swive,boom,tab_fast,tab_slow,u_nofast_noint,u_noslow_noint\n')
        for r in rows:
            ph = r['ph']
            if ph == 2:
                tf, ts = itp(r['ae'], P2_IN, P2_FAST), itp(r['ae'], P2_IN, P2_SLOW)
            else:
                tf, ts = itp(r['ae'], P2_IN, P4_FAST), itp(r['ae'], P4_SLOW_IN, P4_SLOW)
            o1 = 0.5 if r['ae'] < 10.0 else 1.0
            sgn = -1.0 if r['e'] < 0 else 1.0
            if ph == 2:
                bf = sgn * tf * o1 - r['brake']
                bs = sgn * ts * o1 - r['brake']
            else:
                bf = (-(tf * o1) - 100.0 if r['e'] < 0 else tf * o1) - r['brake']
                bs = (-(ts * o1) - 100.0 if r['e'] < 0 else ts * o1) - r['brake']
            r['tf'], r['ts'], r['bf'], r['bs'] = tf, ts, bf, bs
            f.write('%.3f,%s,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.4f,%.2f,'
                    '%.2f,%s,%s,%s,%s,%s,%s,%s,%s,%s,%.1f,%.1f,%.1f,%.1f\n'
                    % (r['t'], ph, r['ref'], r['cur'], r['e'], r['ae'],
                       r['vel'], r['vs'], r['th'], r['bw'], r['brake'], r['u'],
                       '' if r['rw'] is None else '%.3f' % r['rw'],
                       '' if r['rr'] is None else '%.3f' % r['rr'],
                       r['flag'], r['amend'], r['snap4'], r['tgt4'], r['int4'],
                       r['swive'], r['boom'], tf, ts, bf, bs))
    print('\n逐帧 CSV: %s  (%d 行)' % (csv_out, len(rows)))

    # ---- 分阶段统计 ----
    for ph in (2, 4):
        rs = [r for r in rows if r['ph'] == ph]
        if not rs:
            print('\n【phase %d】无数据' % ph)
            continue
        print('\n' + '=' * 78)
        print('【phase %d】输出帧=%d  约%.1fs' % (ph, len(rs), len(rs) / 50.0))
        # 只看在动的帧(排除到位保持)
        mv = [r for r in rs if r['ae'] > 3.0]
        print('  其中 |e|>3° 的"在转"帧=%d (%.0f%%)' % (len(mv), 100.0 * len(mv) / len(rs)))
        stat('绝对误差 |e|', [r['ae'] for r in rs], 'deg')
        stat('回转输出 |u|', [abs(r['u']) for r in rs], '码值')
        stat('在转帧 |u|', [abs(r['u']) for r in mv], '码值')
        stat('反馈速度 y', [r['vel'] for r in rs], '°/s?')
        stat('实测角速度(cur差分)', [r['rw'] for r in rs if r['rw'] is not None], '°/s')
        stat('参考推进速率', [r['rr'] for r in rs if r['rr'] is not None], '°/s')
        stat('刹车门限 th', [r['th'] for r in rs], 'deg')
        stat('刹车权重 bw', [r['bw'] for r in rs], '')
        stat('刹车项 24*v*bw', [r['brake'] for r in rs], '码值')

        # 触发比例
        n = len(rs)
        o1 = sum(1 for r in rs if r['ae'] < 10.0)
        o2 = sum(1 for r in rs if r['bw'] > 0.0)
        o2f = sum(1 for r in rs if r['bw'] >= 0.999)
        zero = sum(1 for r in rs if abs(r['u']) < 1e-6)
        print('  O1 减半触发(|e|<10°)      : %d/%d = %.0f%%' % (o1, n, 100.0 * o1 / n))
        print('  O2 刹车介入(bw>0)         : %d/%d = %.0f%%' % (o2, n, 100.0 * o2 / n))
        print('  O2 满刹车(bw=1)           : %d/%d = %.0f%%' % (o2f, n, 100.0 * o2f / n))
        print('  u==0 帧                   : %d/%d = %.0f%%' % (zero, n, 100.0 * zero / n))

        # 快慢表判定: 比较实际 u 与两种预测(不含积分)
        nf = ns = nu = 0
        for r in mv:
            df, ds = abs(r['u'] - r['bf']), abs(r['u'] - r['bs'])
            if min(df, ds) > 260:
                nu += 1
            elif df < ds:
                nf += 1
            else:
                ns += 1
        tot = max(1, len(mv))
        print('  在转帧表型判定: 更像快表=%d(%.0f%%) 更像慢表=%d(%.0f%%) 两者都不像=%d(%.0f%%)'
              % (nf, 100.0 * nf / tot, ns, 100.0 * ns / tot, nu, 100.0 * nu / tot))

        # 误差分档下的实际输出
        print('  |e| 分档 → 实际|u|中位 / 快表值 / 慢表值 / 帧数')
        for lo, hi in ((3, 5), (5, 10), (10, 20), (20, 30), (30, 45), (45, 90), (90, 400)):
            g = [r for r in rs if lo <= r['ae'] < hi]
            if not g:
                continue
            print('    [%3d,%3d)  %7.1f  / %6.1f / %6.1f / %d'
                  % (lo, hi, pct([abs(r['u']) for r in g], .5),
                     pct([r['tf'] for r in g], .5), pct([r['ts'] for r in g], .5), len(g)))

        # 速度反馈 vs 实测 一致性
        pair = [(r['vel'], r['rw']) for r in rs if r['rw'] is not None and abs(r['rw']) > 2.0]
        if pair:
            ratio = [abs(v) / abs(w) for v, w in pair if abs(w) > 2.0]
            same = sum(1 for v, w in pair if (v > 0) == (w > 0))
            print('  速度校验(|实测|>2°/s, n=%d): |y|/|实测| 中位=%.2f  同号比例=%.0f%%'
                  % (len(pair), pct(ratio, .5), 100.0 * same / len(pair)))
            print('    (代码假设 真速度=-y → 期望比值≈1 且同号比例≈0%%)')

        if ph == 4:
            stat('truck_swive', [r['swive'] for r in rs if r['swive'] is not None], 'deg')
            stat('诊断积分 int4', [r['int4'] for r in rs if r['int4'] is not None], '码值')
            resid = [r['u'] - r['bf'] - (r['int4'] or 0.0) for r in mv]
            stat('u - 快表预测 - 积分', resid, '残差')
            resid_s = [r['u'] - r['bs'] - (r['int4'] or 0.0) for r in mv]
            stat('u - 慢表预测 - 积分', resid_s, '残差')
            stat('入口快照 snap4', [r['snap4'] for r in rs if r['snap4'] is not None], 'deg')
            stat('阶段目标 tgt4', [r['tgt4'] for r in rs if r['tgt4'] is not None], 'deg')

    print('\n' + '=' * 78)
    print('说明: 本脚本只读 bag, 未发布任何指令, 未修改节点代码。')


if __name__ == '__main__':
    main()