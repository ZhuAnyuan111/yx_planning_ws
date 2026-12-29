#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""验证假设: 快慢切换中点公式在"跨零行程"下失效 → 恒走慢表 → 回转慢。

只读 bag。对每个 phase2/phase4 连续段:
  1) 用实机诊断量(amendment / snap4 / truck_swive / wxref)复现旧中点公式与快慢判定
  2) 与实机 u 对照, 确认判定复现正确
  3) 给出"沿实际运动方向解缠"的中点公式会如何判定, 量化输出损失

用法: python3 verify_midpoint_wrap.py <bag>
"""
import sys
import math
import bisect
from collections import defaultdict

import rosbag

P2_IN = [0, 1, 3, 5, 25, 30, 45, 90, 180, 360]
P2_FAST = [0, 0, 150, 400, 600, 800, 850, 1000, 1000, 1000]
P2_SLOW = [0, 0, 100, 400, 500, 500, 600, 600, 600, 600]
P4_FAST = [0, 0, 200, 450, 600, 750, 900, 1000, 1000, 1000]
P4_SLOW_IN = [0, 1, 3, 5, 15, 30, 35, 45, 90, 180, 360]
P4_SLOW = [0, 0, 100, 300, 400, 400, 500, 550, 600, 700, 700]
PCT_IN = [0, 30, 45, 65, 80, 100, 140, 180, 360]
PCT_OUT = [0.55, 0.55, 0.55, 0.55, 0.52, 0.52, 0.52, 0.55, 0.55]
FRAC = 0.65


def itp(x, xs, ys):
    if len(xs) != len(ys) or not xs:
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


class Ser:
    def __init__(self):
        self.t, self.v = [], []

    def add(self, t, v):
        self.t.append(t)
        self.v.append(v)

    def at(self, t):
        i = bisect.bisect_right(self.t, t) - 1
        return self.v[i] if i >= 0 else None


def main():
    path = sys.argv[1]
    K = ('phase', 'ref', 'cur', 'u', 'amend', 'snap4', 'tgt4', 'swive', 'vel')
    S = {k: Ser() for k in K}
    t0 = None
    with rosbag.Bag(path) as b:
        for tp, m, t in b.read_messages():
            ts = t.to_sec()
            if t0 is None:
                t0 = ts
            tt = ts - t0
            if tp == '/Sys_SeqAction':
                S['phase'].add(tt, m.data)
            elif tp == '/Sys_SCo_Traj':
                S['ref'].add(tt, m.orientation.x)
            elif tp == '/heading2swing_topic':
                S['cur'].add(tt, m.data)
            elif tp == '/Swing_topic':
                S['vel'].add(tt, m.y)
            elif tp == '/fused_controller_joystick_topic':
                S['u'].add(tt, m.x)
            elif tp == '/test_fused_controller_joystick_topic':
                S['amend'].add(tt, m.x)
                S['snap4'].add(tt, m.y)
                S['tgt4'].add(tt, m.z)
            elif tp == '/truck_swive_angle':
                S['swive'].add(tt, m.data)

    # 切连续段
    segs = []
    cur_seg = None
    for t in S['u'].t:
        ph = S['phase'].at(t)
        if ph not in (2.0, 4.0):
            cur_seg = None
            continue
        if cur_seg is None or cur_seg['ph'] != ph:
            cur_seg = dict(ph=ph, ts=[])
            segs.append(cur_seg)
        cur_seg['ts'].append(t)

    print('=' * 90)
    print('假设验证: 中点公式未沿运动方向解缠 → 跨零行程恒判"已过中点" → 恒慢表')
    print('=' * 90)

    agg = defaultdict(lambda: dict(n=0, old_fast=0, new_fast=0, cross=0,
                                   u_slow_like=0, u_fast_like=0, dur=0.0,
                                   loss=0.0, ae_sum=0.0))

    for si, sg in enumerate(segs):
        ph = int(sg['ph'])
        ts = sg['ts']
        if len(ts) < 10:
            continue
        # phase 与 ref 发布不同步(可达一个10Hz周期): ref/e0 取稳定后(0.3s)的值;
        # 快照 snap 仍取段首(节点就是阶段计数器首帧锁定, 不依赖 ref)
        t_head = ts[min(15, len(ts) - 1)]
        ref_raw = S['ref'].at(t_head)
        amd0 = S['amend'].at(ts[0])
        snap4_0 = S['snap4'].at(ts[0])
        swive = S['swive'].at(t_head)
        cur0 = S['cur'].at(t_head)
        if None in (ref_raw, amd0, cur0):
            continue
        ref = ref_raw % 360.0          # 节点 wxref_swing_angle 已 %360
        cur0 = cur0 % 360.0
        e0 = wrap180(ref - cur0)
        # 跨零判据: 解缠后的 amendment 与归一化 ref 是否同圈
        # 同圈 <=> |snap - ref| == |e0| (即 snap-ref 与 -e0 一致)
        snap = amd0 if ph == 2 else (snap4_0 if snap4_0 is not None else amd0)
        cross = abs(abs(snap - ref) - abs(e0)) > 1.0
        # 段内 ref 是否恒定(目标跳变会使单一 e0 失去代表性)
        refs = set(round((S['ref'].at(t) or 0.0) % 360.0, 1) for t in ts[15:])
        ref_stable = len(refs) <= 2

        a = agg[ph]
        a['n'] += 1
        a['dur'] += (ts[-1] - ts[0])
        if cross:
            a['cross'] += 1

        n_old_fast = n_new_fast = 0
        slow_like = fast_like = 0
        loss = 0.0
        ae_sum = 0.0
        for t in ts:
            amd = S['amend'].at(t)
            rf = (S['ref'].at(t) or 0.0) % 360.0   # 节点用归一化后的 wxref
            cu = S['cur'].at(t)
            uu = S['u'].at(t)
            if None in (amd, cu, uu):
                continue
            e = wrap180(rf - (cu % 360.0))
            ae = abs(e)
            ae_sum += ae
            if ph == 2:
                tf = itp(ae, P2_IN, P2_FAST)
                tl = itp(ae, P2_IN, P2_SLOW)
                # 旧公式(逐字复刻 L1315/L1319)
                if e < 0:
                    High = snap - (snap - rf) * FRAC
                    of = amd > High
                else:
                    High = snap + (rf - snap) * FRAC
                    of = amd < High
            else:
                tf = itp(ae, P2_IN, P4_FAST)
                tl = itp(ae, P4_SLOW_IN, P4_SLOW)
                sw = S['swive'].at(t)
                sn4 = S['snap4'].at(t)
                if sw is None or sn4 is None:
                    continue
                comp = min(rf, sw) if e < 0 else max(rf, sw)
                err = abs(sn4 - comp)
                pc = itp(err, PCT_IN, PCT_OUT)
                High = sn4 + (comp - sn4) * pc
                of = (amd > High) if e < 0 else (amd < High)
            # 新公式: 中点沿实际运动方向 = snap + FRAC*e0 (等价于剩余>35%总行程)
            High_new = snap + FRAC * e0
            nf = (amd > High_new) if e0 < 0 else (amd < High_new)
            n_old_fast += int(of)
            n_new_fast += int(nf)
            # 实机更像哪张表
            sgn = -1.0 if e < 0 else 1.0
            o1 = 0.5 if ae < 10.0 else 1.0
            if ph == 2:
                pf, ps = sgn * tf * o1, sgn * tl * o1
            else:
                pf = (-(tf * o1) - 100.0) if e < 0 else tf * o1
                ps = (-(tl * o1) - 100.0) if e < 0 else tl * o1
            if abs(uu - ps) < abs(uu - pf):
                slow_like += 1
            else:
                fast_like += 1
            if nf and not of:
                loss += (tf - tl)
        a['old_fast'] += n_old_fast
        a['new_fast'] += n_new_fast
        a['u_slow_like'] += slow_like
        a['u_fast_like'] += fast_like
        a['loss'] += loss
        a['ae_sum'] += ae_sum

        if si < 14 or (cross and si < 40):
            print('\n段%-3d phase%d  时长%5.1fs  帧%-5d  跨零=%s' %
                  (si, ph, ts[-1] - ts[0], len(ts), '是' if cross else '否'))
            print('   起点cur=%7.2f  目标ref=%7.2f(原始%8.2f)  e0=%8.2f  快照snap=%8.2f' %
                  (cur0, ref, ref_raw, e0, snap))
            print('   |snap-ref|=%7.2f  vs |e0|=%7.2f  → %s   ref稳定=%s' %
                  (abs(snap - ref), abs(e0), '不同圈(中点失效)' if cross else '同圈', ref_stable))
            print('   旧中点High=%8.2f   新中点High=%8.2f' %
                  ((snap - (snap - ref) * FRAC) if e0 < 0 else (snap + (ref - snap) * FRAC),
                   snap + FRAC * e0))
            if ph == 4 and swive is not None:
                print('   truck_swive=%7.2f (超[0,360)=%s)' % (swive, swive >= 360.0))
            print('   旧公式判快帧=%-5d 新公式判快帧=%-5d  实机更像慢表帧=%-5d 更像快表帧=%-5d'
                  % (n_old_fast, n_new_fast, slow_like, fast_like))
            print('   若按新公式, 可多获得的幅值累计=%.0f 码值·帧 (平均每次转动 %.1f)'
                  % (loss, loss / max(1, len(ts))))

    print('\n' + '=' * 90)
    print('【汇总】')
    for ph in (2, 4):
        a = agg[ph]
        if not a['n']:
            continue
        tot = a['u_slow_like'] + a['u_fast_like']
        print('\nphase %d: 段数=%d  其中跨零段=%d (%.0f%%)  总时长=%.1fs'
              % (ph, a['n'], a['cross'], 100.0 * a['cross'] / a['n'], a['dur']))
        print('  旧公式判"快"帧占比 = %.1f%%' % (100.0 * a['old_fast'] / max(1, tot)))
        print('  新公式判"快"帧占比 = %.1f%%' % (100.0 * a['new_fast'] / max(1, tot)))
        print('  实机输出更像慢表 = %.1f%%   更像快表 = %.1f%%'
              % (100.0 * a['u_slow_like'] / max(1, tot), 100.0 * a['u_fast_like'] / max(1, tot)))
        print('  平均绝对误差 = %.1f°' % (a['ae_sum'] / max(1, tot)))
        print('  被慢表吃掉的幅值累计 = %.0f 码值·帧' % a['loss'])
    print('\n说明: 只读分析, 未发布指令, 未修改节点。')


if __name__ == '__main__':
    main()