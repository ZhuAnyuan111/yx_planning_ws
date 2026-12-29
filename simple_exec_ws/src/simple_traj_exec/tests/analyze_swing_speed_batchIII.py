#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[批III M1] 仿真专项: 角速度是否真的变快 + 快慢表切换点是否正常.

回答两个问题(用闭环仿真实测, 不用输出码值代替速度):
  Q1 速度: 峰值角速度 / 巡航段角速度中位 / 到位时间 / 平均角速度, 新版 vs 部署版(HEAD)。
  Q2 切换: 逼近段的 快→慢 切换次数、切换时"剩余行程占比"、是否出现 慢→快 回跳(抖振)。
     理论切换点: 剩余占比 == (1-frac); P2 frac=0.65 → 0.35; P4 frac=interpolate(|arc|)。

对象与 test_swing_batchII.loop 完全一致: 一阶惯性 tau=0.15s + 纯延迟 0.1s,
u=±1000 对应 ±vmax(15°/s), DT=0.1s。表型直接取自探针镜像的 use_fast(非事后推断)。

用法: python3 analyze_swing_speed_batchIII.py
"""
import os
import random
import sys
from collections import deque

import probe_swing_infinite_rotation as P
import test_swing_batchII as T
import test_swing_batchIII_regress as R

P2, P4 = T.P2, T.P4
DT, FRAC = T.DT, R.FRAC
SHORT = T.SHORT
VMAX, TAU, DELAY = 15.0, 0.15, 0.1

# (控制器, 目标, flag, 起点, 上一阶段残值rec_t, truck_swive, 说明)
CASES = [
    (P2, 267.976, True, 29.716, 29.473, 19.473, '实机phase2段1'),
    (P4, 29.473, False, 320.526, 267.976, 19.473, '实机phase4'),
    (P2, 30.0, False, 340.0, 267.976, 30.0, '正向跨零'),
    (P2, 300.0, True, 20.0, 29.473, 300.0, '负向跨零'),
    (P4, 340.0, True, 30.0, 29.473, 340.0, '负向跨零'),
    (P4, 100.0, False, 350.0, 267.976, 100.0, '正向跨零'),
    (P2, 130.0, False, 100.0, 130.0, 130.0, '对照:同圈非跨零'),
    (P4, 200.0, False, 170.0, 200.0, 200.0, '对照:同圈非跨零'),
]


def run(funcs, attrs, ctrl, tgt, flag, st, rec_t, swive, dur=60.0, seed=0):
    random.seed(seed)
    s = P.make_stub(funcs, attrs)
    s.swing_clockwise_switch = flag
    s.wxref_swing_angle = tgt
    s.record_4_wxref_swing_angle = rec_t
    s.record_2_wxref_swing_angle = rec_t
    s.record_4_current_angle_swing_end = st
    s.record_2_current_angle_swing_end = st
    s.truck_swive_data_angle = swive
    s.amendment_current_angle_swing = st
    s.wxref_arm_angle = 0.0
    s.current_angle_arm_ = 0.0
    s.current_angle_boom_ = 30.0
    s.seqactionmode = 4 if ctrl == P4 else 2
    k = '4' if ctrl == P4 else ''
    fn = funcs[ctrl]
    q, v, travel = st % 360.0, 0.0, 0.0
    pipe = deque([0.0] * max(1, int(round(DELAY / DT))))
    rows = []
    for i in range(int(dur / DT)):
        s.current_angle_swing_ = q
        s.current_velovity_swing_ = -v          # 实机 y 与角度增量反向
        fn(s)
        u = max(-1000.0, min(1000.0, s.u_swing_fused_))
        pipe.append(u)
        v += (pipe.popleft() / 1000.0 * VMAX - v) * DT / TAU
        dq = v * DT
        travel += dq
        rows.append({'t': (i + 1) * DT, 'err': abs(SHORT(tgt - q)), 'v': v,
                     'u': u, 'arc': getattr(s, 'swing_arc_' + k),
                     'lock': bool(getattr(s, 'swing_long_lock_' + k)),
                     'fast': getattr(s, R.PROBE_ATTR, None)})
        q = (q + dq) % 360.0
    return rows, abs(travel) / 360.0


def med(xs):
    xs = sorted(xs)
    if not xs:
        return 0.0
    n = len(xs)
    return xs[n // 2] if n % 2 else 0.5 * (xs[n // 2 - 1] + xs[n // 2])


def metrics(rows, ctrl, turns, want):
    # 到位时间: 最后一次 |e|>2° 之后的时刻(即此后永久进入 2° 带)
    idx = max([i for i, r in enumerate(rows) if r['err'] > 2.0] or [-1])
    t_arr = rows[idx + 1]['t'] if idx + 1 < len(rows) else float('nan')
    cruise = [r for r in rows[:idx + 1] if r['err'] >= 40.0]
    appr = rows[:idx + 1]
    peak = max(abs(r['v']) for r in rows)
    vc = med([abs(r['v']) for r in cruise])
    # 切换分析(只看逼近段, 排除长边锁存帧: 长边两版同式)
    # 正确性判据: **分界带外**决策必须与理论一致(剩余>阈值→快, <阈值→慢);
    #   带内(±0.05)允许因 ±1.5° 参考抖动而翻转 —— 那是旧版也有的固有抖振.
    seq = [r for r in appr if r['fast'] is not None and not r['lock']]
    f2s, s2f, oob, band_flips, at = 0, 0, 0, 0, []
    for r in seq:
        ratio = r['err'] / abs(r['arc']) if r['arc'] else float('nan')
        if ratio == ratio and abs(ratio - want) > 0.05:
            if bool(r['fast']) != (ratio > want):
                oob += 1
    for a, b in zip(seq, seq[1:]):
        rb = b['err'] / abs(b['arc']) if b['arc'] else float('nan')
        if a['fast'] and not b['fast']:
            f2s += 1
            at.append(rb)
        elif (not a['fast']) and b['fast']:
            s2f += 1
        if bool(a['fast']) != bool(b['fast']) and abs(rb - want) <= 0.05:
            band_flips += 1
    fast_ratio = (sum(1 for r in cruise if r['fast']) / len(cruise)) if cruise else 0.0
    return {'t_arr': t_arr, 'peak': peak, 'vc': vc, 'turns': turns,
            'final': rows[-1]['err'], 'n_cruise': len(cruise),
            'fast_ratio': fast_ratio, 'f2s': f2s, 's2f': s2f, 'oob': oob,
            'band_flips': band_flips, 'sw_at': at, 'nc': len(seq)}


def main():
    ht = R.head_source()
    try:
        fh, _, ah = R.build_snapshot(ht, transform=R.instrument)
        fn, _, an = R.build(R.NEW, transform=R.instrument)
        print('=' * 108)
        print('[批III M1] 仿真角速度与快慢切换专项 (对象: tau=0.15s + 延迟0.1s, u=1000→15°/s)')
        print('=' * 108)
        hdr = ('%-16s %-6s %7s %7s %7s %7s %7s %6s %6s %6s %6s'
               % ('工况', '版本', '峰值°/s', '巡航°/s', '到位s', '行程均°/s',
                  '巡航快表', '快→慢', '慢→快', '带外错', '终误差'))
        bad = []
        for ctrl, tgt, flag, st, rec_t, swive, note in CASES:
            rn, tn = run(fn, an, ctrl, tgt, flag, st, rec_t, swive)
            ro, to = run(fh, ah, ctrl, tgt, flag, st, rec_t, swive)
            arc0 = abs(rn[0]['arc'])
            frac = FRAC if ctrl == P2 else R.itp(arc0, R.PCT_IN, R.PCT_OUT)
            want = 1.0 - frac
            mn, mo = metrics(rn, ctrl, tn, want), metrics(ro, ctrl, to, want)
            print('\n%s  %s  目标=%.3f 起点=%.3f flag=%s  arc=%.2f  理论切换剩余占比=%.3f'
                  % (note, 'P2' if ctrl == P2 else 'P4', tgt, st, flag, arc0, want))
            print(hdr)
            for tag, m, tt in (('部署版', mo, to), ('修复后', mn, tn)):
                avg = (tt * 360.0 / m['t_arr']
                       if m['t_arr'] == m['t_arr'] and m['t_arr'] > 0 else 0.0)
                print('%-16s %-6s %7.2f %7.2f %7.2f %7.2f %6.0f%% %6d %6d %6d %6.3f'
                      % ('', tag, m['peak'], m['vc'], m['t_arr'], avg,
                         100 * m['fast_ratio'], m['f2s'], m['s2f'], m['oob'],
                         m['final']))
            print('    快→慢时剩余占比: 部署版=%s  修复后=%s  (理论 %.3f)'
                  % ([round(x, 3) for x in mo['sw_at']],
                     [round(x, 3) for x in mn['sw_at']], want))
            print('    分界带内翻转次数(±1.5°抖动固有): 部署版=%d  修复后=%d'
                  % (mo['band_flips'], mn['band_flips']))
            # 判据: 巡航速度不降; 到位不劣化; 分界带外决策零错误(即切换点正确且无大幅抖振)
            if mn['vc'] < mo['vc'] - 1e-9:
                bad.append((note, '巡航速度下降', mn['vc'], mo['vc']))
            if mn['t_arr'] > mo['t_arr'] + 0.5:
                bad.append((note, '到位变慢', mn['t_arr'], mo['t_arr']))
            if mn['oob']:
                bad.append((note, '分界带外决策错误帧', mn['oob']))
            if not mn['sw_at'] or abs(mn['sw_at'][0] - want) > 0.05:
                bad.append((note, '首次切换点偏离理论', mn['sw_at'][:1], want))
        print('\n' + '=' * 108)
        print('违例: %d %s' % (len(bad), bad))
        print('=' * 108)
        return 0 if not bad else 1
    finally:
        if os.path.exists(R.SNAP):
            os.remove(R.SNAP)


if __name__ == '__main__':
    sys.exit(main())