#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""实机 bag 离线分析: 验证缺陷A/B/C 指纹是否成立 (只读 bag, 不改节点).

用法: source /opt/ros/noetic/setup.bash && python3 analyze_swing_bag.py [bag路径]
指纹:
  F-A  无限回转: 单阶段内 unwrap 行程 > 1.5 圈 且 末段平均|u| > 100
  F-B  到位自激: |最短误差| < 2° 持续 >= 2s 但 平均|u| > 100
  F-C  归一缺口: 参考角落入 [360,540] (或 >540 多圈) 且 实际停角 != 参考意图
  F-A1 原始差≈360: 回放原版控制器重建 amendment/raw, 在真目标处 |raw| ≈ 360±eps
"""
import sys
import math
from collections import defaultdict

import rosbag

BAG = sys.argv[1] if len(sys.argv) > 1 else \
    '/home/zhuay/yx_planning_ws/src/action_fused_pyws/swing_1209_1622.bag'


def short(d):
    return (d + 180.0) % 360.0 - 180.0


def load():
    S = defaultdict(list)
    with rosbag.Bag(BAG) as b:
        for topic, msg, t in b.read_messages():
            ts = t.to_sec()
            if topic == '/heading2swing_topic':
                S['cur'].append((ts, msg.data))
            elif topic == '/Swing_topic':
                S['vel'].append((ts, msg.y))
            elif topic == '/Sys_SCo_Traj':
                S['ref4'].append((ts, msg.orientation.x))
            elif topic == '/2stage_traj_topic':
                S['ref2'].append((ts, msg.orientation.x))
            elif topic == '/Sys_SeqAction':
                S['phase'].append((ts, msg.data))
            elif topic == '/swing_clockwise_flag':
                S['flag'].append((ts, msg.data))
            elif topic == '/fused_controller_joystick_topic':
                S['u'].append((ts, msg.x))
            elif topic == '/test_fused_controller_joystick_topic':
                S['ut'].append((ts, msg.x))
            elif topic == '/field_marker':
                S['mark'].append((ts, msg.data))
    return S


def at(series, ts):
    """零阶保持: 取 <= ts 的最后一条."""
    lo, hi = 0, len(series) - 1
    if not series or ts < series[0][0]:
        return None
    while lo < hi:
        mid = (lo + hi + 1) // 2
        if series[mid][0] <= ts:
            lo = mid
        else:
            hi = mid - 1
    return series[lo][1]


def unwrap(vals):
    out = [vals[0]]
    for v in vals[1:]:
        d = short(v - (out[-1] % 360.0))
        out.append(out[-1] + d)
    return out


def main():
    S = load()
    t0 = S['cur'][0][0]
    print('bag=%s  时长=%.1fs  样本: cur=%d u=%d phase=%d' %
          (BAG.split('/')[-1], S['cur'][-1][0] - t0, len(S['cur']), len(S['u']), len(S['phase'])))
    print('打点:', [(round(t - t0, 2), m) for t, m in S['mark']])
    curs = [v for _, v in S['cur']]
    print('当前角范围: [%.1f, %.1f]  首=%.1f 末=%.1f' % (min(curs), max(curs), curs[0], curs[-1]))
    refs4 = [v for _, v in S['ref4']]
    refs2 = [v for _, v in S['ref2']]
    print('ref4范围: [%.1f, %.1f]  ref2范围: [%.1f, %.1f]' %
          (min(refs4), max(refs4), min(refs2), max(refs2)))

    # 阶段分段
    segs = []
    for ts, p in S['phase']:
        if not segs or segs[-1][2] != p:
            segs.append([ts, ts, p])
        else:
            segs[-1][1] = ts
    print('\n== 阶段时间线 ==')
    for a, b, p in segs:
        print('  t=%6.2f~%6.2f  phase=%s' % (a - t0, b - t0, p))

    # 逐帧对齐 (以 cur 10Hz 为基准)
    rows = []
    for ts, cur in S['cur']:
        p = at(S['phase'], ts)
        ref = at(S['ref2'], ts) if p == 2 else at(S['ref4'], ts)
        u = at(S['u'], ts)
        v = at(S['vel'], ts)
        rows.append((ts, p, ref, cur, v, u))
    uw = unwrap([r[3] for r in rows])

    print('\n== 分阶段行程/输出 ==')
    for a, b, p in segs:
        idx = [i for i, r in enumerate(rows) if a <= r[0] <= b + 0.11]
        if not idx:
            continue
        travel = uw[idx[-1]] - uw[idx[0]]
        us = [rows[i][5] for i in idx if rows[i][5] is not None]
        tail = us[-20:] if us else []
        refs = [rows[i][2] for i in idx if rows[i][2] is not None]
        print('  phase=%s t=%5.2f~%5.2f 行程=%7.1f°(%.2f圈) ref=[%.1f,%.1f] '
              '末|u|均=%6.1f max|u|=%6.1f' %
              (p, a - t0, b - t0, travel, travel / 360.0,
               min(refs) if refs else -1, max(refs) if refs else -1,
               sum(abs(x) for x in tail) / len(tail) if tail else -1,
               max(abs(x) for x in us) if us else -1))

    # F-A: 多圈 + 持续输出
    print('\n== F-A 无限回转指纹 ==')
    hitA = False
    for a, b, p in segs:
        idx = [i for i, r in enumerate(rows) if a <= r[0] <= b + 0.11]
        if len(idx) < 10:
            continue
        travel = uw[idx[-1]] - uw[idx[0]]
        us = [rows[i][5] for i in idx if rows[i][5] is not None]
        tail = us[-20:] if us else []
        mt = sum(abs(x) for x in tail) / len(tail) if tail else 0
        if abs(travel) > 540 and mt > 100:
            hitA = True
            print('  成立: phase=%s 行程%.1f°(%.2f圈) 末|u|均=%.1f' % (p, travel, travel / 360, mt))
    if not hitA:
        print('  本bag未出现 >1.5圈+持续输出 的跑飞段')

    # F-B: 到位自激
    print('\n== F-B 到位自激指纹 (|err|<2° 持续>=2s 且 平均|u|>100) ==')
    hitB = False
    win = []
    for i, r in enumerate(rows):
        if r[2] is None or r[5] is None:
            continue
        e = abs(short(r[2] - r[3]))
        if e < 2.0:
            win.append(i)
        else:
            if len(win) >= 20:
                us = [rows[j][5] for j in win]
                m = sum(abs(x) for x in us) / len(us)
                if m > 100:
                    hitB = True
                    print('  成立: t=%5.2f~%5.2f phase=%s ref=%.1f 平均|u|=%.1f max|u|=%.1f' %
                          (rows[win[0]][0] - t0, rows[win[-1]][0] - t0, rows[win[0]][1],
                           rows[win[0]][2], m, max(abs(x) for x in us)))
            win = []
    if not hitB:
        print('  本bag未出现 到位后持续大输出 的自激段')

    # F-C: 归一缺口
    print('\n== F-C 归一缺口指纹 (ref 落入 [360,540] 或 >540) ==')
    hitC = False
    for name in ('ref4', 'ref2'):
        bad = [(t - t0, v) for t, v in S[name] if 360 <= v <= 540 or v > 540 or v < -180]
        if bad:
            hitC = True
            print('  %s 越界样本 %d 个, 例: %s' % (name, len(bad), [(round(a, 1), round(v, 1)) for a, v in bad[:6]]))
    if not hitC:
        print('  本bag参考角均在 [-180,360) 合法域, 缺口未被激励')

    # 末态
    last = rows[-1]
    print('\n末帧: t=%.2f phase=%s ref=%s cur=%.1f u=%s' %
          (last[0] - t0, last[1], last[2], last[3], last[5]))
    print('总行程=%.1f° (%.2f圈)' % (uw[-1] - uw[0], (uw[-1] - uw[0]) / 360.0))

    # F-A1: 重建 amendment/raw, 判定 sign(raw) vs sign(最短差) 错配
    print('\n== F-A1 符号/幅值表示错配 (原版 amendment 守卫重建) ==')
    mism = 0
    tot = 0
    for a, b, p in segs:
        if p not in (2.0, 4.0, 5.0):
            continue
        idx = [i for i, r in enumerate(rows) if a <= r[0] <= b + 0.11]
        if not idx:
            continue
        # record_4_* = 上一阶段目标/结束角
        prev = [s for s in segs if s[1] < a]
        rec_wxref = rows[[i for i, r in enumerate(rows) if r[0] <= prev[-1][1]][-1]][2] if prev else None
        rec_cur = rows[[i for i, r in enumerate(rows) if r[0] <= prev[-1][1]][-1]][3] if prev else None
        if rec_wxref is None:
            continue
        flag = at(S['flag'], a)
        for i in idx[::10]:
            ts, pp, ref, cur, v, u = rows[i]
            if ref is None:
                continue
            amd = amendment(flag, rec_wxref, rec_cur, cur)
            raw = ref - amd
            sh = short(ref - cur)
            tot += 1
            bad = (raw > 0) != (sh > 0) and abs(sh) > 1.0
            mism += bad
            if i == idx[0] or bad:
                print('  t=%5.2f ph=%s ref=%6.1f cur=%6.1f amd=%7.1f raw=%7.1f 最短=%7.1f '
                      'sign(raw)=%+d sign(短)=%+d %s u=%7.1f' %
                      (ts - t0, pp, ref, cur, amd, raw, sh,
                       1 if raw > 0 else -1, 1 if sh > 0 else -1,
                       '<<错配' if bad else '', u if u is not None else -1))
    print('  错配帧 %d/%d' % (mism, tot))


def amendment(flag, rec_wxref, rec_cur, cur):
    """逐字复刻原版 L1164-1232 amendment 守卫."""
    if flag:
        if rec_wxref < 135:
            if 180 < cur < 360:
                return cur - 360
            return cur
        else:
            if rec_wxref > 225:
                if 0 < rec_cur < 180:
                    if 0 < cur < 180:
                        return cur + 360
                    if 180 < cur <= 360:
                        return cur
                else:
                    return cur
            else:
                if 270 < cur < 360:
                    return cur - 360
                return cur
    else:
        if rec_wxref < 135:
            if 180 < rec_cur < 360:
                if 180 < cur < 360:
                    return cur - 360
                if 0 <= cur < 180:
                    return cur
            else:
                return cur
        else:
            if rec_wxref > 225:
                if 0 < cur < 180:
                    return cur + 360
                return cur
            else:
                if 0 < cur < 90:
                    return cur + 360
                return cur
    return cur


if __name__ == '__main__':
    main()