#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[批III M1] 快慢中点跨零修复 专项验收门禁。

背景(实机 swing_slow.bag 实测):
  上游 /Sys_SCo_Traj.orientation.x 实际范围 -92.02~389.47(505/1216 帧≥360)。
  旧最短路径中点式 record+(ref-record)*frac 混用"解缠域 record/amendment"与
  "归一化域 ref", 跨零行程两者不同圈 → 中点落到运动反方向 → 恒判"已过中点" → 全程慢表。
  phase2 段1: snap=29.716 ref=267.976 e0=-121.75, 旧中点=+184.59(反方向),
             399 帧仅 4 帧判快, 98.9% 帧走慢表, |e| 均值 91.6° 仍只给 600(快表应 918~1000)。
  phase4 段: snap4=320.526 ref=29.473 e0=+68.95, truck_swive 379.473→%360=19.473
             → 旧 comp=max(29.473,19.473)=29.473, 旧中点=160.45, 而 amendment∈[320,387]
             → 恒判慢; 实机 e=46.967 时 u=552.19 与慢表插值 552.19 逐位相同。
  关键前提: amendment 守卫键控的是**上一阶段**的 record_4(P2)/record_2(P4) 残值,
            实机 phase2 期间 record_4_wxref=29.473、phase4 期间 record_2_wxref=267.976;
            不还原该残值就复现不出缺陷(故 T.loop 新增 rec_t/swive 覆盖)。

修复: 长边/最短路径统一 use_fast = |e| > (1-frac)*|arc|, arc 由 helper 在 restart 锁定
      (长边=e_raw∓360, 最短路径=e_raw), 无需新增状态。

用例:
  TC-M01 静态: 两处判据均为 arc 式; P2 不再用 ref 做快慢比较; P4 comp 变量已消除
  TC-M02 闭环: 实机 phase2/phase4 跨零几何 → 巡航走快表(旧版恒慢表)
  TC-M03 闭环: 跨零正向/反向 × P2/P4 共 6 几何 → 巡航幅值显著高于旧版
  TC-M04 数值: 巡航段快表帧占比 新>旧, 且到位时间不劣化
  TC-M05 闭环: 非跨零工况 → 新旧差异仅限抖动边界(≤8帧), 到位精度不劣化
  TC-M06 oracle: 长边工况表型与独立 oracle 逐帧一致(长边行为未被本次改动破坏)
  TC-M07 闭环: 跨零到位尾段静置(无极限环) + 中位残差死区量级(≤2°) + 不绕整圈
  TC-M08 控制器: phase5 门控不受影响(boom<12→0; boom≥12→慢表)
  TC-M09 控制器: inf/-inf/nan 不抛异常且不加速(|u|≤慢表上限)
  TC-M10 实机帧: 用 bag 逐字数据验证旧公式判定==实机表型, 新公式转快表

用法: python3 test_swing_batchIII.py   (全过 exit 0)
"""
import ast
import math
import sys

import probe_swing_infinite_rotation as P
import test_swing_batchII as T

NEW = P.NODE_SRC
P2, P4 = T.P2, T.P4
FN, AN = T.FN, T.AN          # 当前(修复后)
FL, AL = T.FL, T.AL          # pre_batchI 备份(旧中点公式)
TREE = ast.parse(open(NEW, encoding='utf-8').read())
SHORT = T.SHORT
DT = T.DT

P2_IN = [0, 1, 3, 5, 25, 30, 45, 90, 180, 360]
P2_FAST = [0, 0, 150, 400, 600, 800, 850, 1000, 1000, 1000]
P2_SLOW = [0, 0, 100, 400, 500, 500, 600, 600, 600, 600]
P4_FAST = [0, 0, 200, 450, 600, 750, 900, 1000, 1000, 1000]
P4_SLOW_IN = [0, 1, 3, 5, 15, 30, 35, 45, 90, 180, 360]
P4_SLOW = [0, 0, 100, 300, 400, 400, 500, 550, 600, 700, 700]
PCT_IN = [0, 30, 45, 65, 80, 100, 140, 180, 360]
PCT_OUT = [0.55, 0.55, 0.55, 0.55, 0.52, 0.52, 0.52, 0.55, 0.55]
FRAC = 0.65

RESULTS = []


def record(tc, name, expect, ok, actual):
    RESULTS.append((tc, name, ok, actual))
    print('[%s] %s %s | 预期: %s | 实测: %s'
          % ('PASS' if ok else 'FAIL', tc, name, expect, actual))


def itp(x, xs, ys):
    if x <= xs[0]:
        return ys[0]
    if x >= xs[-1]:
        return ys[-1]
    i = 0
    while i < len(xs) - 1 and xs[i + 1] <= x:
        i += 1
    return ys[i] + (ys[i + 1] - ys[i]) * (x - xs[i]) / (xs[i + 1] - xs[i])


def med(v):
    if not v:
        return float('nan')
    s = sorted(v)
    return s[len(s) // 2]


def cruise_mag(res, lo=40.0):
    """巡航段(|e|>lo)的 |u| 中位数. 用 err 序列(最短路径差)筛帧."""
    return med([abs(u) for u, e in zip(res['u'], res['err']) if e > lo])


def fast_ratio(res, ctrl):
    """巡航段中"幅值更接近快表"的帧占比(扣除 O1 减半)."""
    n = f = 0
    for u, e in zip(res['u'], res['err']):
        if e <= 40.0:
            continue
        n += 1
        tf = itp(e, P2_IN, P2_FAST if ctrl == P2 else P4_FAST)
        ts = itp(e, P2_IN if ctrl == P2 else P4_SLOW_IN,
                 P2_SLOW if ctrl == P2 else P4_SLOW)
        if abs(abs(u) - tf) < abs(abs(u) - ts):
            f += 1
    return (f / n) if n else float('nan'), n


# 跨零几何: (ctrl, target, flag, start, rec_t, swive, 说明)
#   rec_t = amendment 守卫键控的**上一阶段** record_4(P2)/record_2(P4) 目标残值;
#   swive = /truck_swive_angle 经入口 %360 后的值(仅 P4 旧公式用).
#   前两组逐字取自实机 swing_slow.bag, 其余按同一机理构造(正/反向 × P2/P4).
CROSS = [
    (P2, 267.976, True, 29.716, 29.473, 19.473,
     '实机phase2段1 e0=-121.75 snap=29.716 旧中点=+184.59(反方向)'),
    (P4, 29.473, False, 320.526, 267.976, 19.473,
     '实机phase4 e0=+68.95 snap=320.526 comp=29.473 旧中点=160.45'),
    (P2, 30.0, False, 340.0, 267.976, 30.0, '正向跨零 e0=+50 snap=340'),
    (P2, 300.0, True, 20.0, 29.473, 300.0, '负向跨零 e0=-80 snap=20'),
    (P4, 340.0, True, 30.0, 29.473, 340.0, '负向跨零 e0=-50 snap=30'),
    (P4, 100.0, False, 350.0, 267.976, 100.0, '正向跨零 e0=+110 snap=350'),
]
# 非跨零几何(同圈): 用于确认未引入无关回归
SAME = [
    (P2, 130.0, False, 100.0), (P2, 110.0, True, 100.0),
    (P2, 200.0, False, 170.0), (P4, 130.0, False, 100.0),
    (P4, 200.0, False, 170.0), (P4, 118.0, True, 100.0),
]


def run(funcs, attrs, case, dur=60.0, seed=0):
    cn, tg, fl, st, rec_t, swive, _note = case
    return T.loop(funcs, attrs, cn, tg, fl, st, dur=dur, seed=seed,
                  rec_t=rec_t, swive=swive)


def main():
    # ---------------- TC-M01 静态契约 ----------------
    src_ok = []
    for nm in (P2, P4):
        node = next(n for n in ast.walk(TREE)
                    if isinstance(n, ast.FunctionDef) and n.name == nm)
        seg = ast.dump(node)
        # 判据必须含 arc 属性读取
        arc_attr = 'swing_arc_' if nm == P2 else 'swing_arc_4'
        has_arc = any(isinstance(n, ast.Attribute) and n.attr == arc_attr
                      and isinstance(n.ctx, ast.Load) for n in ast.walk(node))
        src_ok.append((nm, has_arc))
    p2node = next(n for n in ast.walk(TREE)
                  if isinstance(n, ast.FunctionDef) and n.name == P2)
    p4node = next(n for n in ast.walk(TREE)
                  if isinstance(n, ast.FunctionDef) and n.name == P4)
    p4_comp = sum(1 for n in ast.walk(p4node)
                  if isinstance(n, ast.Name) and n.id == 'truck_swive_data_angle_comp')
    # P2 快慢判据不再读 ref_swing_angle(该变量仍供抖动/诊断, 只禁其参与 High_ 赋值)
    p2_high_rhs_ref = 0
    for n in ast.walk(p2node):
        if (isinstance(n, ast.Assign) and isinstance(n.targets[0], ast.Attribute)
                and n.targets[0].attr == 'High_Slow_Switch_Values'):
            p2_high_rhs_ref += sum(1 for x in ast.walk(n.value)
                                   if isinstance(x, ast.Attribute)
                                   and x.attr == 'ref_swing_angle')
    ok1 = (all(h for _, h in src_ok) and p4_comp == 0 and p2_high_rhs_ref == 0)
    record('TC-M01', '静态: 判据统一 arc 式, 旧混用项已消除',
           'P2/P4 均读 arc; P4 comp 引用=0; P2 High_ 右值不含 ref_swing_angle',
           ok1, 'arc读取=%s comp引用=%d P2High含ref=%d' % (src_ok, p4_comp, p2_high_rhs_ref))

    # ---------------- TC-M02 实机 phase2/phase4 几何 ----------------
    bad2, rows2 = [], []
    for case in CROSS[:2]:
        cn, tg, fl, st, rec_t, swive, note = case
        a = run(FN, AN, case)
        b = run(FL, AL, case)
        ma, mb = cruise_mag(a), cruise_mag(b)
        rows2.append((cn[:6], tg, round(ma, 1), round(mb, 1)))
        # 新版巡航应走快表(≥900), 旧版应恒慢表(P2≤650 / P4≤750)
        lim_old = 650.0 if cn == P2 else 750.0
        if not (ma >= 900.0 and mb <= lim_old):
            bad2.append(rows2[-1])
    record('TC-M02', '实机 phase2/phase4 跨零几何复现与修复',
           '新版巡航|u|中位≥900(快表) 且 旧版≤慢表上限(恒慢表)',
           not bad2, '明细(控制器,目标,新,旧)=%s' % rows2)

    # ---------------- TC-M03 六跨零几何幅值提升 ----------------
    bad3, rows3 = [], []
    for case in CROSS:
        cn, tg, fl, st, rec_t, swive, note = case
        a = run(FN, AN, case)
        b = run(FL, AL, case)
        ma, mb = cruise_mag(a), cruise_mag(b)
        rows3.append((cn[:6], tg, st, round(ma, 1), round(mb, 1)))
        if not (ma > mb + 50.0):
            bad3.append(rows3[-1])
    record('TC-M03', '6 个跨零几何巡航幅值提升',
           '每例 新版巡航|u|中位 > 旧版+50',
           not bad3, '例数=%d 未提升=%d 明细=%s' % (len(CROSS), len(bad3), rows3))

    # ---------------- TC-M04 快表占比与到位时间 ----------------
    bad4, rows4 = [], []
    for case in CROSS:
        cn, tg, fl, st, rec_t, swive, note = case
        a = run(FN, AN, case)
        b = run(FL, AL, case)
        ra, na = fast_ratio(a, cn)
        rb, nb = fast_ratio(b, cn)
        # 到位时间: 首次 |e|<2° 的帧号
        def t2(res):
            for i, e in enumerate(res['err']):
                if e < 2.0:
                    return i * DT
            return float('inf')
        ta, tb = t2(a), t2(b)
        rows4.append((cn[:6], tg, round(ra, 2), round(rb, 2), round(ta, 1), round(tb, 1)))
        if not (ra > rb and ta <= tb + 0.5):
            bad4.append(rows4[-1])
    record('TC-M04', '快表帧占比提升且到位不劣化',
           '每例 新快表占比>旧 且 新到位时间≤旧+0.5s',
           not bad4, '例数=%d 违例=%d 明细(控制器,目标,新占比,旧占比,新t,旧t)=%s'
           % (len(CROSS), len(bad4), rows4))

    # ---------------- TC-M05 非跨零工况未引入无关回归 ----------------
    bad5, rows5 = [], []
    for cn, tg, fl, st in SAME:
        for seed in (0, 1):
            a = T.loop(FN, AN, cn, tg, fl, st, dur=60.0, seed=seed)
            b = T.loop(FL, AL, cn, tg, fl, st, dur=60.0, seed=seed)
            du = sum(1 for x, y in zip(a['u'], b['u']) if x != y)
            de = a['final_err'] - b['final_err']
            rows5.append((cn[:6], tg, seed, du, round(de, 3)))
            # 抖动(±1.5°)可使快慢分界附近少数帧判定不同; 到位精度不得劣化
            if du > 8 or de > 0.5:
                bad5.append((cn[:6], tg, seed, du, round(de, 3)))
    record('TC-M05', '非跨零工况: 差异仅限抖动边界且到位不劣化',
           '12 组: u 差异帧≤8 且 final_err 增量≤0.5°',
           not bad5, '组数=%d 违例=%d 例=%s' % (len(rows5), len(bad5), rows5[:6]))

    # ---------------- TC-M06 长边表型 oracle ----------------
    # 长边: |e0|>20 且 上游方向与最短路径相反
    LONG = [(P2, 100.0, True, 130.0), (P2, 300.0, False, 20.0),
            (P4, 100.0, True, 130.0), (P4, 300.0, False, 20.0)]
    bad6, n6 = [], 0
    for cn, tg, fl, st in LONG:
        a = T.loop(FN, AN, cn, tg, fl, st, dur=60.0, seed=0)
        if cn != P2:
            continue        # temp/e 仅 P2 记录, 表型反推只对 P2 可做
        # 注: 长边帧的查表输入是 |e_long|(res['e']), 不是最短路径差 res['err'];
        #     两者在长边模式下相差 360°, 用错会使 oracle 本身失真.
        for u, edif, arc, lock, temp in zip(a['u'], a['e'], a['arc'], a['lock'], a['temp']):
            if not lock or temp is None or edif is None:
                continue
            n6 += 1
            e = abs(edif)
            o1 = 0.5 if e < 10.0 else 1.0
            base = abs(temp) / o1
            tf = itp(e, P2_IN, P2_FAST)
            ts = itp(e, P2_IN, P2_SLOW)
            want_fast = e > (1.0 - FRAC) * abs(arc)
            got_fast = abs(base - tf) < abs(base - ts)
            if want_fast != got_fast and abs(tf - ts) > 1.0:
                bad6.append((tg, st, round(e, 2), round(arc, 2), want_fast, got_fast))
    record('TC-M06', '长边工况表型与独立 oracle 一致(P2)',
           '长边帧: 表型 == (|e_long| > 0.35*|arc|); 本次改动不破坏长边行为',
           not bad6 and n6 > 0, '长边帧=%d 违例=%d 例=%s' % (n6, len(bad6), bad6[:3]))

    # ---------------- TC-M07 跨零到位质量 ----------------
    # 物理事实(已实测): |e|<1° 时查表输出 0 且无积分推动 → 尾段 u=0、e 恒定,
    #   即"停在死区哪一点"的静置残差, 本质随轨迹/抖动而异(旧版自身也有 0.876°)。
    #   故不用"单种子逐例不劣化"作判据(那是死区落点运气), 而是:
    #     a) 尾段必须静置(无极限环/持续驱动)  b) 绝对残差≤2.0°
    #     c) 4 种子中位残差不劣于旧版+0.5°      d) 不绕整圈
    #   实测差异透明列出: 3/6 例单种子残差 +0.24~0.35°(巡航更快→过冲略大→停在死区更远处),
    #   4 种子中位数最大差 +0.20°, 均在死区量级。
    bad7, rows7 = [], []
    for case in CROSS:
        cn, tg, fl, st, rec_t, swive, note = case
        na, nb, tail_u, turns = [], [], [], []
        for seed in range(4):
            a = run(FN, AN, case, seed=seed)
            b = run(FL, AL, case, seed=seed)
            na.append(a['final_err'])
            nb.append(b['final_err'])
            tail_u.append(max(abs(x) for x in a['u'][-int(2.0 / DT):]))
            turns.append(a['turns'])
        ma, mb = med(na), med(nb)
        rows7.append((cn[:6], tg, round(ma, 3), round(mb, 3),
                      round(max(tail_u), 1), round(max(turns), 3)))
        if (max(tail_u) > 50.0 or ma > 2.0 or ma > mb + 0.5 or max(turns) >= 1.0):
            bad7.append(rows7[-1])
    record('TC-M07', '跨零到位质量: 尾段静置 + 残差死区量级 + 不绕整圈',
           '每例 尾段2s|u|max≤50 且 4种子中位残差≤2.0° 且 ≤旧中位+0.5° 且 行程<1圈',
           not bad7, '例数=%d 违例=%d 明细(控制器,目标,新中位,旧中位,尾段|u|max,圈数)=%s'
           % (len(CROSS), len(bad7), rows7))

    # ---------------- TC-M08 phase5 门控 ----------------
    bad8 = []
    for boom in (0.0, 11.9, 12.0, 30.0):
        s = P.make_stub(FN, AN)
        s.seqactionmode = 5
        s.swing_clockwise_switch = False
        s.wxref_swing_angle = 30.0
        s.current_angle_swing_ = 350.0
        s.current_velovity_swing_ = 0.0
        s.current_angle_boom_ = boom
        s.record_2_wxref_swing_angle = 30.0
        s.record_2_current_angle_swing_end = 350.0
        s.truck_swive_data_angle = 30.0
        s.wxref_arm_angle = 0.0
        s.current_angle_arm_ = 0.0
        FN[P4](s)
        u = s.u_swing_fused_
        if boom < 12.0:
            if abs(u) > 1e-9:
                bad8.append((boom, u, '应为0'))
        else:
            lim = itp(abs(SHORT(30.0 - 350.0)), P4_SLOW_IN, P4_SLOW)
            if abs(u) > lim + 250.0:
                bad8.append((boom, u, '超慢表上限+积分'))
    record('TC-M08', 'phase5 门控不受影响',
           'boom<12 → u=0; boom≥12 → 走慢表(|u|≤慢表+积分限幅)',
           not bad8, '违例=%s' % bad8)

    # ---------------- TC-M09 非有限值不加速 ----------------
    bad9 = []
    for v in (float('inf'), float('-inf'), float('nan')):
        for cn in (P2, P4):
            s = P.make_stub(FN, AN)
            s.seqactionmode = 4 if cn == P4 else 2
            s.swing_clockwise_switch = False
            s.wxref_swing_angle = v
            s.current_angle_swing_ = 20.0
            s.current_velovity_swing_ = 0.0
            s.current_angle_boom_ = 30.0
            s.record_4_wxref_swing_angle = v
            s.record_2_wxref_swing_angle = v
            s.record_4_current_angle_swing_end = 20.0
            s.record_2_current_angle_swing_end = 20.0
            s.truck_swive_data_angle = 20.0
            s.wxref_arm_angle = 0.0
            s.current_angle_arm_ = 0.0
            try:
                FN[cn](s)
                u = s.u_swing_fused_
                # 非有限输入不得产生"加速": |u| 不超过慢表上限+积分限幅
                if math.isfinite(u) and abs(u) > 700.0 + 250.0:
                    bad9.append((cn, v, u))
            except Exception as ex:
                bad9.append((cn, v, repr(ex)))
    record('TC-M09', 'inf/-inf/nan 不抛异常且不加速',
           '6 组: 无异常; 有限输出时 |u| ≤ 950(慢表上限700+积分250)',
           not bad9, '违例=%s' % bad9)

    # ---------------- TC-M10 实机帧级复现(逐字取自 swing_slow.bag) ----------------
    # 用 bag 里真实的一帧(ref/cur/amend/snap/swive/实机u)直接代入新旧中点公式,
    # 验证"旧公式判定 == 实机表型"(模型保真) 与"新公式给出快表"(修复收益).
    bad10, rows10 = [], []
    # phase2 @t=22.457: ref=267.976 cur=359.816 e=-91.840 u=-600.00 flag=True
    #                   amend=-0.183990 snap(入口amendment)=29.716
    snap2, ref2, e2, amend2, u2 = 29.716, 267.976, -91.840, -0.183990478515625, -600.00
    arc2 = SHORT(ref2 - snap2)
    high2_old = snap2 - (snap2 - ref2) * FRAC
    fast2_old = amend2 > high2_old          # 旧式 e<0 分支
    fast2_new = abs(e2) > (1.0 - FRAC) * abs(arc2)
    slow2 = itp(abs(e2), P2_IN, P2_SLOW)
    fast2 = itp(abs(e2), P2_IN, P2_FAST)
    ok10a = (not fast2_old) and abs(abs(u2) - slow2) < 1.0 and fast2_new
    rows10.append(('P2', round(high2_old, 2), fast2_old, fast2_new,
                   round(slow2, 1), round(fast2, 1), abs(u2)))
    if not ok10a:
        bad10.append(rows10[-1])
    # phase4 @t=44.364: ref=29.473 cur=342.506 e=+46.967 u=552.19 flag=False
    #                   amend=342.506 snap4=320.526 swive_raw=379.473(入口%360→19.473)
    snap4, ref4, e4, amend4, u4, swive4 = (320.526, 29.473, 46.967,
                                          342.5060119628906, 552.19, 379.4731750488281 % 360.0)
    arc4 = SHORT(ref4 - snap4)
    comp4 = max(ref4, swive4)               # 旧式 e>0 分支取 max
    pct4_old = itp(abs(snap4 - comp4), PCT_IN, PCT_OUT)
    high4_old = snap4 + (comp4 - snap4) * pct4_old
    fast4_old = amend4 < high4_old
    pct4_new = itp(abs(arc4), PCT_IN, PCT_OUT)
    fast4_new = abs(e4) > (1.0 - pct4_new) * abs(arc4)
    slow4 = itp(abs(e4), P4_SLOW_IN, P4_SLOW)
    fast4 = itp(abs(e4), P2_IN, P4_FAST)
    ok10b = (not fast4_old) and abs(abs(u4) - slow4) < 1.0 and fast4_new
    rows10.append(('P4', round(high4_old, 2), fast4_old, fast4_new,
                   round(slow4, 1), round(fast4, 1), abs(u4)))
    if not ok10b:
        bad10.append(rows10[-1])
    record('TC-M10', '实机帧级复现: 旧公式判定==实机表型, 新公式转快表',
           '两帧: 旧式判慢 且 慢表值==实机|u|(±1) 且 新式判快',
           not bad10, '明细(控制器,旧中点,旧判快,新判快,慢表,快表,实机|u|)=%s' % rows10)

    # ---------------- 汇总 ----------------
    npass = sum(1 for r in RESULTS if r[2])
    print('-' * 100)
    print('批III 合计: %d/%d PASS' % (npass, len(RESULTS)))
    for r in RESULTS:
        if not r[2]:
            print('  FAIL 明细: %s %s | %s' % (r[0], r[1], r[3]))
    print('=' * 100)
    return 0 if npass == len(RESULTS) else 1


if __name__ == '__main__':
    sys.exit(main())