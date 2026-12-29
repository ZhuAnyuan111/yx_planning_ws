#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[历史资产 / 已移出验收门禁] 批I 改后代码风险探针(独立于验收套件, 专找"相比原版的新风险").

失效原因(代码事实): R1/R2/R3/R8/R9/R10 均针对 S1 swing_error_with_intent 的五键判据,
  该函数已被批II swing_error_by_direction 取代 → 引用处对 live 必 KeyError.
  本文件保留作批I 的历史证据, **不删除、不参与当前门禁**.
  如需运行: PROBE_NODE_SRC=<S1 中间态副本> python3 risk_probe_batchI.py
当前风险探针请改用: risk_probe_batchII.py (R1~R10, 已含批II R1 阈值同源缺陷的发现与修正).

以下为批I 当时的原始说明(未改动, 仅存档):
批I 改后代码风险探针(独立于验收套件, 专找"相比原版的新风险").

用法: python3 risk_probe_batchI.py

风险项(均由代码事实推导, 实测判定是否真实成立):
  R1 P2 抖动伪越界: ref_swing_angle = wxref + randomnumber()(±1.5). 键1 用含抖动的 ref 判越界,
     故 wxref∈[0,360) 的正常目标可能被抖动推出边界 → 伪造长边意图证据 → 正常工况方向翻转.
  R2 极端参考值阻塞: S1 用 while ±360 循环归一化(原版 angle_diff2normal_area 用 % 为 O(1)).
     wxref 仅单步归一化(>540/<-180), 无范围钳制 → 极大值迭代次数爆炸 / inf 死循环.
  R3 phase5 第5键退化: run() 在 phase5 每帧置 calculate_swing_speed_fast_slow_4=0
     → entry 每帧=当前 amendment → total≈d → |d|<=|total| 恒真 → 键5 失效(退化为四键).
  R4 快照陈旧: 阶段中途换目标时 entry 仍为阶段入口 → 键5 可能抑制合法长边(保守)或误放行.
  R5 S3 域外 cur: cur<0 / cur>=360 / cur 极大时闭式复刻与旧守卫是否仍逐点等价.
  R6 死属性与诊断: 全工作区复查 record_*_wxref_swing_angle_end 读者 / 诊断四字段语义.
  --- 以下为"加固本身是否引入新风险"的复审项 ---
  R7 实时性: 守卫后 while 迭代是否有界, 最坏单次耗时是否远小于控制周期 0.1s.
  R8 allow_long 同源性: 实参 self.seqactionmode != 5 是否与 P4 内部计数器重置分支(==5)
     同一属性且互补(无时滞); phase5 全几何网格 u 是否与旧版全等.
  R9 签名兼容: ref_raw 升为必需参后, 全工作区调用点是否仅 live 2 处且实参齐备.
  R10 越界域 |d|≈180 边界的抖动敏感性: 键2 用含抖动 ref 的 d, 抖动±1.5 可能跨 180 阈值
     → NEW 的噪声致符号翻转不得多于 OLD(不得新增抖振敏感性).

本探针为永久独立审查资产: 首轮实测坐实 R1/R2/R3(当时验收套件 11/11 全绿仍漏),
  节点已最小加固(键1 改用 ref_raw / isfinite+3600 守卫 / allow_long=False for phase5);
  加固后本探针预期 R1-R6 全部"无风险", 任何一项转为"风险成立"即为回归.
"""
import ast
import math
import random
import signal
import sys

import probe_swing_infinite_rotation as P

OLD = '/home/zhuay/yx_planning_ws/src/action_fused_pyws/backup/action_fused_node_pre_batchI_20261124.py'
BASE = './baseline/action_fused_node_prefix.py'
NEW = P.NODE_SRC
P2 = 'SWingfeedforwardpdcontroller'
P4 = 'dzh_add_4_swing_state_contorll_function'
RESULTS = []


def record(rid, name, expect, ok, actual):
    RESULTS.append((rid, ok))
    print('[%s] %s %s | 预期: %s | 实测: %s'
          % ('风险成立' if not ok else '无风险', rid, name, expect, actual))


def build(path):
    funcs, ns, nodes = P.extract_controller_funcs(path)
    uf, _, un = P.extract_funcs(P.UTIL_SRC, ['angle_diff2normal_area'])
    funcs.update(uf)
    nodes.update(un)
    ns['angle_diff2normal_area'] = uf['angle_diff2normal_area']
    for fn in funcs.values():
        fn.__globals__.update(ns)
    return funcs, ns, nodes, P.collect_self_attrs(nodes)


FO, NSO, NO, AO = build(OLD)
FN, NSN, NN, AN = build(NEW)


def stub(funcs, attrs, phase, wxref, cur, flag, counter=0, rec_s=None, rec_t=None):
    s = P.make_stub(funcs, attrs)
    s.swing_clockwise_switch = flag
    s.wxref_swing_angle = wxref
    s.ref_swing_angle = wxref
    s.record_4_wxref_swing_angle = wxref if rec_t is None else rec_t
    s.record_2_wxref_swing_angle = wxref if rec_t is None else rec_t
    s.record_4_current_angle_swing_end = cur if rec_s is None else rec_s
    s.record_2_current_angle_swing_end = cur if rec_s is None else rec_s
    s.truck_swive_data_angle = wxref % 360.0
    s.current_angle_swing_ = cur
    s.current_velovity_swing_ = 0.0
    s.current_angle_boom_ = 30.0
    s.current_angle_arm_ = 0.0
    s.wxref_arm_angle = 0.0
    s.seqactionmode = phase
    s.calculate_swing_speed_fast_slow_ = counter
    s.calculate_swing_speed_fast_slow_4 = counter
    return s


def step(funcs, attrs, phase, wxref, cur, flag, seed, counter=0, rec_s=None):
    s = stub(funcs, attrs, phase, wxref, cur, flag, counter, rec_s)
    random.seed(seed)
    (funcs[P2] if phase == 2 else funcs[P4])(s)
    return s


def same(a, b):
    """nan 视为相等(原版 % 遇 nan 亦返回 nan, 行为保真)."""
    if isinstance(a, float) and isinstance(b, float) and math.isnan(a) and math.isnan(b):
        return True
    return a == b


def main():
    # ---------------- R1 P2 抖动伪越界 ----------------
    flips, diffs, udiffs, cases = [], [], [], 0
    for wx in (359.0, 359.5, 359.9, 358.6, 0.0, 0.1, 0.5, 1.0, 1.4):
        for cur in (100.0, 150.0, 180.0, 200.0, 250.0, 300.0):
            for flag in (False, True):
                for seed in range(12):
                    cases += 1
                    so = step(FO, AO, 2, wx, cur, flag, seed)
                    sn = step(FN, AN, 2, wx, cur, flag, seed)
                    eo, en = so.dif_swing_angleadd, sn.dif_swing_angleadd
                    if eo != en:
                        diffs.append((wx, cur, flag, seed, eo, en))
                        if (eo > 0) != (en > 0):
                            flips.append((wx, cur, flag, seed, round(eo, 2), round(en, 2),
                                          round(sn.ref_swing_angle, 3)))
                    if so.u_swing_fused_ != sn.u_swing_fused_:
                        udiffs.append((wx, cur, flag, seed,
                                       so.u_swing_fused_, sn.u_swing_fused_))
    record('R1', 'P2 抖动把卷绕 wxref 推出[0,360)→伪造长边意图',
           '正常工况(wxref∈[0,360)) dif/u 与旧版逐位一致, 无符号翻转',
           not diffs and not udiffs,
           '扫描=%d 幅值差=%d 符号翻转=%d u差=%d 例=%s'
           % (cases, len(diffs), len(flips), len(udiffs), flips[:4]))

    # ---------------- R2 极端参考值阻塞 ----------------
    class TO(Exception):
        pass

    def _alarm(sig, frm):
        raise TO()

    signal.signal(signal.SIGALRM, _alarm)
    f = FN['swing_error_with_intent']
    ad = FN['angle_diff2normal_area']
    slow, mism2 = [], []
    for ref in (1e6, 1e9, 1e12, 3601.0, -3601.0,
                float('inf'), float('-inf'), float('nan')):
        want = ad((ref % 360.0) - (100.0 % 360.0))   # 原版 O(1) 基准
        signal.alarm(2)
        try:
            r = f(ref, 100.0, False, 100.0, ref)
            signal.alarm(0)
            slow.append((ref, 'returned %s' % r))
            if not same(r, want):
                mism2.append((ref, want, r))
        except TO:
            signal.alarm(0)
            slow.append((ref, 'BLOCKED >2s'))
        except Exception as e:
            signal.alarm(0)
            slow.append((ref, '%s: %s' % (type(e).__name__, e)))
    blocked = [x for x in slow if 'BLOCKED' in x[1]]
    record('R2', 'S1 while±360 归一化遇极端/非有限参考值',
           '不阻塞且与原版 angle_diff2normal_area 同值(nan 双 nan 视为相等)',
           not blocked and not mism2,
           '阻塞=%d 不符=%d 结果=%s' % (len(blocked), len(mism2), slow))

    # ---------------- R3 phase5 第5键退化 ----------------
    # run() 在 phase5 每帧置 counter_4=0 → entry 每帧=amendment(当前cur别名) → 键5 恒真;
    # 加固后 live 传 allow_long=(seqactionmode!=5) → phase5 一律短边, 应与旧版 u 逐位全等.
    rows, bad3 = [], []
    for cur in (55.172, 60.0, 80.0, 30.0):
        so = stub(FO, AO, 5, 394.726, cur, False, counter=0, rec_s=287.81)
        sn = stub(FN, AN, 5, 394.726, cur, False, counter=0, rec_s=287.81)
        random.seed(0)
        FO[P4](so)
        random.seed(0)
        FN[P4](sn)
        uo, un = so.u_swing_fused_, sn.u_swing_fused_
        entry_now = sn.amendment_current_angle_swing
        e_p4 = f(394.726, cur, False, 287.81, 394.726)          # phase4: 键5 生效→短边回收
        e_p5 = f(394.726, cur, False, entry_now, 394.726, False)  # phase5: 禁长边
        e_short = ad((394.726 % 360.0) - (cur % 360.0))
        rows.append('cur=%.2f entry_now=%.2f p4键5=%.2f p5=%.2f 短边=%.2f u旧=%.2f u新=%.2f'
                    % (cur, entry_now, e_p4, e_p5, e_short, uo, un))
        if uo != un or e_p5 != e_short:
            bad3.append((cur, uo, un, e_p5, e_short))
    record('R3', 'phase5 每帧重置计数器→entry=当前cur→键5 恒真',
           'phase5 实际 u 与旧版逐位全等, 且 helper 返回短边(allow_long=False)',
           not bad3, '违例=%d 明细=%s' % (len(bad3), rows))

    # ---------------- R4 快照陈旧(阶段中途换目标) ----------------
    rows = []
    bad4 = []
    for st, cur, ref2, flag in ((100.0, 200.0, 420.0, False), (100.0, 350.0, -220.0, True),
                                (287.81, 300.0, 394.726, False), (0.0, 170.0, 420.0, False)):
        e_stale = f(ref2, cur, flag, st, ref2)     # entry=阶段入口(陈旧)
        e_fresh = f(ref2, cur, flag, cur, ref2)    # entry=当前角(若快照每帧重写)
        short = P.shortest((ref2 % 360.0) - (cur % 360.0))
        rows.append('st=%.0f cur=%.0f ref=%.0f: 陈旧entry=%.2f 当前entry=%.2f 短边=%.2f'
                    % (st, cur, ref2, e_stale, e_fresh, short))
        # 风险判据: 陈旧 entry 放行长边, 但剩余弧长已超"从当前角出发的意图弧长" → 整圈命令
        if abs(e_stale) > 180.0 and abs(e_stale) > abs(short) + 180.0:
            bad4.append((st, cur, ref2, e_stale, short))
    record('R4', '阶段中途换目标→entry 陈旧→键5 误放行整圈',
           '不出现"长边幅值 > 短边+180"的整圈命令',
           not bad4, '违例=%d 明细=%s' % (len(bad4), rows))

    # ---------------- R5 S3 域外 cur 逐点等价 ----------------
    SENT = -9999.0
    curs = [-720.0, -360.0, -10.0, -0.0, 0.0, 180.0, 360.0, 361.0, 720.0, 1000.0]
    refs = [-720.0, -400.0, -30.0, 0.0, 100.0, 300.0, 400.0, 500.0, 720.0, 1000.0]
    recs = [-10.0, 0.0, 90.0, 180.0, 270.0, 359.0, 360.0, 400.0]
    mism, gapn, total = [], 0, 0
    for phase in (2, 4):
        for flag in (False, True):
            for cur in curs:
                for rr in refs:
                    for rec in recs:
                        total += 1
                        so = stub(FO, AO, phase, rr, cur, flag, rec_s=rec)
                        sn = stub(FN, AN, phase, rr, cur, flag, rec_s=rec)
                        so.amendment_current_angle_swing = SENT
                        sn.amendment_current_angle_swing = SENT
                        random.seed(0)
                        (FO[P2] if phase == 2 else FO[P4])(so)
                        random.seed(0)
                        (FN[P2] if phase == 2 else FN[P4])(sn)
                        ao, an = so.amendment_current_angle_swing, sn.amendment_current_angle_swing
                        if ao == SENT and an == cur:
                            gapn += 1          # 旧版漏赋值缝隙(预期修复)
                        elif ao != an:
                            mism.append((phase, flag, cur, rr, rec, ao, an))
    record('R5', 'S3 闭式复刻在域外 cur(<0 / >=360 / 极大)',
           '非缝隙点逐位等价(缝隙点旧=残值/新=cur)',
           not mism, '点数=%d 不符=%d 缝隙=%d 例=%s' % (total, len(mism), gapn, mism[:4]))

    # ---------------- R6 死属性读者 / 诊断语义(全工作区) ----------------
    import os
    import subprocess
    dead = ('record_4_wxref_swing_angle_end', 'record_2_wxref_swing_angle_end')
    root = '/home/zhuay/yx_planning_ws/src'
    readers = []
    for dp, dn, fn in os.walk(root):
        dn[:] = [d for d in dn if d not in ('__pycache__', '.git', 'backup', 'baseline')]
        for nm in fn:
            if not nm.endswith('.py'):
                continue
            p = os.path.join(dp, nm)
            try:
                txt = open(p, encoding='utf-8', errors='ignore').read()
            except OSError:
                continue
            for d in dead:
                if d in txt and 'action_fused_node.py' not in nm:
                    readers.append((p, d))
    tree_n = ast.parse(open(NEW, encoding='utf-8').read())
    tree_o = ast.parse(open(OLD, encoding='utf-8').read())

    def diag(tree):
        d = {}
        for n in ast.walk(tree):
            if (isinstance(n, ast.Assign) and len(n.targets) == 1
                    and isinstance(n.targets[0], ast.Attribute)
                    and isinstance(n.targets[0].value, ast.Name)
                    and n.targets[0].value.id == 'test_u_fused_msg'):
                d[n.targets[0].attr] = ast.dump(n.value)
        return d

    loads = [n.attr for n in ast.walk(tree_n)
             if isinstance(n, ast.Attribute) and isinstance(n.ctx, ast.Load) and n.attr in dead]
    ok6 = (not readers) and (not loads) and diag(tree_n) == diag(tree_o) and len(diag(tree_n)) == 4
    record('R6', '死属性跨文件读者 / 诊断四字段语义',
           '全工作区无其他读者; 本文件无 Load; 诊断四字段与旧版 AST 全等',
           ok6, '跨文件读者=%s 本文件Load=%s 诊断一致=%s'
           % (readers or '无', loads or '无', diag(tree_n) == diag(tree_o)))

    # ---------------- R7 加固后实时性(最坏耗时)与迭代上界 ----------------
    import time
    vals = [-3601.0, -3600.0, -3599.9, -720.0, -540.0, -360.0, -180.0, -0.0, 0.0,
            180.0, 359.9, 360.0, 540.0, 720.0, 3599.9, 3600.0, 3600.1, 1e6, 1e12,
            float('inf'), float('nan')]
    worst, worst_case, n7, over = 0.0, None, 0, []
    for rr in vals:
        for cu in (0.0, 100.0, 180.0, 359.9):
            for en in (0.0, 100.0, 287.81, 720.0):
                for fl in (False, True):
                    n7 += 1
                    t0 = time.perf_counter()
                    f(rr, cu, fl, en, rr)
                    dt = time.perf_counter() - t0
                    if dt > worst:
                        worst, worst_case = dt, (rr, cu, en, fl)
                    if dt > 0.001:
                        over.append((rr, cu, en, dt))
    # 静态上界: 守卫后 |ref|,|cur| <= 3600 → |d| <= 7200 → while ±360 最多 20 次迭代
    record('R7', '加固后 helper 最坏单次耗时(控制周期 0.1s)',
           '无 >1ms 样本(周期 1%); while 迭代静态上界 20 次',
           not over, '样本=%d 最坏=%.6fs(%.4fms) 例=%s >1ms=%d'
           % (n7, worst, worst * 1000.0, worst_case, len(over)))

    # ---------------- R8 allow_long 与 phase5 分支同源 + phase5 网格全等 ----------------
    tree_n8 = ast.parse(open(NEW, encoding='utf-8').read())
    p4n = next(n for n in ast.walk(tree_n8)
               if isinstance(n, ast.FunctionDef) and n.name == P4)   # 类内方法, 需 walk
    calls8 = [n for n in ast.walk(p4n) if isinstance(n, ast.Call)
              and isinstance(n.func, ast.Name) and n.func.id == 'swing_error_with_intent']
    al = calls8[0].args[5] if calls8 and len(calls8[0].args) >= 6 else None
    want_ne = ast.dump(ast.parse('self.seqactionmode != 5', mode='eval').body)
    want_eq = ast.dump(ast.parse('self.seqactionmode == 5', mode='eval').body)
    reset_conds = [ast.dump(n.test) for n in ast.walk(p4n) if isinstance(n, ast.If)]
    same_src = (len(calls8) == 1 and al is not None
                and ast.dump(al) == want_ne and want_eq in reset_conds)
    SENT8 = -9999.0
    bad8, gap8, n8 = [], 0, 0
    for rr in (-220.0, -30.0, 0.0, 100.0, 359.0, 394.726, 420.0, 540.0):
        for cu in (0.0, 30.0, 55.172, 100.0, 180.0, 300.0, 359.9):
            for fl in (False, True):
                n8 += 1
                so = stub(FO, AO, 5, rr, cu, fl, counter=0, rec_s=287.81)
                sn = stub(FN, AN, 5, rr, cu, fl, counter=0, rec_s=287.81)
                so.amendment_current_angle_swing = SENT8
                sn.amendment_current_angle_swing = SENT8
                random.seed(0)
                FO[P4](so)
                random.seed(0)
                FN[P4](sn)
                if (so.amendment_current_angle_swing == SENT8
                        and sn.amendment_current_angle_swing != SENT8):
                    gap8 += 1      # 旧版漏赋值缝隙(预期修复), 不属 R8 判据
                    continue
                if so.u_swing_fused_ != sn.u_swing_fused_:
                    bad8.append((rr, cu, fl, so.u_swing_fused_, sn.u_swing_fused_))
    record('R8', 'allow_long 与 phase5 计数器重置分支同源 + phase5 网格 u 全等',
           '实参恰为 self.seqactionmode != 5(与内部 ==5 互补, 同一属性无时滞); phase5 u 全等',
           same_src and not bad8,
           '静态同源=%s 调用点=%d 网格=%d 缝隙=%d u差=%d 例=%s'
           % (same_src, len(calls8), n8, gap8, len(bad8), bad8[:4]))

    # ---------------- R9 新签名调用点兼容性(全工作区) ----------------
    callers = []
    for dp, dn, fnames in os.walk('/home/zhuay/yx_planning_ws'):
        dn[:] = [d for d in dn if d not in ('__pycache__', '.git', 'build', 'devel',
                                            'backup', 'baseline')]
        for nm in fnames:
            if not nm.endswith('.py'):
                continue
            p = os.path.join(dp, nm)
            try:
                t = ast.parse(open(p, encoding='utf-8', errors='ignore').read())
            except (OSError, SyntaxError, ValueError):
                continue
            for n in ast.walk(t):
                if (isinstance(n, ast.Call) and isinstance(n.func, ast.Name)
                        and n.func.id == 'swing_error_with_intent'):
                    callers.append((p, len(n.args), len(n.keywords)))
    sign = next(n for n in ast.walk(tree_n8)
                if isinstance(n, ast.FunctionDef) and n.name == 'swing_error_with_intent')
    ok9 = (len(callers) == 2 and all(c[0] == NEW for c in callers)
           and sorted(c[1] for c in callers) == [5, 6]
           and len(sign.args.args) == 6 and len(sign.args.defaults) == 1)
    record('R9', 'ref_raw 升为必需参后的调用点兼容性',
           '全工作区仅 live 2 处调用且实参 5/6 个; 形参 6 默认 1; 无外部调用者被破坏',
           ok9, '调用点=%s 形参=%d 默认=%d'
           % ([(os.path.basename(c[0]), c[1], c[2]) for c in callers],
              len(sign.args.args), len(sign.args.defaults)))

    # ---------------- R10 越界域 |d|≈180 边界的抖动敏感性 ----------------
    # 键1 已用 ref_raw 排除正常域; 但越界 wxref 的键2 仍用含抖动 ref 的 d,
    # |d|≈180 时 ±1.5 抖动可跨阈值 → 比 OLD/NEW 相邻种子符号翻转数(噪声敏感性代理).
    flip_o = flip_n = n10 = 0
    ex10 = []
    for wx in (360.0, 380.0, 420.0, 540.0, -0.0, -30.0, -180.0, -220.0):
        for cu in (0.0, 60.0, 180.0, 240.0, 300.0, 359.0):
            for fl in (False, True):
                n10 += 1
                eo = [step(FO, AO, 2, wx, cu, fl, sd).dif_swing_angleadd for sd in range(12)]
                en = [step(FN, AN, 2, wx, cu, fl, sd).dif_swing_angleadd for sd in range(12)]
                fo = sum(1 for a, b in zip(eo, eo[1:]) if (a > 0) != (b > 0))
                fnn = sum(1 for a, b in zip(en, en[1:]) if (a > 0) != (b > 0))
                flip_o += fo
                flip_n += fnn
                if fnn > fo:
                    ex10.append((wx, cu, fl, fo, fnn))
    record('R10', '越界域 |d|≈180 边界的抖动敏感性(键2 用含抖动 d)',
           'NEW 噪声致符号翻转总数 <= OLD, 且无单几何翻转数超 OLD',
           flip_n <= flip_o and not ex10,
           '几何=%d×12种子 翻转 OLD=%d NEW=%d 新增敏感几何=%d 例=%s'
           % (n10, flip_o, flip_n, len(ex10), ex10[:4]))

    nrisk = sum(1 for _, ok in RESULTS if not ok)
    print('-' * 110)
    print('风险探针合计: %d 项, 其中成立(需处置)=%d' % (len(RESULTS), nrisk))
    print('=' * 110)
    return 0 if nrisk == 0 else 1


if __name__ == '__main__':
    sys.exit(main())