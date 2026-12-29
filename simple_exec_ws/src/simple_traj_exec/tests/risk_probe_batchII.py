#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""批II 风险探针 —— 由代码事实推导风险项, 逐项实测判定是否真实成立.

风险项(新语义: 上游方向 flag 作意图证据 + 20° 一次性锁存 + 入口 %360 归一化):
  R1  P2 ±1.5 抖动在 20° 起始边界伪造/抹除长边意图(批I R1 同类)
  R2  极端/非有限参考值阻塞或异常(新实现为 O(1) %360, 无 while 循环)
  R3  phase5 锁存退化(计数器每帧重置) → allow_long 必须与门控同源
  R4  锁存跨阶段泄漏(run() 各重置点未清锁存) → 计数器归零必触发 restart
  R5  20° 边界命令不连续/反复翻向(起始判定落在阈值附近)
  R6  长边 |e|~340 对积分/限幅/O2刹车/O3锁存的影响(发散、到位不动、爬行)
  R7  helper 最坏单次耗时(控制周期 0.1s)
  R8  目标跳变阈值 10° 敏感性: 连续轨迹微变不得重判, 真跳变必须重判
  R9  调用点契约/旧函数残留(签名滞后 → TypeError)
  R10 长边快慢分界是否落在 35% 行程处(中点公式修正的正确性)

用法: python3 risk_probe_batchII.py   (全部"风险不成立" exit 0)
"""
import ast
import math
import os
import signal
import sys
import time

import probe_swing_infinite_rotation as P
import test_swing_batchII as T

NEW = T.NEW
P2, P4 = T.P2, T.P4
HELPER = T.HELPER
F, FN, AN = T.F, T.FN, T.AN
TREE = T.TREE
RESULTS = []


def record(rid, name, expect, ok, actual):
    RESULTS.append((rid, name, expect, ok, actual))
    print('[%s] %s %s | 期望: %s | 实测: %s'
          % ('无风险' if ok else '风险成立', rid, name, expect, actual))


def main():
    # ---------------- R1 抖动在 20° 起始边界的免疫性 ----------------
    bad1, n1 = [], 0
    for e0 in (18.0, 19.0, 19.9, 20.0, 20.1, 21.0, 22.0):
        tg = 100.0 + e0
        want_long = e0 > 20.0
        for seed in range(5):
            n1 += 1
            r = T.loop(FN, AN, P2, tg, True, 100.0, dur=40.0, seed=seed)
            if bool(r['lock_frames'] > 0) != want_long:
                bad1.append((e0, seed, want_long, r['lock_frames']))
    record('R1', 'P2 ±1.5 抖动在 20° 起始边界伪造/抹除长边意图',
           '35 组(7边界×5种子): 长边成立与否只由 ref_raw 的 |e0|>20 决定, 与种子无关',
           not bad1, '组数=%d 违例=%d 例=%s' % (n1, len(bad1), bad1[:4]))

    # ---------------- R2 极端/非有限值阻塞 ----------------
    class TO(Exception):
        pass

    def _alrm(sig, frm):
        raise TO()

    prev_h = signal.signal(signal.SIGALRM, _alrm)
    blocked, bad2, n2 = [], [], 0
    for rr in (1e6, 1e9, 1e12, -1e12, 3601.0, -3601.0, 540.0, 720.0,
               float('inf'), float('-inf'), float('nan')):
        for cu in (0.0, 100.0, 359.9, float('inf'), float('nan')):
            n2 += 1
            signal.alarm(2)
            try:
                g = F(rr, cu, True, rr, -330.0, True, True, False, False)
                signal.alarm(0)
                if not math.isfinite(rr) or not math.isfinite(cu):
                    if g[1] is not False:
                        bad2.append((rr, cu, '非有限未回退', g))
            except TO:
                signal.alarm(0)
                blocked.append((rr, cu, 'BLOCKED'))
            except Exception as ex:
                signal.alarm(0)
                blocked.append((rr, cu, type(ex).__name__))
    signal.signal(signal.SIGALRM, prev_h)
    record('R2', '极端/非有限参考值阻塞或异常',
           '55 组无阻塞无异常; 非有限一律回退最短且解除锁存; 实现为 O(1) %360(无 while)',
           not blocked and not bad2,
           '组数=%d 阻塞=%d 违例=%d 例=%s' % (n2, len(blocked), len(bad2), (blocked + bad2)[:3]))

    # ---------------- R3 phase5 门控同源 ----------------
    p4n = next(n for n in ast.walk(TREE)
               if isinstance(n, ast.FunctionDef) and n.name == P4)
    calls = [n for n in ast.walk(p4n) if isinstance(n, ast.Call)
             and isinstance(n.func, ast.Name) and n.func.id == HELPER]
    al = calls[0].args[9] if calls and len(calls[0].args) >= 10 else None
    want_ne = ast.dump(ast.parse('self.seqactionmode != 5', mode='eval').body)
    want_eq = ast.dump(ast.parse('self.seqactionmode == 5', mode='eval').body)
    reset_conds = [ast.dump(n.test) for n in ast.walk(p4n) if isinstance(n, ast.If)]
    same_src = (len(calls) == 1 and al is not None
                and ast.dump(al) == want_ne and want_eq in reset_conds)
    bad3, n3 = [], 0
    for rr in (0.0, 30.0, 100.0, 130.0, 359.0):
        for cu in (0.0, 55.0, 100.0, 180.0, 300.0):
            for fl in (False, True):
                n3 += 1
                want = T.SHORT((rr % 360.0) - (cu % 360.0))
                g = F(rr, cu, fl, rr, -330.0, True, True, False, False, False)
                if not T.trio_eq(g, (want, False, want)):
                    bad3.append((rr, cu, fl, g))
    record('R3', 'phase5 锁存退化(计数器每帧重置)',
           'allow_long 实参 AST == seqactionmode!=5 且门控 ==5 存在; 50 组 phase5 网格恒最短',
           same_src and not bad3, '同源=%s 网格=%d 违例=%d' % (same_src, n3, len(bad3)))

    # ---------------- R4 锁存跨阶段泄漏 ----------------
    run_n = next(n for n in ast.walk(TREE)
                 if isinstance(n, ast.FunctionDef) and n.name == 'run')
    resets = []
    for n in ast.walk(run_n):
        if (isinstance(n, ast.Assign) and isinstance(n.value, ast.Constant)
                and n.value.value == 0):
            for tg in n.targets:
                if (isinstance(tg, ast.Attribute)
                        and tg.attr in ('calculate_swing_speed_fast_slow_',
                                        'calculate_swing_speed_fast_slow_4')):
                    resets.append((n.lineno, tg.attr))
    bad4 = []
    for ph in (2, 4):
        for stale_lock, stale_arc, fl, want_lock, want_arc in (
                (True, -330.0, False, False, 30.0),
                (False, 30.0, True, True, -330.0)):
            _, lk, ac, _ = T.step(FN, AN, ph, 130.0, fl, 100.0, counter=0,
                                  lock=stale_lock, arc=stale_arc, prev=130.0)
            if bool(lk) != want_lock or abs(ac - want_arc) > 1e-9:
                bad4.append((ph, stale_lock, fl, lk, ac))
    record('R4', '锁存跨阶段泄漏(run() 重置点未清锁存)',
           'run() 计数器归零点全部枚举; 计数器=0 时无论遗留锁存为何值都重判(P2/P4 各2例)',
           len(resets) >= 4 and not bad4,
           '重置点=%s 行为违例=%d 例=%s' % (resets, len(bad4), bad4[:3]))

    # ---------------- R5 20° 边界命令连续性/翻向 ----------------
    bad5, det5 = [], []
    for e0 in (19.0, 19.5, 20.0, 20.5, 21.0):
        r = T.loop(FN, AN, P2, 100.0 + e0, True, 100.0, dur=80.0)
        u = r['u']
        flips = sum(1 for i in range(1, len(u)) if (u[i] > 0) != (u[i - 1] > 0))
        tail_flips = sum(1 for i in range(len(u) - 200, len(u))
                         if i > 0 and (u[i] > 0) != (u[i - 1] > 0))
        jumps = max(abs(u[i] - u[i - 1]) for i in range(1, len(u)))
        det5.append('e0=%.1f 圈=%.3f 末差=%.2f 全程翻向=%d 末段翻向=%d 最大单帧Δu=%.0f'
                    % (e0, r['turns'], r['final_err'], flips, tail_flips, jumps))
        if r['turns'] > 1.05 or r['final_err'] > 2.0 or tail_flips > 20:
            bad5.append(det5[-1])
    record('R5', '20° 起始边界命令不连续/反复翻向',
           '5 组边界几何: 行程<=1.05圈, 末误差<2°, 末段(20s)符号翻转<=20 次',
           not bad5, '违例=%d | %s' % (len(bad5), ' ; '.join(det5)))

    # ---------------- R6 长边 |e|~340 对积分/限幅/刹车/锁存的影响 ----------------
    bad6, det6 = [], []
    for cn, tg, fl, st in ((P2, 130.0, True, 100.0), (P2, 30.0, True, 300.0),
                           (P4, 130.0, True, 100.0), (P4, 10.0, True, 340.0)):
        r = T.loop(FN, AN, cn, tg, fl, st, dur=250.0)
        mu = max(abs(x) for x in r['u'])
        tail_u = sum(abs(x) for x in r['u'][-100:]) / 100.0
        det6.append('%s %.0f→%.0f 圈=%.3f 末差=%.2f max|u|=%.0f 末段平均|u|=%.1f'
                    % ('P2' if cn == P2 else 'P4', st, tg, r['turns'],
                       r['final_err'], mu, tail_u))
        if (r['turns'] > 1.05 or r['final_err'] > 1.5 or mu > 2100.0
                or tail_u > 200.0 or r['lock_frames'] == 0):
            bad6.append(det6[-1])
    record('R6', '长边 |e|~340 致积分绕满/限幅失效/到位爬行',
           '4 组长边闭环: <=1.05圈, 末差<1.5°, |u|<=2100(结构上界), 末段平均|u|<200(到位保持)',
           not bad6, '违例=%d | %s' % (len(bad6), ' ; '.join(det6)))

    # ---------------- R7 helper 最坏耗时 ----------------
    worst, worst_case, n7, over = 0.0, None, 0, []
    for rr in (0.0, 20.0, 100.0, 130.0, 359.9, 540.0, 1e12):
        for cu in (0.0, 55.0, 100.0, 180.0, 300.0, 359.9):
            for fl in (False, True):
                for lk in (False, True):
                    for rs in (False, True):
                        n7 += 1
                        t0 = time.perf_counter()
                        F(rr, cu, fl, rr, -330.0, lk, rs, False, False)
                        dt = time.perf_counter() - t0
                        if dt > worst:
                            worst, worst_case = dt, (rr, cu, fl, lk, rs)
                        if dt > 0.001:
                            over.append((rr, cu, dt))
    record('R7', 'helper 最坏单次耗时(控制周期 0.1s)',
           '无 >1ms 样本(周期 1%); 实现无循环, 静态 O(1)',
           not over, '样本=%d 最坏=%.6fs(%.4fms) 例=%s >1ms=%d'
           % (n7, worst, worst * 1000.0, worst_case, len(over)))

    # ---------------- R8 目标跳变阈值敏感性 ----------------
    bad8 = []
    # 连续轨迹: 每帧 +0.5°(共 60 帧, 累计 30°) → 不得重判, arc 恒定, 锁存保持
    lock, arc, prev, cur, term = True, -330.0, 130.0, 100.0, False
    for k in range(1, 61):
        ref = 130.0 + 0.5 * k
        cur = (100.0 - 4.0 * k) % 360.0
        e, lock, arc, term = F(ref, cur, True, ref, arc, lock,
                         abs(T.SHORT(ref - prev)) > 10.0, term, False)
        prev = ref
        if abs(arc - (-330.0)) > 1e-9:
            bad8.append(('连续微变被重判', k, arc))
            break
    # 阈值附近: 9.9° 不重判 / 10.1° 重判
    for jump, want_re in ((9.9, False), (10.1, True)):
        ref = 130.0 + jump
        rs = abs(T.SHORT(ref - 130.0)) > 10.0
        if rs != want_re:
            bad8.append(('阈值判定', jump, rs))
        _, lk, ac, _ = T.step(FN, AN, 4, ref, True, 96.0, counter=5,
                              lock=True, arc=-330.0, prev=130.0)
        if want_re and abs(ac - (T.SHORT(ref - 96.0) - 360.0)) > 1e-9:
            bad8.append(('跳变未重判', jump, ac))
        if (not want_re) and abs(ac - (-330.0)) > 1e-9:
            bad8.append(('微变误重判', jump, ac))
    record('R8', '目标跳变阈值 10° 敏感性(连续轨迹锁存失效 / 真跳变不重判)',
           '60 帧每帧+0.5°(累计30°) arc 恒=-330; 9.9° 不重判 / 10.1° 重判且 arc 更新',
           not bad8, '违例=%d 例=%s' % (len(bad8), bad8[:4]))

    # ---------------- R9 调用点契约/旧函数残留 ----------------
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
                        and n.func.id == HELPER):
                    callers.append((p, len(n.args), len(n.keywords)))
    sign = next(n for n in ast.walk(TREE)
                if isinstance(n, ast.FunctionDef) and n.name == HELPER)
    live_calls = [c for c in callers if c[0] == NEW]
    old_defs = [n for n in ast.walk(TREE)
                if isinstance(n, ast.FunctionDef) and n.name == 'swing_error_with_intent']
    ok9 = (len(live_calls) == 2 and sorted(c[1] for c in live_calls) == [9, 10]
           and all(c[2] == 0 for c in live_calls)
           and len(sign.args.args) == 10 and len(sign.args.defaults) == 1
           and not old_defs)
    record('R9', '调用点契约/旧函数残留(签名滞后 → TypeError)',
           '[批V] live 恰 2 处调用(实参 9/10, 无关键字); 形参 10 默认 1; 旧 swing_error_with_intent 定义已删',
           ok9, 'live调用=%s 形参=%d 默认=%d 旧定义=%d 全工作区调用点=%d'
           % ([(os.path.basename(c[0]), c[1]) for c in live_calls],
              len(sign.args.args), len(sign.args.defaults), len(old_defs), len(callers)))

    # ---------------- R10 长边快慢分界 = 35% 行程 ----------------
    GI = [0, 1, 3, 5, 25, 30, 45, 90, 180, 360]
    GO_HI = [0, 0, 150, 400, 600, 800, 850, 1000, 1000, 1000]
    GO_LO = [0, 0, 100, 400, 500, 500, 600, 600, 600, 600]
    itp = FN['interpolate']
    bad10, n10 = [], 0
    # P2 的 ref_swing_angle = wxref + randomnumber()(±1.5): 为精确定位分界点, 临时把抖动置 0
    _rn = T.NSN.get('randomnumber')
    T.NSN['randomnumber'] = lambda: 0.0
    for arc in (-330.0, -300.0, -260.0, -200.0):
        thr = (1.0 - 0.65) * abs(arc)
        for d, want_fast in ((+0.5, True), (-0.5, False)):
            n10 += 1
            cur = 130.0 + thr + d          # e_short = -(thr+d) → e_long 同号
            s = T.setup(FN, AN, 2, 130.0, True, cur, counter=5, lock=True,
                        arc=arc, prev=130.0, snap=100.0)
            FN[P2](s)
            e = s.dif_swing_angleadd
            want = itp(abs(e), GI, GO_HI if want_fast else GO_LO)
            if (abs(s.swing_pilot_fused_data_temp - want) > 1e-9
                    or not s.swing_long_lock_ or abs(abs(e) - thr - d) > 1e-9):
                bad10.append((arc, d, e, want, s.swing_pilot_fused_data_temp))
    if _rn is not None:
        T.NSN['randomnumber'] = _rn
    record('R10', '长边快慢分界未落在 35% 行程处',
           '8 组(4弧长×阈值±0.5°): 剩余>35%|arc| 走快表, <35%|arc| 走慢表, 锁存保持',
           not bad10, '组数=%d 违例=%d 例=%s' % (n10, len(bad10), bad10[:3]))

    # ---------------- 汇总 ----------------
    nok = sum(1 for r in RESULTS if r[3])
    print('-' * 110)
    print('风险探针合计: %d/%d 项"风险不成立"' % (nok, len(RESULTS)))
    for r in RESULTS:
        if not r[3]:
            print('  风险成立: %s %s | %s' % (r[0], r[1], r[4]))
    print('=' * 110)
    return 0 if nok == len(RESULTS) else 1


if __name__ == '__main__':
    sys.exit(main())