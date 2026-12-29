#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[历史资产 / 已移出验收门禁] 批I (S1 方向意图层 + S3 守卫扁平闭式等价复刻) 验收套件.

失效原因(代码事实): 批II 用 swing_error_by_direction(上游回转方向 flag + 20° 一次性锁存)
  取代了 S1 的 swing_error_with_intent(五键判据, 以"ref 越界"为长边唯一证据).
  上游改为只发 [0,360) 后五键中的键1 永不成立, 故本套件:
    - FN['swing_error_with_intent'] 对 live 必 KeyError;
    - "正常域 u/q/amendment 逐位等价"判据已被批II 有意打破(方向意图会改判正常域).
  本文件保留作批I 的历史证据, **不删除、不参与当前门禁**.
  如需运行: PROBE_NODE_SRC=<S1 中间态副本> python3 test_swing_batchI.py
当前门禁请改用: test_swing_batchII.py (16 例) / risk_probe_batchII.py (10 项)
  / replay_swing_bag_batchII.py / test_swing_defectA_fix.py / test_swing_infinite_rotation.py

以下为批I 当时的原始说明(未改动, 仅存档):
批I (S1 方向意图层 + S3 守卫扁平闭式等价复刻) 验收套件 —— 真实执行, 非模拟结论.

硬约束(用户: "一定不能引入新的问题")操作化为可验证判据:
  1) 正常工况逐位等价: u / q / amendment 序列与 pre_batchI 备份浮点全等
  2) 性能不劣化: 超调 <= 旧+0.5°, 到位 <= 旧*1.15+0.5s, 峰值速度 >= 旧*0.85
  3) 单元级逐点等价: 纯函数复刻 vs 旧内联守卫(15 If/14 赋值, 真实代码单步调用), 差异仅限旧版漏赋值缝隙
  4) 双套件(缺陷A修复 10 例 / 缺陷复现 14 例)与 py_compile 另行运行

对照两端:
  OLD = backup/action_fused_node_pre_batchI_20261124.py (原版+缺陷A+组1 b档+两轮清理)
  NEW = live action_fused_node.py (再加 S1 五键方向意图 + S3 闭式复刻)

用例:
  TC-I01 单元: S1 五键真值表(卷绕ref恒短边 / 长边五键齐备 / flag反向回退 / 近目标回退 / 超调回收)
  TC-I02 单元: S3 闭式 vs 旧守卫网格逐点等价 + 漏赋值缝隙精确判定 + 归一化保真
  TC-I03 闭环: 正常域 288 组(卷绕ref 144 + 单调短边ref 144) u/q/amendment 逐位等价
  TC-I04 闭环: 性能 96 组不劣化(超调/到位/峰值)
  TC-I05 闭环: S1 长边 honoring(避线缆顺时针 / 逆时针连续回转)收敛且 <=1 圈
  TC-I06 闭环: S1 回退(flag 反向 / 近目标 2° / 卷绕ref大几何差 / 实机bag超调回收)不走长边
  TC-I07 陷阱: record_*_current_angle_swing_end=0 时收敛
  TC-I08 陷阱: cur==180 起步(旧版漏赋值点)恒赋值且收敛
  TC-I09 静态: 守卫已删 / 65% 公式常量 / 入口快照=amendment / 诊断四字段语义不变
  TC-I10 静态: 未动函数 AST 一致 / C 缺口保留 / 归一化中间属性无活读者
  TC-I11 闭环: 第5键 entry 边界鲁棒性(入口±扰动时长边仍收敛, 无极限环/无限回转)
  TC-I12 回归(R1): P2 抖动不得伪造长边意图(wxref∈[0,360) 边界值×多起点×flag 闭环逐位等价)
  TC-I13 回归(R2): 极端/非有限参考值不阻塞且与原版 % 归一化同值
  TC-I14 回归(R3): phase5 禁长边(每帧重置计数器会使键5 退化), 与旧版 u 全等

用法: python3 test_swing_batchI.py   (全过 exit 0)
"""
import ast
import math
import random
import signal
import sys
from collections import deque

import probe_swing_infinite_rotation as P

OLD = '/home/zhuay/yx_planning_ws/src/action_fused_pyws/backup/action_fused_node_pre_batchI_20261124.py'
NEW = P.NODE_SRC
P2 = 'SWingfeedforwardpdcontroller'
P4 = 'dzh_add_4_swing_state_contorll_function'
SENTINEL = -9999.0          # 漏赋值探针: 旧版缝隙点应保持此残值
RESULTS = []


def record(tc, name, kind, expect, ok, actual):
    RESULTS.append((tc, name, kind, expect, ok, actual))
    print('[%s] %s %s | 预期: %s | 实测: %s' % ('PASS' if ok else 'FAIL', tc, name, expect, actual))


def build(path):
    funcs, ns, nodes = P.extract_controller_funcs(path)
    uf, _, un = P.extract_funcs(P.UTIL_SRC, ['angle_diff2normal_area'])
    funcs.update(uf)
    nodes.update(un)
    ns['angle_diff2normal_area'] = uf['angle_diff2normal_area']
    for fn in funcs.values():
        fn.__globals__.update(ns)
    return funcs, ns, nodes, P.collect_self_attrs(nodes)


def module_tree(path):
    with open(path, 'r', encoding='utf-8') as f:
        return ast.parse(f.read())


FO, NSO, NO, AO = build(OLD)
FN, NSN, NN, AN = build(NEW)
TREE_O = module_tree(OLD)
TREE_N = module_tree(NEW)


def setup_stub(funcs, attrs, phase, ref, flag, rec_t, rec_s, cur, amend_preset, boom=30.0):
    s = P.make_stub(funcs, attrs)
    s.swing_clockwise_switch = flag
    s.wxref_swing_angle = ref
    s.ref_swing_angle = ref
    s.record_4_wxref_swing_angle = rec_t
    s.record_4_current_angle_swing_end = rec_s
    s.record_2_wxref_swing_angle = rec_t
    s.record_2_current_angle_swing_end = rec_s
    s.truck_swive_data_angle = ref % 360.0
    s.amendment_current_angle_swing = amend_preset
    s.wxref_arm_angle = 0.0
    s.current_angle_arm_ = 0.0      # 臂差=0, 隔离缺陷D
    s.current_angle_boom_ = boom
    s.seqactionmode = phase
    s.current_angle_swing_ = cur
    s.current_velovity_swing_ = 0.0
    return s


def amend_step(funcs, attrs, phase, cur, ref_raw, rec_s, flag):
    """单步调用真实控制器, 读取 amendment 与旧版归一化中间属性(独立 oracle)."""
    s = setup_stub(funcs, attrs, phase, ref_raw, flag, ref_raw, rec_s, cur, SENTINEL)
    (funcs[P2] if phase == 2 else funcs[P4])(s)
    end_attr = ('record_4_wxref_swing_angle_end' if phase == 2
                else 'record_2_wxref_swing_angle_end')
    # NEW 已不再写该中间属性(无活读者), 故仅 OLD 端可作归一化 oracle
    return s.amendment_current_angle_swing, getattr(s, end_attr, None)


def trace(funcs, attrs, phase, start, ref, flag, rec_t=None, rec_s=None,
          vmax=20.0, dly=0.3, dur=40.0, boom=30.0):
    """闭环回放: 一阶液压滞后 tau=0.15 + 纯延迟 dly, 10Hz, 与节点 DT 一致."""
    random.seed(0)
    rec_t = ref if rec_t is None else rec_t
    rec_s = start if rec_s is None else rec_s
    s = setup_stub(funcs, attrs, phase, ref, flag, rec_t, rec_s, start % 360.0, start)
    ctrl = funcs[P2] if phase == 2 else funcs[P4]
    q = start % 360.0
    v = 0.0
    travel = 0.0
    pipe = deque([0.0] * max(1, int(round(dly / P.DT))))
    hu, hq, ha, he, hv = [], [], [], [], []
    for _ in range(int(dur / P.DT)):
        s.current_angle_swing_ = q
        s.current_velovity_swing_ = -v      # 镜像实机: 速度反馈与角度增量反向
        ctrl(s)
        u = max(-1000.0, min(1000.0, s.u_swing_fused_))
        pipe.append(u)
        ud = pipe.popleft()
        v += (ud / 1000.0 * vmax - v) * P.DT / 0.15
        dq = v * P.DT
        travel += dq
        q = (q + dq) % 360.0
        hu.append(u)
        hq.append(q)
        ha.append(s.amendment_current_angle_swing)
        hv.append(v)
        he.append(P.shortest((ref % 360.0) - q))
    tgt = ref % 360.0
    dir0 = 1.0 if he[0] >= 0 else -1.0
    over = max([0.0] + [dir0 * P.shortest(x - tgt) for x in hq])
    arr = dur
    for i in range(len(he) - 9):
        if all(abs(x) < 2.0 for x in he[i:i + 10]):
            arr = (i + 1) * P.DT
            break
    return dict(hu=hu, hq=hq, ha=ha, he=he, arr=arr, over=over,
                peak=max(abs(x) for x in hv), turns=abs(travel) / 360.0,
                err=abs(he[-1]), utail=sum(abs(x) for x in hu[-100:]) / 100.0)


def is_gap(cur, ref_end, rec, flag):
    """旧版"并列 if 无 else"的漏赋值缝隙(据 OLD 源码 P2 L1180-1185/L1204-1211, P4 L1998-2004/L2024-2030)."""
    if flag and ref_end > 225 and 0 < rec < 180:
        return cur == 0.0 or cur == 180.0
    if (not flag) and ref_end < 135 and 180 < rec < 360:
        return cur == 180.0 or cur == 360.0
    return False


def norm_oracle(x):
    """独立归一化 oracle(单步±360, 与旧版逐字同义)."""
    return x - 360 if x > 360 else (x + 360 if x < 0 else x)


def main():
    # ---------------- TC-I01 S1 五键真值表 ----------------
    # entry=阶段入口角别名; 传 cur 表示"尚未移动"(剩余弧长==总弧长, 第5键取等号成立)
    # ref_raw=未加抖动的原始参考(键1 意图证据); 一般与 ref 同, R1 回归例故意不同
    f = FN['swing_error_with_intent']
    short = lambda ref, cur: P.shortest((ref % 360.0) - (cur % 360.0))
    checks = [
        ('正常域+40', f(140.0, 100.0, False, 100.0, 140.0), 40.0),
        ('正常域-40', f(60.0, 100.0, True, 100.0, 60.0), -40.0),
        ('长边五键齐备(CW)', f(-220.0, 100.0, True, 100.0, -220.0), -320.0),
        ('长边五键齐备(CCW)', f(420.0, 100.0, False, 100.0, 420.0), 320.0),
        ('entry别名>360等价', f(420.0, 100.0, False, 460.0, 420.0), 320.0),
        ('entry别名<0等价', f(-220.0, 100.0, True, -260.0, -220.0), -320.0),
        ('flag反向→回退短边', f(-220.0, 100.0, False, 100.0, -220.0), 40.0),
        ('近目标2°→回退短边', f(-258.0, 100.0, True, 100.0, -258.0), 2.0),
        ('|d|<180→短边', f(279.0, 100.0, True, 100.0, 279.0), 179.0),
        ('|d|==180→短边(-180)', f(280.0, 100.0, True, 100.0, 280.0), -180.0),
        ('卷绕ref大几何差(CCW)→不得改判', f(210.0, 0.0, False, 0.0, 210.0), -150.0),
        ('卷绕ref大几何差(CW)→不得改判', f(100.0, 300.0, True, 300.0, 100.0), 160.0),
        # 第5键: 实机 1707 bag phase4 t=52.3 越目标后 20° 超调, 长边会命令 339.55° 整圈
        ('第5键: bag超调回收(CCW)', f(394.726, 55.172, False, 287.81, 394.726), -20.446),
        ('第5键: 越过目标(CW)', f(-220.0, 110.0, True, 100.0, -220.0), 30.0),
        # R1 回归: P2 抖动(±1.5)把卷绕 wxref 推出[0,360), 不得据此伪造长边意图
        ('R1: 抖动上推359→360.033', f(360.033, 100.0, False, 100.0, 359.0), -99.967),
        ('R1: 抖动下推0.5→-0.5', f(-0.5, 300.0, True, 300.0, 0.5), 59.5),
        # R3 回归: allow_long=False(phase5) 一律短边
        ('R3: allow_long=False', f(420.0, 100.0, False, 100.0, 420.0, False), -40.0),
        # R2 回归: 极端有限值守卫→回退短边(与原版 % 同值, 不阻塞)
        ('R2: ref=1e12不阻塞', f(1e12, 100.0, False, 100.0, 1e12), -180.0),
    ]
    bad = [(n, g, e) for n, g, e in checks if abs(g - e) > 1e-9]
    record('TC-I01', '单元: S1 五键真值表+R1/R2/R3回归', '单元断言',
           '18 组全中(长边需五键齐备; 抖动/极端值/phase5 不得走长边)',
           not bad, '不符=%s' % (bad or '无'))

    # ---------------- TC-I02 S3 网格逐点等价 ----------------
    curs = [0.0, 0.5, 90.0, 135.0, 179.9, 180.0, 180.1, 225.0, 270.0, 270.1, 359.0, 359.9, 360.0]
    refs = [-30.0, 0.0, 100.0, 135.0, 180.0, 225.0, 300.0, 359.0, 400.0, 500.0]
    recs = [0.0, 90.0, 180.0, 270.0, 359.0]
    mism, gap_ok, gap_n, norm_bad, total = [], 0, 0, 0, 0
    for phase in (2, 4):
        for flag in (False, True):
            for cur in curs:
                for ref_raw in refs:
                    for rec in recs:
                        total += 1
                        ao, eo = amend_step(FO, AO, phase, cur, ref_raw, rec, flag)
                        an, _ = amend_step(FN, AN, phase, cur, ref_raw, rec, flag)
                        ref_end = norm_oracle(ref_raw)
                        if eo is not None and eo != ref_end:
                            norm_bad += 1
                        if is_gap(cur, ref_end, rec, flag):
                            gap_n += 1
                            if ao == SENTINEL and an == cur:
                                gap_ok += 1
                            else:
                                mism.append(('gap', phase, cur, ref_raw, rec, flag, ao, an))
                        elif ao != an:
                            mism.append(('val', phase, cur, ref_raw, rec, flag, ao, an))
    ok = (not mism) and norm_bad == 0 and gap_ok == gap_n and gap_n > 0
    record('TC-I02', '单元: S3 闭式 vs 旧守卫逐点等价', '单元网格(真实代码单步)',
           '非缝隙点全等; 缝隙点旧=残值/新=cur; 归一化保真',
           ok, '点数=%d 不符=%d 缝隙=%d/%d 归一化不符=%d 例=%s'
           % (total, len(mism), gap_ok, gap_n, norm_bad, mism[:3]))

    # ---------------- TC-I03 正常域 288 组逐位等价 ----------------
    # wrapped: ref∈[0,360)(传感器/卷绕目标域) —— 必须无条件等价
    # unwrapped_short: ref=start+off(单调化但 |d|<=150<180) —— 长边意图不成立, 亦必须等价
    starts = [0.0, 100.0, 180.0, 355.4]
    offs = [-150.0, -90.0, -30.0, 30.0, 90.0, 150.0]
    modes = ('wrapped', 'unwrapped_short')
    diffs, ncase = [], 0
    for mode in modes:
        for phase in (2, 4, 5):
            for flag in (False, True):
                for st in starts:
                    for off in offs:
                        ncase += 1
                        ref = (st + off) % 360.0 if mode == 'wrapped' else st + off
                        ro = trace(FO, AO, phase, st, ref, flag)
                        rn = trace(FN, AN, phase, st, ref, flag)
                        for k in ('hu', 'hq', 'ha'):
                            if ro[k] != rn[k]:
                                j = next(i for i in range(len(ro[k])) if ro[k][i] != rn[k][i])
                                diffs.append((mode, phase, flag, st, off, k, j, ro[k][j], rn[k][j]))
    record('TC-I03', '闭环: 正常域逐位等价(双域)', '闭环回放(OLD vs NEW)',
           'u/q/amendment 序列浮点全等', not diffs,
           '组数=%d diff=%d 例=%s' % (ncase, len(diffs), diffs[:3]))

    # ---------------- TC-I04 性能 96 组不劣化 ----------------
    viol, worst, nperf = [], None, 0
    darr = dover = 0.0
    dpeak = 0.0
    for mode in modes:
        for phase in (2, 4):
            for st in starts:
                for off in offs:
                    nperf += 1
                    ref = (st + off) % 360.0 if mode == 'wrapped' else st + off
                    ro = trace(FO, AO, phase, st, ref, False)
                    rn = trace(FN, AN, phase, st, ref, False)
                    da = rn['arr'] - ro['arr']
                    do = rn['over'] - ro['over']
                    dp = rn['peak'] - ro['peak']
                    darr = max(darr, da)
                    dover = max(dover, do)
                    dpeak = min(dpeak, dp)
                    bad = (rn['over'] > ro['over'] + 0.5 or rn['arr'] > ro['arr'] * 1.15 + 0.5
                           or rn['peak'] < ro['peak'] * 0.85)
                    if bad:
                        viol.append((mode, phase, st, off, ro['over'], rn['over'], ro['arr'], rn['arr']))
                        if worst is None or do > worst[0]:
                            worst = (do, mode, phase, st, off)
    record('TC-I04', '闭环: 性能不劣化', '闭环回放(超调/到位/峰值)',
           '超调<=旧+0.5° 到位<=旧*1.15+0.5s 峰值>=旧*0.85', not viol,
           '组数=%d viol=%d max_dArr=%.2f max_dOver=%.2f min_dPeak=%.2f worst=%s'
           % (nperf, len(viol), darr, dover, dpeak, worst))

    # ---------------- TC-I05 长边 honoring ----------------
    rows = []
    ok5 = True
    for nm, phase, st, ref, flag in (('avoid_cw', 2, 100.0, -220.0, True),
                                     ('avoid_cw_p4', 4, 100.0, -220.0, True),
                                     ('continuity_ccw', 2, 100.0, 420.0, False),
                                     ('continuity_ccw_p4', 4, 100.0, 420.0, False)):
        r = trace(FN, AN, phase, st, ref, flag)
        good = r['turns'] < 1.0 and r['err'] < 1.0 and r['utail'] < 80.0
        ok5 = ok5 and good
        rows.append('%s:圈=%.2f 末误差=%.2f 末|u|=%.0f %s'
                    % (nm, r['turns'], r['err'], r['utail'], 'OK' if good else 'BAD'))
    record('TC-I05', '闭环: S1 长边 honoring(避线缆/连续回转)', '闭环回放',
           '走长边且 <=1 圈收敛, 末误差<1° 末|u|<80', ok5, '; '.join(rows))

    # ---------------- TC-I06 回退短边 ----------------
    rows = []
    ok6 = True
    for nm, phase, st, ref, flag, lim in (('flag反向', 2, 100.0, -220.0, False, 0.20),
                                          ('flag反向_p4', 4, 100.0, -220.0, False, 0.20),
                                          ('近目标2°', 2, 100.0, -258.0, True, 0.10),
                                          ('近目标2°_p4', 4, 100.0, -258.0, True, 0.10),
                                          ('卷绕ref大几何差CCW', 2, 0.0, 210.0, False, 0.50),
                                          ('卷绕ref大几何差CCW_p4', 4, 0.0, 210.0, False, 0.50),
                                          ('卷绕ref大几何差CW', 2, 300.0, 100.0, True, 0.50),
                                          ('卷绕ref大几何差CW_p4', 4, 300.0, 100.0, True, 0.50)):
        r = trace(FN, AN, phase, st, ref, flag)
        good = r['turns'] < lim and r['err'] < 1.0
        ok6 = ok6 and good
        rows.append('%s:圈=%.2f(限%.2f) 末误差=%.2f %s'
                    % (nm, r['turns'], lim, r['err'], 'OK' if good else 'BAD'))
    # 实机 1707 bag phase4 t=40.9~61.7 几何: 入口 287.81 → 单调 ref=394.726(目标别名 34.726),
    # 行程 +108.75°(0.30圈); 越过别名后 cur≈55.17 的 20° 超调必须最短路径回收(第5键),
    # 且因长边被抑制 → 与旧版 u 序列逐位全等(不得引入新动作)
    for phase in (2, 4):
        ro = trace(FO, AO, phase, 287.81, 394.726, False)
        rn = trace(FN, AN, phase, 287.81, 394.726, False)
        same = ro['hu'] == rn['hu']
        good = rn['turns'] < 0.50 and rn['err'] < 1.0 and same
        ok6 = ok6 and good
        rows.append('bag超调回收p%d:圈=%.2f 末误差=%.2f 与旧u全等=%s %s'
                    % (phase, rn['turns'], rn['err'], same, 'OK' if good else 'BAD'))
    record('TC-I06', '闭环: S1 五键不齐→回退最短路径', '闭环回放',
           '不长边正反馈(圈数受限)且收敛; 实机bag超调帧与旧版u全等', ok6, '; '.join(rows))

    # ---------------- TC-I07 record_end=0 陷阱 ----------------
    rows = []
    ok7 = True
    for phase in (2, 4):
        r = trace(FN, AN, phase, 100.0, 190.0, False, rec_t=190.0, rec_s=0.0)
        good = r['err'] < 1.0 and r['turns'] < 1.0 and r['utail'] < 80.0
        ok7 = ok7 and good
        rows.append('phase%d:圈=%.2f 末误差=%.2f 末|u|=%.0f %s'
                    % (phase, r['turns'], r['err'], r['utail'], 'OK' if good else 'BAD'))
    record('TC-I07', '陷阱: record_*_current_angle_swing_end=0', '闭环回放',
           '收敛(圈<1 末误差<1° 末|u|<80)', ok7, '; '.join(rows))

    # ---------------- TC-I08 cur==180 / cur==0 漏赋值缝隙 ----------------
    # 缝隙参数据 OLD 源码: flag=False 需 ref_end<135 且 rec∈(180,360); flag=True 需 ref_end>225 且 rec∈(0,180)
    gap_cases = [(4, 180.0, 100.0, 270.0, False), (2, 180.0, 300.0, 90.0, True),
                 (4, 0.0, 300.0, 90.0, True), (2, 0.0, 300.0, 90.0, True)]
    rows = []
    ok8 = True
    for phase, cur, ref_raw, rec, flag in gap_cases:
        a_o, _ = amend_step(FO, AO, phase, cur, ref_raw, rec, flag)
        a_n, _ = amend_step(FN, AN, phase, cur, ref_raw, rec, flag)
        good = (a_o == SENTINEL and a_n == cur)
        ok8 = ok8 and good
        rows.append('单步p%d cur=%.0f flag=%s: 旧=%.0f(残值) 新=%.0f %s'
                    % (phase, cur, flag, a_o, a_n, 'OK' if good else 'BAD'))
    for phase, st, ref, flag, rec_s in ((4, 180.0, 100.0, False, 270.0),
                                        (2, 180.0, 300.0, True, 90.0)):
        r = trace(FN, AN, phase, st, ref, flag, rec_t=ref, rec_s=rec_s)
        good = r['err'] < 1.0 and r['turns'] < 1.0
        ok8 = ok8 and good
        rows.append('闭环p%d:圈=%.2f 末误差=%.2f %s'
                    % (phase, r['turns'], r['err'], 'OK' if good else 'BAD'))
    record('TC-I08', '陷阱: 旧版漏赋值缝隙恒赋值修复', '单元+闭环',
           '旧保持残值/新=cur, 且闭环收敛', ok8, '; '.join(rows))

    # ---------------- TC-I09 静态: 守卫已删/公式/快照/诊断 ----------------
    def amend_assigns(tree, fname):
        out = []
        for cls in tree.body:
            if not isinstance(cls, ast.ClassDef):
                continue
            for fn in cls.body:
                if isinstance(fn, ast.FunctionDef) and fn.name == fname:
                    for n in ast.walk(fn):
                        if (isinstance(n, ast.Assign) and len(n.targets) == 1
                                and isinstance(n.targets[0], ast.Attribute)
                                and n.targets[0].attr == 'amendment_current_angle_swing'):
                            out.append(n)
        return out

    a2, a4 = amend_assigns(TREE_N, P2), amend_assigns(TREE_N, P4)
    call_only = all(isinstance(n.value, ast.Call)
                    and isinstance(n.value.func, ast.Name)
                    and n.value.func.id == 'swing_amendment_equiv' for n in a2 + a4)
    no_shift = not any(isinstance(n.value, ast.BinOp) for n in a2 + a4)
    frac_ok = NSN.get('SWING_MIDPOINT_FRAC') == 0.65

    def snapshot_ok(tree, fname, attr):
        for cls in tree.body:
            if not isinstance(cls, ast.ClassDef):
                continue
            for fn in cls.body:
                if isinstance(fn, ast.FunctionDef) and fn.name == fname:
                    for n in ast.walk(fn):
                        if (isinstance(n, ast.Assign) and len(n.targets) == 1
                                and isinstance(n.targets[0], ast.Attribute)
                                and n.targets[0].attr == attr
                                and isinstance(n.value, ast.Attribute)
                                and n.value.attr == 'amendment_current_angle_swing'):
                            return True
        return False

    snap = snapshot_ok(TREE_N, P2, 'record_current_angle_swing_') and \
        snapshot_ok(TREE_N, P4, 'record_current_angle_swing_4')

    def diag(tree):
        d = {}
        for n in ast.walk(tree):
            if (isinstance(n, ast.Assign) and len(n.targets) == 1
                    and isinstance(n.targets[0], ast.Attribute)
                    and isinstance(n.targets[0].value, ast.Name)
                    and n.targets[0].value.id == 'test_u_fused_msg'):
                d[n.targets[0].attr] = ast.dump(n.value)
        return d

    diag_same = diag(TREE_N) == diag(TREE_O) and len(diag(TREE_N)) == 4
    ok9 = call_only and no_shift and len(a2) == 1 and len(a4) == 1 and frac_ok and snap and diag_same
    record('TC-I09', '静态: 守卫已删/公式保真/快照与诊断语义', 'AST 断言',
           'amendment 单处闭式调用; 无±360; frac=0.65; 快照=amendment; 诊断四字段不变',
           ok9, '调用式=%s 无移位=%s 赋值数=%d/%d frac=%s 快照=%s 诊断=%s'
           % (call_only, no_shift, len(a2), len(a4), frac_ok, snap, diag_same))

    # ---------------- TC-I10 静态: 范围/C缺口/死属性 ----------------
    untouched = ['add_2_arm_state_contorll_function', 'oriDeviceTrajCallback',
                 'stage2_TrajCallback', 'update_integral_swing_control']
    _, _, nl = P.extract_funcs(NEW, untouched)
    _, _, nb = P.extract_funcs(OLD, untouched)
    scope_same = all(ast.dump(nl[f]) == ast.dump(nb[f]) for f in untouched)
    norm_node = NN['swing_ref_end_norm']
    no_mod = not any(isinstance(n, ast.Mod) for n in ast.walk(norm_node))
    norm_vals = (FN['swing_ref_end_norm'](500.0) == 140.0
                 and FN['swing_ref_end_norm'](400.0) == 40.0
                 and FN['swing_ref_end_norm'](-30.0) == 330.0
                 and FN['swing_ref_end_norm'](30.0) == 30.0)
    dead = {'record_4_wxref_swing_angle_end', 'record_2_wxref_swing_angle_end'}
    loads = [n.attr for n in ast.walk(TREE_N)
             if isinstance(n, ast.Attribute) and isinstance(n.ctx, ast.Load) and n.attr in dead]
    ok10 = scope_same and no_mod and norm_vals and not loads
    record('TC-I10', '静态: 未动函数零改动/C缺口保留/无死属性读者', 'AST 断言',
           '4 函数逐字一致; 归一化仍单步±360; 中间属性无活读者',
           ok10, '范围一致=%s 无%%360=%s 归一值=%s 活读者=%s'
           % (scope_same, no_mod, norm_vals, loads or '无'))

    # ---------------- TC-I11 第5键 entry 边界鲁棒性 ----------------
    # 第5键在 |d|==|total|(cur==entry) 取等号: 沿意图方向移动→|d|<|total| 持续命中;
    # 逆意图漂移→|d|>|total| 回退短边(==旧版行为, 保守). 验证入口±扰动不产生极限环/整圈发散.
    rows = []
    ok11 = True
    for nm, st, ref, flag in (('CW+3°', 103.0, -220.0, True), ('CW-3°', 97.0, -220.0, True),
                              ('CW+0.5°', 100.5, -220.0, True), ('CW-0.5°', 99.5, -220.0, True),
                              ('CCW+3°', 103.0, 420.0, False), ('CCW-3°', 97.0, 420.0, False),
                              ('CCW+0.5°', 100.5, 420.0, False), ('CCW-0.5°', 99.5, 420.0, False)):
        for phase in (2, 4):
            r = trace(FN, AN, phase, st, ref, flag)
            good = r['turns'] < 1.05 and r['err'] < 1.0 and r['utail'] < 80.0
            ok11 = ok11 and good
            rows.append('%s/p%d:圈=%.2f 末误差=%.2f 末|u|=%.0f %s'
                        % (nm, phase, r['turns'], r['err'], r['utail'], 'OK' if good else 'BAD'))
    record('TC-I11', '闭环: 第5键 entry 边界鲁棒性', '闭环回放(入口±3°/±0.5°)',
           '16 组均 <=1.05 圈收敛, 末误差<1° 末|u|<80', ok11,
           '不符=%s' % ([x for x in rows if x.endswith('BAD')] or '无'))

    # ---------------- TC-I12 R1 回归: 抖动不得伪造长边意图 ----------------
    # P2 的 ref_swing_angle = wxref + randomnumber()(±1.5): wxref=359 可被推至 360.03,
    # 若键1 用含抖动的 ref 判越界 → 正常卷绕目标被误判为长边意图(实测 110/1296 符号翻转)
    wxs = [359.0, 359.5, 359.9, 358.6, 0.0, 0.1, 0.5, 1.0, 1.4]
    sts = [100.0, 150.0, 200.0, 300.0]
    diffs12, n12 = [], 0
    for wx in wxs:
        for st in sts:
            for flag in (False, True):
                n12 += 1
                ro = trace(FO, AO, 2, st, wx, flag)
                rn = trace(FN, AN, 2, st, wx, flag)
                for k in ('hu', 'hq', 'ha'):
                    if ro[k] != rn[k]:
                        j = next(i for i in range(len(ro[k])) if ro[k][i] != rn[k][i])
                        diffs12.append((wx, st, flag, k, j, ro[k][j], rn[k][j]))
    record('TC-I12', '回归R1: P2 抖动不得伪造长边意图', '闭环回放(wxref边界×起点×flag)',
           'u/q/amendment 逐位全等(抖动推越界不得改判)', not diffs12,
           '组数=%d diff=%d 例=%s' % (n12, len(diffs12), diffs12[:3]))

    # ---------------- TC-I13 R2 回归: 极端/非有限参考不阻塞 ----------------
    class _TO(Exception):
        pass

    def _alrm(sig, frm):
        raise _TO()

    prev_handler = signal.signal(signal.SIGALRM, _alrm)
    ad = FN['angle_diff2normal_area']
    blocked, mism13, n13 = [], [], 0
    for ref in (1e6, 1e9, 1e12, -1e12, 3601.0, -3601.0,
                float('inf'), float('-inf'), float('nan')):
        for cur in (100.0, 0.0, 359.9):
            n13 += 1
            expect = ad((ref % 360.0) - (cur % 360.0))   # 原版缺陷A式(O(1) %)
            signal.alarm(2)
            try:
                got = f(ref, cur, False, cur, ref)
                signal.alarm(0)
            except _TO:
                signal.alarm(0)
                blocked.append((ref, cur))
                continue
            if not ((math.isnan(got) and math.isnan(expect)) or got == expect):
                mism13.append((ref, cur, expect, got))
    signal.signal(signal.SIGALRM, prev_handler)
    record('TC-I13', '回归R2: 极端/非有限参考不阻塞且与原版同值', '单元+2s闹钟守卫',
           '无阻塞; 返回值与原版 angle_diff2normal_area 逐位同(含 nan)',
           not blocked and not mism13, '组数=%d 阻塞=%d 不符=%d 例=%s'
           % (n13, len(blocked), len(mism13), (blocked + mism13)[:3]))

    # ---------------- TC-I14 R3 回归: phase5 禁长边 ----------------
    # run() 在 phase5 每帧置 calculate_swing_speed_fast_slow_4=0 → entry=当前角 → 键5 恒真退化
    rows = []
    ok14 = True
    for cur in (55.172, 60.0, 80.0, 30.0):
        so = setup_stub(FO, AO, 5, 394.726, False, 394.726, 287.81, cur, cur)
        sn = setup_stub(FN, AN, 5, 394.726, False, 394.726, 287.81, cur, cur)
        random.seed(0)
        FO[P4](so)
        random.seed(0)
        FN[P4](sn)
        same = so.u_swing_fused_ == sn.u_swing_fused_
        ok14 = ok14 and same
        rows.append('单步cur=%.2f:旧u=%.1f 新u=%.1f 全等=%s'
                    % (cur, so.u_swing_fused_, sn.u_swing_fused_, same))
    for st, ref in ((287.81, 394.726), (100.0, 420.0), (100.0, -220.0)):
        ro = trace(FO, AO, 5, st, ref, False)
        rn = trace(FN, AN, 5, st, ref, False)
        same = ro['hu'] == rn['hu'] and ro['hq'] == rn['hq']
        ok14 = ok14 and same
        rows.append('闭环st=%.0f/ref=%.0f:圈=%.2f u全等=%s' % (st, ref, rn['turns'], same))
    record('TC-I14', '回归R3: phase5 保持/卸载段禁长边', '单步+闭环(OLD vs NEW)',
           'phase5 与旧版 u/q 逐位全等(键5 不得退化放行整圈)', ok14, '; '.join(rows))

    npass = sum(1 for r in RESULTS if r[4])
    print('-' * 110)
    print('合计: %d/%d PASS' % (npass, len(RESULTS)))
    print('=' * 110)
    return 0 if npass == len(RESULTS) else 1


if __name__ == '__main__':
    sys.exit(main())