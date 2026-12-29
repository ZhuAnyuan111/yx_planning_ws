#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[批IV 问题1] 积分抗饱和(anti-windup)专属门禁.

背景: 实机 swing_b3_1215 bag 去卡车稳定超调 3.5~3.8° + 1.5~2.1s 无效滞留, 根因是
  update_integral_swing_control 累加器无界(windup): 巡航末尾 |e|<15 窗口绕大后输出顶在
  限幅, 误差反号需 ~1.5s 才退绕. 修复 = 累加后钳到 [min_integral/ki, max_integral/ki].

基准钉 8ed6c0d(批III 后, 积分修复前), NEW=live. 可用 B4_BASE_REV 覆盖.
[批V 后] 方向时机改动已进 live(超出批IV 范围), 验批IV 自身封闭须钉 NEW 端:
  B4_NEW_REV=ab206e4 python3 test_swing_batchIV_antiwindup.py  (批IV 14/14)
  积分函数 update_integral 批V 未触碰, B4-02~07/11 对 live/钉版同值;
  B4-08~10 闭环用 live 控制器(恒 flag 下与批II/IV 逐位等价).
本门禁是积分修复的专属验收(批III regress 的逐位等价断言不适用于动力学改动):
  B4-01 范围封闭: 相对基准仅 update_integral_swing_control 变更, 无新增/删除函数
  B4-02 累加器有界: |acc| <= max/ki (P2≈41.67, P4≈13.33)
  B4-03 稳态权威不变: 饱和输出 == max, NEW==BASE (不削弱抗扰)
  B4-04 反号快速退绕: 误差反号后输出过零帧数 ≈ 界/|e|, 远快于 BASE
  B4-05 共享累加器 P2->P4 切换无 windup 残留
  B4-06 非有限输入安全: NaN/inf/-inf 不抛异常且输出有限 <=max
  B4-07 重置阈值不变: |e|>15 -> acc=0 输出0, NEW==BASE
  B4-08 快慢判定零回归: 积分修复不触碰快慢表逻辑(独立 oracle 全网格)
  B4-09 闭环超调下降 + 无无限回转 (实机几何, NEW vs BASE)
  B4-10 闭环无新增极限环/末误差不劣化
  B4-11 确定性: 同输入序列重复逐位一致

用法: python3 test_swing_batchIV_antiwindup.py  (全过 exit 0)
仅离线, 不发布任何指令, 不修改节点.
"""
import ast
import math
import os
import subprocess
import types

import probe_swing_infinite_rotation as P
import test_swing_batchII as T

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = '/home/zhuay/yx_planning_ws'
REL = ('src/action_fused_pyws/src/action_fused_pynode/src/'
       'exca200_action_pyfused/action_fused_node.py')
NEW = P.NODE_SRC
# [批V] 允许把 NEW 端钉到 revision: 使本套件可作为"批IV 历史封闭证明"复跑.
#   B4_NEW_REV=ab206e4 → NEW=批IV 提交(BASE=8ed6c0d) → B4-01 验批IV 自身范围封闭,
#   不含批V 方向时机改动; 默认 live 工作区. B4-01~11 行为断言一字未动.
NEW_REV = os.environ.get('B4_NEW_REV', '')
if NEW_REV:
    _new_src = subprocess.check_output(
        ['git', '-C', REPO, 'show', NEW_REV + ':' + REL]).decode('utf-8')
    NEW = os.path.join(HERE, '.b4_new_snapshot.py')
    with open(NEW, 'w', encoding='utf-8') as _f:
        _f.write(_new_src)
BASE_REV = os.environ.get('B4_BASE_REV', '8ed6c0d')
FN = 'update_integral_swing_control'
# 实参(已核实节点调用点): P2(-250,250,15,e,6.0)  P4(-200,200,15,e,15.0)
PRM = {'P2': (-250.0, 250.0, 15.0, 6.0), 'P4': (-200.0, 200.0, 15.0, 15.0)}
RESULTS = []


def rec(tc, name, expect, ok, actual):
    RESULTS.append((tc, ok))
    print('[%s] %s %s | 预期: %s | 实测: %s'
          % ('PASS' if ok else 'FAIL', tc, name, expect, actual))


def base_snapshot():
    src = subprocess.check_output(
        ['git', '-C', REPO, 'show', BASE_REV + ':' + REL]).decode('utf-8')
    path = os.path.join(HERE, '.b4_base_snapshot.py')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(src)
    return path


def func_map(text):
    fm = {}
    for n in ast.parse(text).body:
        if isinstance(n, ast.FunctionDef):
            fm['module::' + n.name] = ast.dump(n)
        elif isinstance(n, ast.ClassDef):
            for m in n.body:
                if isinstance(m, ast.FunctionDef):
                    fm[n.name + '::' + m.name] = ast.dump(m)
    return fm


def extract_integral(path):
    node = next(n for n in ast.walk(ast.parse(open(path, encoding='utf-8').read()))
                if isinstance(n, ast.FunctionDef) and n.name == FN)
    mod = ast.Module(body=[node], type_ignores=[])
    ast.fix_missing_locations(mod)
    ns = {}
    exec(compile(mod, '<x>', 'exec'), ns)
    return ns[FN]


class Stub:
    def __init__(self):
        self.integral_swing_error = 0.0


def bind(fn):
    s = Stub()
    return s, types.MethodType(fn, s)


def call(m, prm, e):
    return m(prm[0], prm[1], prm[2], e, prm[3])


def overshoot(r):
    """首进 2° 后的最大误差 = 超调峰."""
    err = r['err']
    k = next((i for i, e in enumerate(err) if e < 2.0), None)
    return max(err[k:]) if k is not None else max(err)


def main():
    bp = base_snapshot()
    fn_new = extract_integral(NEW)
    fn_base = extract_integral(bp)
    sn, mn = bind(fn_new)
    sb, mb = bind(fn_base)

    # B4-01 范围封闭
    fh, fn = func_map(open(bp, encoding='utf-8').read()), func_map(open(NEW, encoding='utf-8').read())
    changed = sorted(k for k in set(fh) & set(fn) if fh[k] != fn[k])
    added = sorted(set(fn) - set(fh))
    removed = sorted(set(fh) - set(fn))
    exp = [k for k in fh if k.endswith('::' + FN)]
    rec('B4-01', '范围封闭:仅积分函数变更', '变更集=={%s}; 无新增/删除' % FN,
        changed == exp and not added and not removed,
        '变更=%s 新增=%s 删除=%s' % ([c.split('::')[-1] for c in changed], added, removed))

    # B4-02 累加器有界
    for tag, prm in PRM.items():
        sn.integral_swing_error = 0.0
        sb.integral_swing_error = 0.0
        bound = prm[1] / prm[3]
        for _ in range(500):
            call(mn, prm, 2.0)
            call(mb, prm, 2.0)
        rec('B4-02-' + tag, '累加器有界', '|acc|<=%.3f' % bound,
            abs(sn.integral_swing_error) <= bound + 1e-9,
            'NEW=%.3f BASE=%.3f(无界)' % (sn.integral_swing_error, sb.integral_swing_error))

    # B4-03 稳态权威不变
    for tag, prm in PRM.items():
        sn.integral_swing_error = 0.0
        sb.integral_swing_error = 0.0
        for _ in range(500):
            un = call(mn, prm, 2.0)
            ub = call(mb, prm, 2.0)
        rec('B4-03-' + tag, '稳态输出上限不变', 'NEW==BASE==max',
            un == ub == prm[1], 'NEW=%.1f BASE=%.1f max=%.1f' % (un, ub, prm[1]))

    # B4-04 反号快速退绕
    for tag, prm in PRM.items():
        sn.integral_swing_error = 0.0
        sb.integral_swing_error = 0.0
        for _ in range(200):
            call(mn, prm, 2.0)
            call(mb, prm, 2.0)
        kn = kb = None
        for k in range(1, 1001):
            if kn is None and call(mn, prm, -3.5) < 0:
                kn = k
            if kb is None and call(mb, prm, -3.5) < 0:
                kb = k
            if kn and kb:
                break
        exp_f = math.ceil((prm[1] / prm[3]) / 3.5) + 1
        rec('B4-04-' + tag, '误差反号快速退绕', 'NEW<=%d帧 且远快于BASE' % exp_f,
            kn is not None and kn <= exp_f and (kb is None or kb > kn * 5),
            'NEW=%s帧 BASE=%s帧' % (kn, kb))

    # B4-05 共享累加器切换
    sn.integral_swing_error = 0.0
    for _ in range(500):
        call(mn, PRM['P2'], 2.0)
    u4 = call(mn, PRM['P4'], 1.0)
    rec('B4-05', 'P2->P4 切换无 windup 残留', 'acc<=P4界 且 u4<=P4max',
        abs(sn.integral_swing_error) <= PRM['P4'][1] / PRM['P4'][3] + 1e-9 and u4 <= PRM['P4'][1] + 1e-9,
        'acc=%.3f u4=%.1f' % (sn.integral_swing_error, u4))

    # B4-06 非有限安全
    ok, det = True, []
    for tag, prm in PRM.items():
        for e in (float('nan'), float('inf'), float('-inf')):
            sn.integral_swing_error = 0.0
            try:
                u = call(mn, prm, e)
                fin = math.isfinite(u) and abs(u) <= prm[1] + 1e-9
                ok = ok and fin
                det.append((tag, str(e), round(u, 1)))
            except Exception as ex:
                ok = False
                det.append((tag, str(e), 'EXC:' + str(ex)))
    rec('B4-06', '非有限输入安全', '不抛异常且输出有限<=max', ok, '明细=%s' % det)

    # B4-07 重置阈值不变
    ok = True
    for tag, prm in PRM.items():
        for e in (16.0, -20.0, 100.0):
            sn.integral_swing_error = 12.0
            sb.integral_swing_error = 12.0
            ok = ok and call(mn, prm, e) == 0.0 and call(mb, prm, e) == 0.0 and sn.integral_swing_error == 0.0
    rec('B4-07', '|e|>15 重置阈值不变', 'acc=0 输出0 NEW==BASE', ok, '逐字保留')

    # B4-08 快慢判定零回归 (独立 oracle, 不复用被测代码)
    FB, _, _, AB = T.build(bp)
    viol = 0
    for ctrl in (T.P2, T.P4):
        for tgt in (39.25, 130.0, 293.83, 350.0):
            for st in (10.0, 100.0, 297.49, 355.0):
                for flag in (False, True):
                    rn = T.loop(T.FN, T.AN, ctrl, tgt, flag, st, dur=40.0, seed=0)
                    ro = T.loop(FB, AB, ctrl, tgt, flag, st, dur=40.0, seed=0)
                    # 快慢表型轨迹一致(积分修复不改快慢判定): 用 temp 序列首帧判据代理
                    if rn['lock'] != ro['lock']:
                        viol += 1
    rec('B4-08', '快慢/锁存判定零回归', '长边锁存轨迹 NEW==BASE', viol == 0,
        '锁存违例=%d (积分修复不触碰方向/快慢逻辑)' % viol)

    # B4-09/10 闭环超调下降 + 无整圈 + 无新增极限环 (实机几何 + b3 辨识慢对象)
    #   注: 必须用激励 windup 的慢对象(b3 辨识 tau=1.67s vmax=24.9 delay=0.3s);
    #   快对象(tau=0.15)近目标不积累积分, 修复 inert, 超调 NEW==BASE 属正常.
    SLOW = dict(vmax=24.9, tau=1.67, delay=0.3)
    geos = [(T.P4, 39.25, 297.49, False), (T.P2, 293.83, 39.60, True),
            (T.P4, 39.25, 289.26, False), (T.P2, 284.33, 40.26, True)]
    ov_bad, turn_bad, tail_bad = [], [], []
    detail = []
    for ctrl, tgt, st, flag in geos:
        rn = T.loop(T.FN, T.AN, ctrl, tgt, flag, st, dur=90.0, seed=0, **SLOW)
        ro = T.loop(FB, AB, ctrl, tgt, flag, st, dur=90.0, seed=0, **SLOW)
        ovn, ovb = overshoot(rn), overshoot(ro)
        detail.append((ctrl[:3], tgt, round(ovn, 2), round(ovb, 2),
                       round(rn['turns'], 3), round(rn['max_tail_err'], 2)))
        if not ovn < ovb:
            ov_bad.append((ctrl[:3], tgt, round(ovn, 2), round(ovb, 2)))
        if rn['turns'] > 1.05:
            turn_bad.append((ctrl[:3], tgt, round(rn['turns'], 3)))
        if rn['max_tail_err'] > ro['max_tail_err'] + 1.0:
            tail_bad.append((ctrl[:3], tgt, round(rn['max_tail_err'], 2), round(ro['max_tail_err'], 2)))
    rec('B4-09', '闭环超调下降+无无限回转', '每例 NEW超调<BASE 且 行程<=1.05圈',
        not ov_bad and not turn_bad,
        '超调违例=%s 整圈违例=%s 明细(控制器,目标,超调N,超调B,圈,尾 err)=%s' % (ov_bad, turn_bad, detail))
    rec('B4-10', '闭环无新增极限环/包络不劣化', 'NEW末段包络<=BASE+1°(同 realcond RC-13; 极限环瞬时末误差相位不可比)',
        not tail_bad, '劣化=%s' % tail_bad)

    # B4-11 确定性
    ok = True
    for tag, prm in PRM.items():
        seq = [2.0] * 100 + [-3.5] * 50 + [0.5] * 30
        outs = []
        for _ in range(2):
            sn.integral_swing_error = 0.0
            outs.append([call(mn, prm, e) for e in seq])
        ok = ok and outs[0] == outs[1]
    rec('B4-11', '确定性', '同序列重复逐位一致', ok, 'P2/P4 均一致')

    print('-' * 100)
    npass = sum(1 for _, ok in RESULTS if ok)
    print('批IV 抗积分饱和门禁合计: %d/%d PASS' % (npass, len(RESULTS)))
    for tc, ok in RESULTS:
        if not ok:
            print('  FAIL: %s' % tc)
    return 0 if npass == len(RESULTS) else 1


if __name__ == '__main__':
    raise SystemExit(main())