#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""缺陷A 修复后回归测试 (真实执行).

修复内容(仅缺陷A, 节点内 P2/P4 回转误差管线):
  1) 误差统一为带符号最短路径差 e = angle_diff2normal_area(ref%360 - current%360);
  2) 移除 abs(|e|-|K(v)|) 速度补偿与 wrap 别名, 幅值 = |e|;
  3) 方向 = sign(e) (原为未 wrap 原始差比较);
  4) 积分输入 = e (原为含±360移位的原始差).
未动: 快/慢表选择、臂差交叉项(缺陷D)、归一化回调(缺陷C)、积分函数结构、其余关节控制器.

用例:
  TC-F01 修复后 A 几何(大延迟,10种子) 不再跑飞
  TC-F02 修复后 A 几何(小延迟,10种子) 不再多圈
  TC-F03 修复后 B 几何(目标30) 收敛 (共享根因副作用, 预期改善)
  TC-F04 修复后 P4 A 几何(大延迟) 不再跑飞
  TC-F05 对照: P4 正常几何仍收敛
  TC-F06 范围证明: 缺陷C 仍在 (归一化未动)
  TC-F07 范围证明: 缺陷D 仍在 (臂差表未动)
  TC-F08 对照: 修复前基线仍复现 A (证明差异来自本次修复)
  TC-F09 确定性: 同种子重复一致
  TC-F10 范围证明: 未动函数 AST 与基线逐字一致

用法: python3 test_swing_defectA_fix.py   (全过 exit 0)
"""
import ast
import sys

import probe_swing_infinite_rotation as P

BASELINE = '/home/zhuay/yx_planning_ws/simple_exec_ws/src/simple_traj_exec/tests/baseline/action_fused_node_prefix.py'
P2 = 'SWingfeedforwardpdcontroller'
P4 = 'dzh_add_4_swing_state_contorll_function'
LAG = dict(vmax=20.0, tau=0.4, delay=0.3)
RESULTS = []


def build(path):
    # [批I] 统一入口: live 版自动纳入新 helper, baseline 回退旧名单
    funcs, ns, nodes = P.extract_controller_funcs(path)
    uf, _, un = P.extract_funcs(P.UTIL_SRC, ['angle_diff2normal_area'])
    funcs.update(uf)
    nodes.update(un)
    ns['angle_diff2normal_area'] = uf['angle_diff2normal_area']
    for fn in funcs.values():
        fn.__globals__.update(ns)
    return funcs, nodes, P.collect_self_attrs(nodes)


FUNCS, NODES, ATTRS = build(P.NODE_SRC)
BFUNCS, BNODES, BATTRS = build(BASELINE)


def record(tc, name, expect, ok, actual):
    RESULTS.append((tc, name, expect, ok, actual))
    print('[%s] %s %s | 预期: %s | 实测: %s' % ('PASS' if ok else 'FAIL', tc, name, expect, actual))


def sim(funcs, attrs, ctrl=P2, target=350.0, flag=True, start=100.0, rec=100.0, **kw):
    return P.run_scenario(funcs, attrs, 'tc', ctrl, target, flag, start, rec_target=rec, **kw)


def main():
    print('=' * 110)
    print('缺陷A 修复后回归 | _live=修复后节点 | baseline=修复前副本 | 对象/判定同复现套件')
    print('=' * 110)

    cnt = 0
    t0 = e0 = None
    for sd in range(10):
        r = sim(FUNCS, ATTRS, seed=sd, **LAG)
        if sd == 0:
            t0, e0 = r['turns'], r['final_err']
        cnt += (r['turns'] <= 1.0 and r['final_err'] < 5.0)
    record('TC-F01', '修复后A几何(大延迟,10种子)', '10/10 不跑飞(圈<=1,误差<5)',
           cnt == 10, '%d/10 收敛; seed0 圈=%.2f 误差=%.2f' % (cnt, t0, e0))

    cnt = 0
    for sd in range(10):
        r = sim(FUNCS, ATTRS, seed=sd)
        cnt += (r['turns'] <= 1.0)
    record('TC-F02', '修复后A几何(小延迟,10种子)', '10/10 圈<=1', cnt == 10, '%d/10' % cnt)

    r = sim(FUNCS, ATTRS, target=30.0, seed=0)
    ok = r['mean_u_tail'] < 80.0 and r['final_err'] < 3.0
    record('TC-F03', '修复后B几何(目标30)', '收敛(末|u|<80,误差<3)',
           ok, '末|u|=%.0f 误差=%.2f' % (r['mean_u_tail'], r['final_err']))

    r = sim(FUNCS, ATTRS, ctrl=P4, seed=0, **LAG)
    ok = r['turns'] <= 1.0 and r['final_err'] < 5.0
    record('TC-F04', '修复后P4 A几何(大延迟)', '不跑飞',
           ok, '圈=%.2f 误差=%.2f' % (r['turns'], r['final_err']))

    r = sim(FUNCS, ATTRS, ctrl=P4, rec=350.0, seed=0)
    ok = r['mean_u_tail'] < 80.0 and r['final_err'] < 1.0
    record('TC-F05', '对照P4正常几何', '仍收敛',
           ok, '末|u|=%.0f 误差=%.2f' % (r['mean_u_tail'], r['final_err']))

    r = sim(FUNCS, ATTRS, ctrl=P4, rec=370.0, wxref=370.0, seed=0)
    # [批II T1] 入口已统一 %360(oriDeviceTrajCallback), 实机不再出现越界 wxref;
    # 本例直接给控制器 stub 喂 370(绕过回调), 故仍复现别名错停 —— 证明修复在入口而非控制器
    record('TC-F06', '范围证明:缺陷C 在控制器直喂越界值时仍在', '仍错停(入口已归一化, 实机不再出现)',
           r['outcome'] == 'wrong_stop', 'outcome=%s' % r['outcome'])

    bad = False
    for n in ast.walk(NODES[P4]):
        if (isinstance(n, ast.Call) and isinstance(n.func, ast.Name)
                and n.func.id == 'interpolate' and len(n.args) == 3
                and isinstance(n.args[0], ast.Name) and n.args[0].id == 'armdiff_anglepid4'):
            bad = (isinstance(n.args[2], ast.Name) and n.args[2].id == 'gentle_swing_output')
    record('TC-F07', '范围证明:缺陷D仍在', '臂差仍误用回转表(未动)', bad, '误用=%s' % bad)

    cnt = 0
    for sd in range(10):
        r = sim(BFUNCS, BATTRS, seed=sd, **LAG)
        cnt += (r['outcome'] == 'infinite')
    record('TC-F08', '对照:修复前基线仍复现A', '>=8/10 infinite', cnt >= 8, '%d/10 infinite' % cnt)

    r1 = sim(FUNCS, ATTRS, seed=3, **LAG)
    r2 = sim(FUNCS, ATTRS, seed=3, **LAG)
    ok = (r1['turns'] == r2['turns']) and (r1['mean_u_tail'] == r2['mean_u_tail'])
    record('TC-F09', '确定性', '同种子一致', ok, '圈 %.4f/%.4f' % (r1['turns'], r2['turns']))

    # [批II T1] oriDeviceTrajCallback / stage2_TrajCallback 已改为入口 %360 归一化,
    # 不再属于"未动函数"清单(其改动由 test_swing_batchII.py TC-B09 验收)
    # [批IV 问题1] update_integral_swing_control 已加抗积分饱和钳位(有意改动),
    #   按同一先例移出"未动"清单; 其改动由 test_swing_batchIV_antiwindup.py
    #   与 realcond/b3 闭环回放验收(范围封闭+累加器有界+超调下降).
    untouched = ['add_2_arm_state_contorll_function']
    _, _, nl = P.extract_funcs(P.NODE_SRC, untouched)
    _, _, nb = P.extract_funcs(BASELINE, untouched)
    same = all(ast.dump(nl[f]) == ast.dump(nb[f]) for f in untouched)
    record('TC-F10', '范围证明:未动函数零改动', 'AST逐字一致', same,
           '一致=%s (%s)' % (same, ','.join(untouched)))

    print('-' * 110)
    npass = sum(1 for r in RESULTS if r[3])
    print('合计: %d/%d PASS' % (npass, len(RESULTS)))
    for tc, name, expect, ok, actual in RESULTS:
        if not ok:
            print('  FAIL 明细: %s %s | %s' % (tc, name, actual))
    print('=' * 110)
    return 0 if npass == len(RESULTS) else 1


if __name__ == '__main__':
    sys.exit(main())