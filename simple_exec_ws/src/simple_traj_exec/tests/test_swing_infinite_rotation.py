#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""回转无限回转缺陷 复现测试套件 (真实执行, 非模拟结论).

原则(遵循工具层离线测试规范): 不修改节点运行时代码; 控制器逻辑经 AST 原样抽取,
消融实验仅在内存中对 AST 做变异或切断输入反馈, 节点源码零改动.

用例:
  TC-01 缺陷A 无限回转复现 (挖350/卸100/顺时针 + 大液压延迟, 10 种子)
  TC-02 缺陷A 几何依赖 (同几何小延迟, 10 种子多圈)
  TC-03 缺陷B 到位自激抖振 (普通目标30)
  TC-04 缺陷C 归一缺口 360° 错停 (参考370)
  TC-05 对照: 阶段4 同几何正常收敛
  TC-06 对照: 阶段2 逆时针几何正常收敛
  TC-07 消融: 切断速度反馈 → 缺陷B 应消失 (速度补偿是 B 的必要条件)
  TC-08 消融: 切断速度反馈 → 缺陷A 应仍在 (速度反馈不是 A 的必要条件)
  TC-09 消融: 同时剥离 ±360 移位 + 切速度反馈 → 缺陷A 应消失 (双因子联合必要)
  TC-10 阳性对照: 带符号最短路径 PD (修复方向) 应收敛
  TC-11 确定性: 同种子两次运行轨迹指标完全一致
  TC-12 静态断言: 缺陷D 臂差插值误用回转输出表 (代码事实)
  TC-13 静态断言: 缺陷C 归一化缺口 [360,540] (代码事实)
  TC-14 消融: 仅剥离 ±360 移位 → A 仍在 (速度补偿单独充分)

用法: python3 test_swing_infinite_rotation.py   (全过 exit 0)
"""
import ast
import sys

import probe_swing_infinite_rotation as P

# [批I] 统一入口抽取(本套件为缺陷复现套件, 按惯例以 PROBE_NODE_SRC=baseline 运行)
FUNCS, NS, NODES = P.extract_controller_funcs(P.NODE_SRC)
UF, _, UN = P.extract_funcs(P.UTIL_SRC, ['angle_diff2normal_area'])
FUNCS.update(UF)
NODES.update(UN)
NS['angle_diff2normal_area'] = UF['angle_diff2normal_area']
for _fn in FUNCS.values():
    _fn.__globals__.update(NS)
ATTRS = P.collect_self_attrs(NODES)

P2 = 'SWingfeedforwardpdcontroller'
P4 = 'dzh_add_4_swing_state_contorll_function'
LAG = dict(vmax=20.0, tau=0.4, delay=0.3)   # 真实级液压延迟假设
RESULTS = []


def record(tc, name, kind, expect, ok, actual):
    RESULTS.append((tc, name, kind, expect, ok, actual))
    print('[%s] %s %s | 预期: %s | 实测: %s' % ('PASS' if ok else 'FAIL', tc, name, expect, actual))


def sim(ctrl=P2, target=350.0, flag=True, start=100.0, rec=100.0, funcs=None, **kw):
    return P.run_scenario(funcs or FUNCS, ATTRS, 'tc', ctrl, target, flag, start,
                          rec_target=rec, **kw)


def strip_shift(node):
    """消融变异: amendment = current ± 360 → amendment = current (仅内存 AST).
    针对 baseline 的内联嵌套守卫形式; live 版已换为纯函数复刻, 本消融不适用(套件按 baseline 运行)."""
    if node.name != P2:
        return
    for n in ast.walk(node):
        if (isinstance(n, ast.Assign) and len(n.targets) == 1
                and isinstance(n.targets[0], ast.Attribute)
                and n.targets[0].attr == 'amendment_current_angle_swing'
                and isinstance(n.value, ast.BinOp)
                and isinstance(n.value.op, (ast.Add, ast.Sub))
                and isinstance(n.value.right, ast.Constant)
                and n.value.right.value == 360):
            n.value = n.value.left


def fixed_pd(stub):
    """阳性对照: 带符号最短路径差 PD (修复方向原型)."""
    e = P.shortest(stub.wxref_swing_angle - stub.current_angle_swing_)
    u = 30.0 * e - 10.0 * stub.current_velovity_swing_
    stub.u_swing_fused_ = max(-1000.0, min(1000.0, u))


def main():
    print('=' * 110)
    print('回转无限回转缺陷复现测试 | 控制器=节点源码 AST 原样抽取 | 对象=一阶惯性+纯延迟+360wrap | dt=0.1s')
    print('=' * 110)

    # TC-01 缺陷A 无限回转
    cnt = 0
    t0 = None
    for sd in range(10):
        r = sim(seed=sd, **LAG)
        t0 = r['turns'] if sd == 0 else t0
        cnt += (r['outcome'] == 'infinite')
    record('TC-01', '缺陷A 无限回转(大延迟,10种子)', '闭环仿真', '>=8/10 永不收敛',
           cnt >= 8, '%d/10 infinite; seed0 圈数=%.2f' % (cnt, t0))

    # TC-02 缺陷A 几何依赖(小延迟多圈)
    cnt = 0
    for sd in range(10):
        r = sim(seed=sd)
        cnt += (r['turns'] > 1.0)
    record('TC-02', '缺陷A 多圈旋转(小延迟,10种子)', '闭环仿真', '>=8/10 圈数>1',
           cnt >= 8, '%d/10 多圈' % cnt)

    # TC-03 缺陷B 自激抖振
    r = sim(target=30.0, seed=0)
    ok = r['mean_u_tail'] > 100.0 and r['final_err'] < 10.0
    record('TC-03', '缺陷B 到位自激抖振(目标30)', '闭环仿真', '末|u|>100 且 末误差<10',
           ok, '末|u|=%.0f 末误差=%.2f' % (r['mean_u_tail'], r['final_err']))

    # TC-04 缺陷C 错停
    r = sim(ctrl=P4, target=350.0, rec=370.0, wxref=370.0, seed=0)
    record('TC-04', '缺陷C 归一缺口错停(参考370)', '闭环仿真', '停在别名角(wrong_stop)',
           r['outcome'] == 'wrong_stop', 'outcome=%s 距意图目标=%.1f°' % (r['outcome'], r['final_err']))

    # TC-05 对照 阶段4
    r = sim(ctrl=P4, target=350.0, rec=350.0, seed=0)
    ok = r['mean_u_tail'] < 80.0 and r['final_err'] < 1.0
    record('TC-05', '对照: 阶段4 同几何', '闭环仿真', '收敛(末|u|<80, 误差<1)',
           ok, '末|u|=%.0f 误差=%.2f' % (r['mean_u_tail'], r['final_err']))

    # TC-06 对照 阶段2 逆时针
    r = sim(flag=False, seed=0)
    ok = r['mean_u_tail'] < 80.0 and r['final_err'] < 1.0
    record('TC-06', '对照: 阶段2 逆时针几何', '闭环仿真', '收敛',
           ok, '末|u|=%.0f 误差=%.2f' % (r['mean_u_tail'], r['final_err']))

    # TC-07 消融 切速度反馈 → B 消失
    r = sim(target=30.0, seed=0, feed_velocity=False)
    ok = r['mean_u_tail'] < 80.0 and r['final_err'] < 1.0
    record('TC-07', '消融: 切速度反馈后目标30', '闭环仿真', 'B 消失(收敛)',
           ok, '末|u|=%.0f 误差=%.2f' % (r['mean_u_tail'], r['final_err']))

    # TC-08 消融 切速度反馈 → A 仍在
    r = sim(seed=0, feed_velocity=False, **LAG)
    record('TC-08', '消融: 切速度反馈后挖350大延迟', '闭环仿真', 'A 仍在(圈数>1)',
           r['turns'] > 1.0, '圈数=%.2f outcome=%s' % (r['turns'], r['outcome']))

    # TC-09 消融 双因子联合 (剥离移位 + 切速度反馈) → A 消失
    pf, pns, pn = P.extract_controller_funcs(P.NODE_SRC, transform=strip_shift)
    pf.update(UF)
    pns['angle_diff2normal_area'] = UF['angle_diff2normal_area']
    for fn in pf.values():
        fn.__globals__.update(pns)
    r = P.run_scenario(pf, ATTRS, 'tc', P2, 350.0, True, 100.0, rec_target=100.0,
                       seed=0, feed_velocity=False, **LAG)
    ok = r['turns'] <= 1.0
    record('TC-09', '消融: 剥离移位+切速度反馈(双因子)', '闭环仿真(AST变异)', 'A 消失(圈数<=1)',
           ok, '圈数=%.2f 误差=%.2f outcome=%s' % (r['turns'], r['final_err'], r['outcome']))

    # TC-14 消融 单因子: 仅剥离移位 → A 仍在 (速度补偿单独充分)
    r = P.run_scenario(pf, ATTRS, 'tc', P2, 350.0, True, 100.0, rec_target=100.0, seed=0, **LAG)
    record('TC-14', '消融: 仅剥离±360移位', '闭环仿真(AST变异)', 'A 仍在(圈数>1)',
           r['turns'] > 1.0, '圈数=%.2f outcome=%s' % (r['turns'], r['outcome']))

    # TC-10 阳性对照 修复方向 PD
    r = sim(seed=0, ctrl_override=fixed_pd, **LAG)
    ok = r['mean_u_tail'] < 80.0 and r['final_err'] < 1.0
    record('TC-10', '阳性对照: 最短路径PD(修复方向)', '闭环仿真', '收敛',
           ok, '末|u|=%.0f 误差=%.2f 圈数=%.2f' % (r['mean_u_tail'], r['final_err'], r['turns']))

    # TC-11 确定性
    r1 = sim(seed=3, **LAG)
    r2 = sim(seed=3, **LAG)
    ok = (r1['turns'] == r2['turns']) and (r1['mean_u_tail'] == r2['mean_u_tail'])
    record('TC-11', '确定性: 同种子重复运行', '闭环仿真', '指标完全一致',
           ok, '圈数 %.4f/%.4f' % (r1['turns'], r2['turns']))

    # TC-12 静态 缺陷D
    bad = False
    for n in ast.walk(NODES[P4]):
        if (isinstance(n, ast.Call) and isinstance(n.func, ast.Name)
                and n.func.id == 'interpolate' and len(n.args) == 3
                and isinstance(n.args[0], ast.Name) and n.args[0].id == 'armdiff_anglepid4'):
            bad = (isinstance(n.args[2], ast.Name) and n.args[2].id == 'gentle_swing_output')
    record('TC-12', '静态: 臂差插值误用回转输出表', 'AST断言', '缺陷存在(误用gentle_swing_output)',
           bad, 'armdiff 插值输出表=%s' % ('gentle_swing_output(误)' if bad else '其它'))

    # TC-13 静态 缺陷C (实际变量为 wxref_limit_swing_angle, L813-820)
    src = open(P.NODE_SRC, encoding='utf-8').read()
    gap = ('if self.wxref_limit_swing_angle > 540:' in src
           and 'wxref_limit_swing_angle%360' not in src
           and 'wxref_swing_angle%360' not in src)
    record('TC-13', '静态: 归一化缺口[360,540]', '源码断言', '缺口存在(仅单步±360, 无%360)',
           gap, '仅判>540/<-180=%s' % gap)

    print('-' * 110)
    npass = sum(1 for r in RESULTS if r[4])
    print('合计: %d/%d PASS' % (npass, len(RESULTS)))
    for tc, name, kind, expect, ok, actual in RESULTS:
        if not ok:
            print('  FAIL 明细: %s %s | %s' % (tc, name, actual))
    print('=' * 110)
    return 0 if npass == len(RESULTS) else 1


if __name__ == '__main__':
    sys.exit(main())