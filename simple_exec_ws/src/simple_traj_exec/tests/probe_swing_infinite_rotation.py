#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""离线探针: 复现 action_fused_node 回转无限回转缺陷.

方法: 用 AST 从旧节点源码原样抽取以下函数(逐字一致, 非重新实现):
  - interpolate / randomnumber                      (action_fused_node.py)
  - SWingfeedforwardpdcontroller                    (阶段2回转控制器)
  - dzh_add_4_swing_state_contorll_function         (阶段4/5回转控制器)
  - update_integral_swing_control                   (回转积分)
  - angle_diff2normal_area                          (utils/angle_unwrapping.py)
接简化液压对象闭环: u -> 一阶惯性(tau) + 纯延迟(delay) -> 速度 -> 积分角度(mod 360).
对象参数为假设值(声明于 SCENARIO 默认), 缺陷复现不依赖其精确性.

判定:
  infinite  = 60s 内累计转角 > 2 圈 且 末段未收敛  => 无限回转复现
  converged = 末 2s 最短路径误差 < 1° 且 |v| < 0.5°/s
  frozen    = 末 200 帧 amendment 标准差 == 0 且 期间机器在动 (原因1指纹)
              ⚠ 适用边界: 批III B2 起 amendment 已整体退场(节点代码引用清零),
                该指纹失去载体 → 本探针对 B2 及之后的节点自动置 frozen=False
                并给出 amend_tracked=False, 不再输出假阳性. 只有 pre-B2 节点
                (含 PROBE_NODE_SRC=baseline 副本)才计算该指纹.
                原因1(解缠角冻结)本身已由批II 方向意图+批III M1 从结构上消除,
                不再需要该指纹; 收敛/圈数/末|u| 判定不依赖它.

用法: python3 probe_swing_infinite_rotation.py
"""
import ast
import math
import os
import random
import types
from collections import deque

# 可用环境变量 PROBE_NODE_SRC 指向修复前基线副本, 用于修复前/后对照
NODE_SRC = os.environ.get(
    'PROBE_NODE_SRC',
    '/home/zhuay/yx_planning_ws/src/action_fused_pyws/src/action_fused_pynode/src/exca200_action_pyfused/action_fused_node.py')
UTIL_SRC = '/home/zhuay/yx_planning_ws/src/action_fused_pyws/src/action_fused_pynode/src/exca200_action_pyfused/utils/angle_unwrapping.py'

WANT_FUNCS = [
    'interpolate', 'randomnumber',
    'SWingfeedforwardpdcontroller',
    'dzh_add_4_swing_state_contorll_function',
    'update_integral_swing_control',
]

# [批I] live 版新增模块级 helper; baseline 副本无此者, 抽取时自动回退
# [批II] swing_error_with_intent(五键版) 已被 swing_error_by_direction(方向意图+一次性锁存) 取代;
# 两个名字都列入以便对照历史中间态(按源码实际存在过滤)
LIVE_HELPERS = ['swing_error_by_direction', 'swing_error_with_intent',
                'swing_amendment_equiv', 'swing_ref_end_norm']
# [批III B2] swing_amendment_equiv / swing_ref_end_norm 已从节点删除, 上面的
#   "按源码实际存在过滤"使其自动剔除(不会 RuntimeError), 无需改名单 —— 保留名字
#   是为了仍能对 pre-B2 的历史版本/baseline 副本做对照抽取.


def extract_controller_funcs(path, transform=None):
    """控制器函数抽取统一入口(单一来源名单): live 版含新 helper;
    baseline/中间态按源码实际存在的 helper 逐个纳入(缺失则剔除, 避免回退后 NameError)."""
    with open(path, 'r', encoding='utf-8') as f:
        tree = ast.parse(f.read())
    have = {n.name for n in tree.body if isinstance(n, ast.FunctionDef)}
    helpers = [h for h in LIVE_HELPERS if h in have]
    return extract_funcs(path, WANT_FUNCS + helpers, transform=transform)


def extract_funcs(path, names, transform=None):
    """AST 原样抽取函数定义, 返回 {name: function} (执行于共享命名空间).
    transform: 可选 ast.FunctionDef 变异回调(仅用于消融实验, 不落地修改节点源码)."""
    with open(path, 'r', encoding='utf-8') as f:
        tree = ast.parse(f.read())
    ns = {'random': random, 'math': math, 'print': lambda *a, **k: None,
          'Pose': object, 'Point': object, 'Quaternion': object, 'Bool': object,
          'Float64': object, 'Float32': object, 'String': object}
    out = {}
    nodes = {}
    # [批I] 模块级数值常量一并注入 ns (如 SWING_FAST_FRAC/SWING_FAST_VCAP), 保持单一来源
    const_body = [n for n in tree.body if isinstance(n, ast.Assign)
                  and all(isinstance(t, ast.Name) for t in n.targets)
                  and (isinstance(n.value, ast.Constant)
                       or (isinstance(n.value, ast.UnaryOp) and isinstance(n.value.operand, ast.Constant)))]
    exec(compile(ast.Module(body=const_body, type_ignores=[]), path, 'exec'), ns)
    candidates = [n for n in tree.body if isinstance(n, ast.FunctionDef)]
    for cls in tree.body:
        if isinstance(cls, ast.ClassDef):
            candidates += [m for m in cls.body if isinstance(m, ast.FunctionDef)]
    for node in candidates:
        if isinstance(node, ast.FunctionDef) and node.name in names:
            if transform is not None:
                transform(node)
            mod = ast.Module(body=[node], type_ignores=[])
            exec(compile(mod, path, 'exec'), ns)
            out[node.name] = ns[node.name]
            nodes[node.name] = node
    missing = set(names) - set(out)
    if missing:
        raise RuntimeError('抽取失败: %s' % missing)
    return out, ns, nodes


def collect_self_attrs(nodes):
    attrs = set()
    for node in nodes.values():
        for n in ast.walk(node):
            if isinstance(n, ast.Attribute) and isinstance(n.value, ast.Name) and n.value.id == 'self':
                attrs.add(n.attr)
    return attrs


def make_stub(funcs, attrs):
    stub = types.SimpleNamespace()
    for a in attrs:
        setattr(stub, a, 0.0)
    stub.swing_clockwise_switch = False
    stub.record_4_swing_clockwise_switch = False
    stub.seqactionmode = 4
    for name in ('update_integral_swing_control',):
        setattr(stub, name, types.MethodType(funcs[name], stub))
    return stub


def shortest(diff):
    return (diff + 180.0) % 360.0 - 180.0


DT = 0.1  # 10Hz, 与节点 publish_10hz_task 一致


def run_scenario(funcs, attrs, name, ctrl_name, target, flag, start,
                 wxref=None, rec_target=None, rec_start=None,
                 vmax=15.0, tau=0.15, delay=0.1, dur=120.0, seed=0,
                 feed_velocity=True, ctrl_override=None):
    random.seed(seed)  # 节点 randomnumber() 无种子, 探针固定种子保证可复现
    stub = make_stub(funcs, attrs)
    ctrl = ctrl_override if ctrl_override is not None else funcs[ctrl_name]
    wxref = target if wxref is None else wxref
    rec_target = target if rec_target is None else rec_target
    rec_start = start if rec_start is None else rec_start
    # 阶段入口快照 (复刻 run() 中阶段切换时的记录行为)
    stub.swing_clockwise_switch = flag
    stub.wxref_swing_angle = wxref
    stub.record_4_wxref_swing_angle = rec_target
    stub.record_4_current_angle_swing_end = rec_start
    stub.record_2_wxref_swing_angle = rec_target
    stub.record_2_current_angle_swing_end = rec_start
    stub.truck_swive_data_angle = target
    # 保真: amendment 继承上一阶段末帧残值(≈阶段入口时机器角), 而非 0
    # [批III B2] 仅当被测节点仍引用该属性时才注入, 避免给已退场的节点凭空造属性.
    #   attrs 由 collect_self_attrs 从被测源码收集 → 属性存在性等价于"节点仍有代码引用".
    amend_tracked = 'amendment_current_angle_swing' in attrs
    if amend_tracked:
        stub.amendment_current_angle_swing = start
    stub.wxref_arm_angle = 0.0
    stub.current_angle_arm_ = 0.0   # 臂差=0, 隔离原因5
    stub.current_angle_boom_ = 30.0
    stub.seqactionmode = 4 if ctrl_name.startswith('dzh') else 2

    q = start % 360.0
    v = 0.0
    travel = 0.0
    n_delay = max(1, int(round(delay / DT)))
    pipe = deque([0.0] * n_delay)
    hist_q, hist_amend, hist_u, hist_err, hist_dq = [], [], [], [], []
    steps = int(dur / DT)
    for i in range(steps):
        stub.current_angle_swing_ = q
        stub.current_velovity_swing_ = (-v if feed_velocity else 0.0)  # 镜像实机: /Swing_topic.y 与角度增量反向 (bag 694/698 证实)
        ctrl(stub)
        u = max(-1000.0, min(1000.0, stub.u_swing_fused_))
        pipe.append(u)
        u_d = pipe.popleft()
        v_tgt = u_d / 1000.0 * vmax
        v += (v_tgt - v) * DT / tau
        dq = v * DT
        travel += dq
        q = (q + dq) % 360.0
        hist_q.append(q)
        hist_amend.append(getattr(stub, 'amendment_current_angle_swing', start))
        hist_u.append(u)
        hist_err.append(abs(shortest(target - q)))
        hist_dq.append(dq)
    tail = int(2.0 / DT)
    converged = (max(hist_err[-tail:]) < 1.0) and (abs(v) < 0.5)
    turns = abs(travel) / 360.0
    amend_tail = hist_amend[-200:]
    mean_amend = sum(amend_tail) / len(amend_tail)
    amend_std = math.sqrt(sum((x - mean_amend) ** 2 for x in amend_tail) / len(amend_tail))
    moving = abs(sum(hist_dq[-200:])) > 5.0
    # [批III B2] 节点不再写 amendment 时 amend_std 恒为 0, 直接沿用旧式会假阳性 →
    #   加 amend_tracked 前置条件(pre-B2 节点行为逐字不变).
    frozen = amend_tracked and (amend_std < 1e-9) and moving
    mean_u_tail = sum(abs(x) for x in hist_u[-int(10 / DT):]) / int(10 / DT)
    alias_err = abs(shortest(wxref - q))
    # 四态结果: infinite=持续旋转不收敛; wrong_stop=停在别名角(差~360°);
    #          hunting=到位但持续抖振/极限环(自激); settled=正常收敛
    if turns > 1.0 and mean_u_tail > 100.0:
        outcome = 'infinite'
    elif mean_u_tail < 80.0 and alias_err < 2.0 and hist_err[-1] > 5.0:
        outcome = 'wrong_stop'
    elif hist_err[-1] < 1.0 and mean_u_tail < 80.0:
        outcome = 'settled'
    else:
        outcome = 'hunting'
    return {
        'name': name, 'turns': turns, 'converged': converged, 'frozen': frozen,
        'mean_u_tail': mean_u_tail, 'outcome': outcome,
        'final_err': hist_err[-1], 'alias_err': alias_err, 'amend_std': amend_std,
        'amend_tracked': amend_tracked,
        'amend_head': hist_amend[:3], 'q_head': hist_q[:3],
    }


def main():
    # [批I] 统一入口: live 版自动纳入新 helper, baseline 回退旧名单
    funcs, ns, nodes = extract_controller_funcs(NODE_SRC)
    util_funcs, _, util_nodes = extract_funcs(UTIL_SRC, ['angle_diff2normal_area'])
    funcs.update(util_funcs)
    nodes.update(util_nodes)
    ns['angle_diff2normal_area'] = util_funcs['angle_diff2normal_area']
    # 让抽取函数体内的全局名指向共享 ns (exec 时已绑定 ns, 此处补齐互引)
    for fn in funcs.values():
        fn.__globals__.update(ns)
    attrs = collect_self_attrs(nodes)

    P2 = 'SWingfeedforwardpdcontroller'
    P4 = 'dzh_add_4_swing_state_contorll_function'
    scenarios = [
        # name, ctrl, target, flag, start, kwargs, expect_predicate
        ('S1 阶段2 挖350 卸100 顺时针', P2, 350.0, True, 100.0,
         dict(rec_target=100.0), 'laps'),
        ('S1c 阶段2 挖350 卸100 大液压延迟', P2, 350.0, True, 100.0,
         dict(rec_target=100.0, vmax=20.0, tau=0.4, delay=0.3), 'infinite'),
        ('S1b 阶段2 挖350 卸350 顺时针', P2, 350.0, True, 100.0,
         dict(rec_target=350.0), 'hunting'),
        ('S2 阶段2 挖350 卸100 逆时针', P2, 350.0, False, 100.0,
         dict(rec_target=100.0), 'calm'),
        ('S3 阶段2 挖30 卸100 顺时针(对照)', P2, 30.0, True, 100.0,
         dict(rec_target=100.0), 'hunting'),
        ('S4 阶段2 挖350 卸340 起点340', P2, 350.0, True, 340.0,
         dict(rec_target=340.0), 'hunting'),
        ('S5 阶段4 目标350 顺时针(对照)', P4, 350.0, True, 100.0,
         dict(rec_target=350.0), 'calm'),
        ('S6 阶段4 参考370(归一缺口)', P4, 350.0, True, 100.0,
         dict(wxref=370.0, rec_target=370.0), 'wrong_stop'),
        ('S7 阶段2 挖5 起点350 大延迟', P2, 5.0, True, 350.0,
         dict(rec_target=100.0, vmax=25.0, tau=0.3, delay=0.2), 'hunting'),
    ]

    def hit(pred, r):
        if pred == 'laps':
            return r['turns'] > 1.0
        if pred == 'hunting':
            return r['mean_u_tail'] > 100.0 and r['final_err'] < 10.0
        if pred == 'calm':
            return r['mean_u_tail'] < 80.0 and r['final_err'] < 1.0
        if pred == 'wrong_stop':
            return r['outcome'] == 'wrong_stop'
        if pred == 'infinite':
            return r['outcome'] == 'infinite'
        return False
    print('=' * 100)
    print('离线闭环探针: 旧节点回转逻辑原样抽取 + 简化液压对象 (dt=%.2fs, 默认 vmax=15°/s, tau=0.15s, delay=0.1s)' % DT)
    print('=' * 100)
    # [批III B2] 显式告知 amendment 指纹是否适用, 避免把 frozen=False 误读为"原因1已验证不存在"
    _tracked = 'amendment_current_angle_swing' in attrs
    print('amendment 冻结指纹适用性: %s' % (
        '适用(被测节点仍引用 amendment)' if _tracked else
        '不适用(批III B2 起 amendment 已退场) → frozen 恒为 False, 不代表已验证'))
    results = []
    for name, ctrl, target, flag, start, kw, expect in scenarios:
        r = run_scenario(funcs, attrs, name, ctrl, target, flag, start, **kw)
        r['expect'] = expect
        results.append(r)
        print('%-32s 圈数=%6.2f 结果=%-10s 冻结=%-5s 末10s平均|u|=%6.1f 末误差=%6.2f 别名误差=%5.2f'
              % (r['name'], r['turns'], r['outcome'], r['frozen'], r['mean_u_tail'], r['final_err'], r['alias_err']))
    print('-' * 100)
    ok = True
    for r in results:
        h = hit(r['expect'], r)
        ok = ok and h
        print('[%s] %s (预期=%s, 实际=%s, 圈数=%.2f, 末|u|=%.0f)' % ('符合' if h else '不符', r['name'], r['expect'], r['outcome'], r['turns'], r['mean_u_tail']))
    print('-' * 100)
    # 多种子扫描: S1 几何下永不收敛(无限回转)的比例 —— 解释实机"有时转圈有时不转"
    inf_cnt = 0
    laps_cnt = 0
    for sd in range(10):
        rr = run_scenario(funcs, attrs, 'sweep', P2, 350.0, True, 100.0, rec_target=100.0, seed=sd)
        if rr['outcome'] == 'infinite':
            inf_cnt += 1
        if rr['turns'] > 1.0:
            laps_cnt += 1
    print('S1 几何 10 种子扫描: 多圈旋转(>1圈) %d/10, 120s 内永不收敛 %d/10' % (laps_cnt, inf_cnt))
    ok = ok and (laps_cnt >= 5)
    inf2 = 0
    for sd in range(10):
        rr = run_scenario(funcs, attrs, 'sweep2', P2, 350.0, True, 100.0,
                          rec_target=100.0, vmax=20.0, tau=0.4, delay=0.3, seed=sd)
        if rr['outcome'] == 'infinite':
            inf2 += 1
    print('S1 几何+大液压延迟(tau=0.4s,delay=0.3s) 10 种子: 120s 永不收敛(无限回转) %d/10' % inf2)
    ok = ok and (inf2 >= 3)
    print('-' * 100)
    print('缺陷A 多圈/无限回转: S1 固定种子 120s 转 %.2f 圈; 扫描多圈比例 %d/10' % (results[0]['turns'], laps_cnt))
    print('缺陷B 到位自激抖振: S1b/S3/S4/S7 末10s平均|u| = %s' %
          ', '.join('%.0f' % r['mean_u_tail'] for r in results if r['expect'] == 'hunting'))
    r6 = next(r for r in results if r['name'].startswith('S6'))
    print('缺陷C 360°错停: S6 参考370 → 停在别名角, 距意图目标 %.1f°' % r6['final_err'])
    print('=' * 100)
    print('总结论: %s' % ('三类缺陷闭环复现成立 (A多圈/无限回转 / B自激抖振 / C归一缺口错停), 对照S4/S5正常' if ok else '存在与预期不符场景, 需人工复核'))
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())