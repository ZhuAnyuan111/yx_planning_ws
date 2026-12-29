#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""批II (角度范围归一化 + 上游回转方向意图 + 20° 一次性锁存) 验收套件 —— 真实执行.

需求(用户原话): "上游不允许发超出 0,360 范围的值, 在我的代码里也要把这个角度范围限制住;
  接受上游回转方向的意图, 大角度时按照回转方向动; 当回转误差在 20 度以内时, 切换到最小角度,
  不使用上游的回转方向." 澄清后语义: **同一次转动开始时**若 |误差|>20° 且上游方向与最短路径
  相反 → 沿上游方向走长边; 回转过程中一旦进入 20° → 改最短路径且**本次转动内不再回长边**.

被测: live action_fused_node.py 的 swing_error_by_direction / normalize_angle / P2 / P4 调用点.
oracle 一律独立实现(不复用被测代码), 闭环对象与判定沿用 probe_swing_infinite_rotation.

用例:
  TC-B01 单元: 起始判定真值表(|e0|>20 且方向相反才长边; arc 符号/幅值; 20° 边界)
  TC-B02 单元: 一次性锁存(进入20°后永久解除, 本次转动内不回长边)
  TC-B03 单元: 切换点连续性(长边→最短无 360° 跳变, 逐帧增量<=步长)
  TC-B04 单元: 超调回收(越过目标后返回最短路径差, 不命令整圈)
  TC-B05 单元: 粗大跳变兜底(|e_long|>|arc|+3 钳到|arc|保长边方向, 不回最短翻号; restart 帧豁免)
  TC-B06 单元: phase5 allow_long=False 网格恒最短
  TC-B07 单元: 非有限/极端值不阻塞且回退最短(与 angle_diff2normal_area 同值)
  TC-B08 单元: 起始判定用 ref_raw, ±1.5 抖动不改变 20° 边界判定
  TC-B09 单元+静态: normalize_angle 全归一化(含 C 缺口 540→180) + 8 个入口已包裹
  TC-B10 控制器: restart 语义(目标跳变>10° 重判 / 连续微变不重判 / 锁存解除后不复活)
  TC-B11 控制器: 锁存不跨阶段泄漏(计数器归零→必重判, 故 run() 无需额外清零)
  TC-B12 闭环: 长边 honoring 收敛且行程≈|arc|/360(P2/P4 多几何)
  TC-B13 闭环: 最短路径工况零回归(与 allow_long=False 消融版 u/q 逐位全等)
  TC-B14 静态: 调用点契约(2 处/实参 7,8/三元组解包/prev 更新/常量值/旧函数零引用)
  TC-B15 闭环+控制器: 长边快慢中点按实际弧长(P2 0.65 / P4 percent) + 旧公式快慢错位反证
  TC-B16 闭环: 最短路径模式 vs pre_batchI 备份 u/q 逐位零回归
  TC-B17 单元(真实回调): 8 个入口×11 值动态执行, 目标属性∈[0,360); 旧版越界缺口对照复现
  TC-B18 控制器: P4 长边 percent 分档(7 弧长) + 分界两侧 |u| 跳变
  TC-B19 控制器: 非有限值端到端(入口透传 → P2/P4 无异常且回退最短, 新旧对照)

用法: python3 test_swing_batchII.py   (全过 exit 0)
"""
import ast
import math
import os
import random
import signal
import subprocess
import sys
import types
from collections import deque

import probe_swing_infinite_rotation as P

OLD = '/home/zhuay/yx_planning_ws/src/action_fused_pyws/backup/action_fused_node_pre_batchI_20261124.py'
NEW = P.NODE_SRC
P2 = 'SWingfeedforwardpdcontroller'
P4 = 'dzh_add_4_swing_state_contorll_function'
HELPER = 'swing_error_by_direction'
LOCK_DEG = 20.0
RETARGET_DEG = 10.0
ARC_TOL = 3.0
DT = 0.1
RESULTS = []
HIST = []   # [批III M1] 历史断言: 前提已被后续批次有意变更, 保留展示但不计入验收门禁


def record(tc, name, kind, expect, ok, actual, hist=False):
    """hist=True: 历史断言。其前提已被后续批次的**有意行为变更**推翻,
    保留运行与展示以供追溯, 但不计入 PASS/FAIL 合计(避免用失效断言掩盖或误报)."""
    if hist:
        HIST.append((tc, name, kind, expect, ok, actual))
        print('[HIST] %s %s | 原预期(前提已失效): %s | 实测: %s'
              % (tc, name, expect, actual))
        return
    RESULTS.append((tc, name, kind, expect, ok, actual))
    print('[%s] %s %s | 预期: %s | 实测: %s'
          % ('PASS' if ok else 'FAIL', tc, name, expect, actual))


def build(path, transform=None):
    funcs, ns, nodes = P.extract_controller_funcs(path, transform=transform)
    uf, _, un = P.extract_funcs(P.UTIL_SRC, ['angle_diff2normal_area'])
    funcs.update(uf)
    nodes.update(un)
    ns['angle_diff2normal_area'] = uf['angle_diff2normal_area']
    for fn in funcs.values():
        fn.__globals__.update(ns)
    return funcs, ns, nodes, P.collect_self_attrs(nodes)


def force_short(node):
    """消融变换: 把两处调用的 allow_long 强制为 False(等效"只走最短路径").
    [批V] allow_long 移至第 10 参(index 9): P2 传 9 实参(需追加), P4 传 10 实参(改 index 9)."""
    for n in ast.walk(node):
        if (isinstance(n, ast.Call) and isinstance(n.func, ast.Name)
                and n.func.id == HELPER):
            if len(n.args) >= 10:
                n.args[9] = ast.copy_location(ast.Constant(value=False), n.args[9])
            else:
                n.args.append(ast.copy_location(ast.Constant(value=False), n))
    ast.fix_missing_locations(node)


FN, NSN, NN, AN = build(NEW)
FS, NSS, NS_S, AS_S = build(NEW, transform=force_short)
FL, NSL, NL, AL = build(OLD)

# [批III B2] amendment 已从 live 退场, 但 TC-B15 的"旧中点公式反证"仍需旧守卫逐帧取值.
# 做法: 从钉住的基准版(批III A 后, amendment 尚在)抽取**原纯函数**, 逐帧作用于
#   **新版闭环轨迹**—— 与原反证语义完全一致(旧公式在新轨迹上会如何误判),
#   而不是把断言降级为历史项. 基准钉 revision 而非 HEAD, 避免 B2 提交后失配.
LEGACY_REV = os.environ.get('B2_LEGACY_REV', '8c1192b')
_REPO = '/home/zhuay/yx_planning_ws'
_REL = ('src/action_fused_pyws/src/action_fused_pynode/src/'
        'exca200_action_pyfused/action_fused_node.py')
_LEGACY_SNAP = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                           '.legacy_guard_batchII_%d.py' % os.getpid())
# [提速B] 文件名含 pid: 多进程并行门禁时凡 import 本模块者都会执行 _load_legacy_guard,
#   共享同名文件会互删致 extract 失败→LEGACY_EQUIV=None(TC-B15/RG-08/09 假 FAIL).


def _load_legacy_guard():
    try:
        src = subprocess.check_output(
            ['git', '-C', _REPO, 'show', LEGACY_REV + ':' + _REL]).decode('utf-8')
        with open(_LEGACY_SNAP, 'w', encoding='utf-8') as f:
            f.write(src)
        fns, _, _ = P.extract_funcs(
            _LEGACY_SNAP, ['swing_amendment_equiv', 'swing_ref_end_norm'])
        return fns['swing_amendment_equiv'], fns['swing_ref_end_norm']
    except Exception:
        return None, None
    finally:
        if os.path.exists(_LEGACY_SNAP):
            os.remove(_LEGACY_SNAP)


LEGACY_EQUIV, LEGACY_NORM = _load_legacy_guard()


def legacy_amend(q_pre, s, ctrl_name, flag):
    """旧解缠守卫在机器角 q_pre 处的取值.
    键控: P2→record_4_wxref/record_4_current_angle_swing_end,
          P4→record_2_*—— 均为**上一阶段残值**(与旧节点逐字一致).
    基准版不可用时回退到 stub 上的 live 值(供旧节点对照运行)."""
    if LEGACY_EQUIV is None:
        return getattr(s, 'amendment_current_angle_swing', 0.0)
    k = 'record_4' if ctrl_name == P2 else 'record_2'
    return LEGACY_EQUIV(q_pre,
                        LEGACY_NORM(getattr(s, k + '_wxref_swing_angle')),
                        getattr(s, k + '_current_angle_swing_end'), flag)


def mirror_fast(node):
    """[批III A] 把快慢表型镜像到 self._probe_fast(仅探针, 不落地修改节点).
    原 TC-B15/B18 断言的中点变量 High_Slow_Switch_Values_4 已作为死变量删除,
    改为直接断言"表型判定" —— 与中点公式等价且更严格(逐例布尔全等).
    两条路径都覆盖: use_fast_* 赋值 与 表选择三元式 X = high if <cond> else slow."""
    tgt = {'use_fast_swing', 'use_fast_4'}

    def mir(st, expr):
        return ast.copy_location(ast.Assign(
            targets=[ast.Attribute(value=ast.Name(id='self', ctx=ast.Load()),
                                   attr='_probe_fast', ctx=ast.Store())],
            value=expr), st)

    def walk(body):
        out = []
        for st in body:
            for f in ('body', 'orelse', 'finalbody'):
                if hasattr(st, f) and isinstance(getattr(st, f), list):
                    setattr(st, f, walk(getattr(st, f)))
            out.append(st)
            if isinstance(st, ast.Assign) and len(st.targets) == 1:
                t0 = st.targets[0]
                if isinstance(t0, ast.Name) and t0.id in tgt:
                    out.append(mir(st, ast.Name(id=t0.id, ctx=ast.Load())))
                elif (isinstance(st.value, ast.IfExp)
                      and isinstance(st.value.body, ast.Name)
                      and isinstance(st.value.orelse, ast.Name)):
                    out.append(mir(st, st.value.test))
        return out

    node.body = walk(node.body)
    ast.fix_missing_locations(node)


FP, NSP, NP, AP = build(NEW, transform=mirror_fast)
F = FN[HELPER]
AD = FN['angle_diff2normal_area']
SHORT = lambda d: (d + 180.0) % 360.0 - 180.0
TREE = ast.parse(open(NEW, encoding='utf-8').read())


def same(a, b):
    if isinstance(a, float) and isinstance(b, float) and math.isnan(a) and math.isnan(b):
        return True
    return a == b


def trio_eq(got, want, tol=0.0):
    """tol>0 时允许浮点噪声(被测经 %360 往返, oracle 直接用 e0, 末位可差 1e-14)."""
    def eq(a, b):
        if same(a, b):
            return True
        return (tol > 0 and isinstance(a, float) and isinstance(b, float)
                and math.isfinite(a) and math.isfinite(b) and abs(a - b) <= tol)
    return (eq(got[0], want[0]) and bool(got[1]) == bool(want[1])
            and eq(got[2], want[2]))


def dir_oracle(ref, cur, flag, ref_raw, arc, lock, restart, allow_long=True):
    """独立 oracle: 不复用被测实现, 按需求语义直接推导."""
    es = SHORT((ref % 360.0) - (cur % 360.0))
    if not allow_long:
        return es, False, es
    if not (math.isfinite(ref) and math.isfinite(cur) and math.isfinite(ref_raw)):
        return es, False, es
    er = SHORT((ref_raw % 360.0) - (cur % 360.0))   # 阈值判定一律用无抖动误差
    if restart:
        if abs(er) > LOCK_DEG and ((er < 0) != bool(flag)):
            arc = er - 360.0 if er > 0.0 else er + 360.0
            lock = True
        else:
            arc, lock = er, False
    if lock:
        el = es
        if arc < 0.0 < es:
            el = es - 360.0
        elif arc > 0.0 > es:
            el = es + 360.0
        if abs(er) <= LOCK_DEG or (not restart and abs(el) > abs(arc) + ARC_TOL):
            return es, False, arc
        return el, True, arc
    return es, False, arc


def setup(funcs, attrs, phase, ref, flag, cur, counter=0, lock=False, arc=0.0,
          prev=None, rec_t=None, rec_s=None, amend=None, snap=None):
    s = P.make_stub(funcs, attrs)
    s.swing_clockwise_switch = flag
    s.wxref_swing_angle = ref
    s.ref_swing_angle = ref
    s.record_4_wxref_swing_angle = ref if rec_t is None else rec_t
    s.record_2_wxref_swing_angle = ref if rec_t is None else rec_t
    s.record_4_current_angle_swing_end = cur if rec_s is None else rec_s
    s.record_2_current_angle_swing_end = cur if rec_s is None else rec_s
    s.truck_swive_data_angle = ref % 360.0
    s.amendment_current_angle_swing = cur if amend is None else amend
    s.wxref_arm_angle = 0.0
    s.current_angle_arm_ = 0.0
    s.current_angle_boom_ = 30.0
    s.seqactionmode = phase
    s.current_angle_swing_ = cur
    s.current_velovity_swing_ = 0.0
    s.calculate_swing_speed_fast_slow_ = counter
    s.calculate_swing_speed_fast_slow_4 = counter
    s.swing_long_lock_ = lock
    s.swing_long_lock_4 = lock
    s.swing_arc_ = arc
    s.swing_arc_4 = arc
    # [批V] 恒 flag 单帧测试: prev_flag=flag → flag_changed=False(不触发趋近段重判);
    #   terminal 默认 False(未进终点). 与旧版锁存行为逐位一致.
    s.swing_dir_flag_prev_ = flag
    s.swing_dir_flag_prev_4 = flag
    s.swing_terminal_lock_ = False
    s.swing_terminal_lock_4 = False
    s.swing_ref_prev_ = ref if prev is None else prev
    s.swing_ref_prev_4 = ref if prev is None else prev
    if snap is not None:
        s.record_current_angle_swing_ = snap
        s.record_current_angle_swing_4 = snap
    return s


def step(funcs, attrs, phase, ref, flag, cur, **kw):
    """单步真实控制器, 返回 (e 或 None, lock, arc, prev)."""
    s = setup(funcs, attrs, phase, ref, flag, cur, **kw)
    (funcs[P2] if phase == 2 else funcs[P4])(s)
    if phase == 2:
        return s.dif_swing_angleadd, s.swing_long_lock_, s.swing_arc_, s.swing_ref_prev_
    return None, s.swing_long_lock_4, s.swing_arc_4, s.swing_ref_prev_4


def loop(funcs, attrs, ctrl_name, target, flag, start, vmax=15.0, tau=0.15,
         delay=0.1, dur=200.0, seed=0, rec_t=None, rec_s=None, swive=None):
    """闭环(对象/镜像速度/延迟与 P.run_scenario 同), 额外记录锁存与弧长轨迹.

    [批III M1] 新增 rec_t/rec_s/swive 覆盖(默认 None 保持原行为, 批II 用例不受影响):
      amendment 守卫键控的是**上一阶段**的 record_4(P2)/record_2(P4) 残值, 不是本阶段目标.
      实机 swing_slow.bag 实测: phase2 期间 record_4_wxref=29.473(而本阶段 wxref=267.976);
      phase4 期间 record_2_wxref=267.976(而本阶段 wxref=29.473), truck_swive=379.473→%360=19.473.
      不还原这些残值就无法复现 amendment 的解缠圈, 也就复现不出跨零慢表缺陷."""
    random.seed(seed)
    s = P.make_stub(funcs, attrs)
    s.swing_clockwise_switch = flag
    # [批V] 恒 flag 闭环: prev_flag=flag, terminal=False 起始(首帧 counter<1 必 restart 重判).
    s.swing_dir_flag_prev_ = flag
    s.swing_dir_flag_prev_4 = flag
    s.swing_terminal_lock_ = False
    s.swing_terminal_lock_4 = False
    s.wxref_swing_angle = target
    s.record_4_wxref_swing_angle = target if rec_t is None else rec_t
    s.record_2_wxref_swing_angle = target if rec_t is None else rec_t
    s.record_4_current_angle_swing_end = start if rec_s is None else rec_s
    s.record_2_current_angle_swing_end = start if rec_s is None else rec_s
    s.truck_swive_data_angle = target if swive is None else swive
    s.amendment_current_angle_swing = start
    s.wxref_arm_angle = 0.0
    s.current_angle_arm_ = 0.0
    s.current_angle_boom_ = 30.0
    s.seqactionmode = 4 if ctrl_name.startswith('dzh') else 2
    ctrl = funcs[ctrl_name]
    q, v, travel = start % 360.0, 0.0, 0.0
    pipe = deque([0.0] * max(1, int(round(delay / DT))))
    hq, hu, he, hl, ha, ht, ham = [], [], [], [], [], [], []
    for _ in range(int(dur / DT)):
        q_pre = q
        s.current_angle_swing_ = q
        s.current_velovity_swing_ = -v
        ctrl(s)
        u = max(-1000.0, min(1000.0, s.u_swing_fused_))
        pipe.append(u)
        v += (pipe.popleft() / 1000.0 * vmax - v) * DT / tau
        dq = v * DT
        travel += dq
        q = (q + dq) % 360.0
        hq.append(q)
        hu.append(u)
        he.append(getattr(s, 'dif_swing_angleadd', None) if ctrl_name == P2 else None)
        hl.append(bool(getattr(s, 'swing_long_lock_' if ctrl_name == P2 else 'swing_long_lock_4', False)))
        ha.append(getattr(s, 'swing_arc_' if ctrl_name == P2 else 'swing_arc_4', 0.0))
        ht.append(s.swing_pilot_fused_data_temp if ctrl_name == P2 else None)
        # [批III B2] amendment 已退场 → 用基准版原守卫作用于本帧**调用前**机器角,
        #   与旧节点在控制器入口计算 amendment 的时机逐字一致.
        ham.append(legacy_amend(q_pre, s, ctrl_name, flag))
    tail = int(2.0 / DT)
    err = [abs(SHORT(target - x)) for x in hq]
    return {'q': hq, 'u': hu, 'e': he, 'lock': hl, 'arc': ha, 'err': err,
            'temp': ht, 'amend': ham,
            'turns': abs(travel) / 360.0, 'travel': travel,
            'final_err': err[-1], 'max_tail_err': max(err[-tail:]),
            'v_end': abs(v), 'arc0': ha[0], 'lock_frames': sum(hl)}


def main():
    # ---------------- TC-B01 起始判定真值表 ----------------
    bad1, n1 = [], 0
    for e0 in (5.0, 19.9, 20.0, 20.1, 30.0, 90.0, 179.0,
               -5.0, -19.9, -20.0, -20.1, -30.0, -90.0, -179.0):
        for flag in (False, True):
            n1 += 1
            cur = 100.0
            ref = (cur + e0) % 360.0
            want_long = abs(e0) > LOCK_DEG and ((e0 < 0) != flag)
            want_arc = (e0 - 360.0 if e0 > 0 else e0 + 360.0) if want_long else e0
            want = (want_arc if want_long else e0, want_long, want_arc)
            got = F(ref, cur, flag, ref, 0.0, False, True, False, False)
            if not trio_eq(got, want, 1e-9) or not trio_eq(got, dir_oracle(ref, cur, flag, ref, 0.0, False, True)):
                bad1.append((e0, flag, want, got))
    record('TC-B01', '起始判定真值表(20°边界/方向相反/arc符号)', '单元',
           '28 组全部: |e0|>20 且方向相反才长边, arc=e0∓360',
           not bad1, '组数=%d 不符=%d 例=%s' % (n1, len(bad1), bad1[:3]))

    # ---------------- TC-B02/B03/B04 一次性锁存 + 连续性 + 超调回收 ----------------
    # 几何: cur=100 → target=130, e0=+30, flag=True(要减小) → 长边 arc=-330
    cur0, tgt, flag = 100.0, 130.0, True
    e, lock, arc, term = F(tgt, cur0, flag, tgt, 0.0, False, True, False, False)
    seq = [(cur0, e, lock, arc)]
    step_deg, k = 4.0, 0
    while lock and k < 200:
        k += 1
        cur = (cur0 - step_deg * k) % 360.0
        e, lock, arc, term = F(tgt, cur, flag, tgt, arc, lock, False, term, False)
        seq.append((cur, e, lock, arc))
    off_idx = next((i for i, x in enumerate(seq) if not x[2]), None)
    # 锁存解除后继续推进 60 帧(含越过目标后再远离), 不得复活
    revive, jump = [], []
    if off_idx is not None:
        for j in range(1, 61):
            cur = (seq[off_idx][0] - step_deg * j) % 360.0
            e2, l2, a2, term = F(tgt, cur, flag, tgt, arc, False, False, True, False)
            if l2:
                revive.append((cur, e2))
            if not same(e2, SHORT(tgt - cur)):
                revive.append(('not_shortest', cur, e2))
        for i in range(1, len(seq)):
            d = abs(seq[i][1] - seq[i - 1][1])
            if d > step_deg + 1e-6:
                jump.append((i, seq[i - 1][1], seq[i][1], d))
    ok2 = (seq[0][2] and same(seq[0][3], -330.0) and off_idx is not None
           and abs(seq[off_idx][1]) <= LOCK_DEG and not revive)
    record('TC-B02', '一次性锁存: 进入20°后永久解除, 本次转动内不回长边', '单元',
           '起始长边(arc=-330); 首次|e|<=20 解除; 其后60帧恒最短且不复活',
           ok2, '起始lock=%s arc=%s 解除帧=%s 复活/非最短=%d'
           % (seq[0][2], seq[0][3], off_idx, len(revive)))
    ok3 = off_idx is not None and not jump and same(seq[off_idx][1], SHORT(tgt - seq[off_idx][0]))
    record('TC-B03', '切换点连续性(长边→最短无360°跳变)', '单元',
           '逐帧|Δe|<=步长4°; 切换帧 e==最短路径差',
           ok3, '帧数=%d 跳变=%d 切换帧e=%s 例=%s'
           % (len(seq), len(jump), None if off_idx is None else seq[off_idx][1], jump[:3]))
    # 超调: 长边模式下已越过目标(cur 在 target 之上/之下小量) → 必须最短回收
    bad4 = []
    for cu, want_e in ((128.0, 2.0), (120.0, 10.0), (110.0, 20.0), (135.0, -5.0)):
        g = F(tgt, cu, flag, tgt, -330.0, True, False, False, False)
        if not trio_eq(g, (want_e, False, -330.0)):
            bad4.append((cu, want_e, g))
    # 长边途中(未进入20°)不得提前解除: cur=152 → e_short=-22, 与 arc 同号 → e_long=-22
    g_mid = F(tgt, 152.0, flag, tgt, -330.0, True, False, False, False)
    ok4 = not bad4 and trio_eq(g_mid, (-22.0, True, -330.0))
    record('TC-B04', '超调回收: 越过目标后返回最短路径差, 不命令整圈', '单元',
           '4 个越界点均返回 e_short 且解除锁存; 途中帧仍长边',
           ok4, '不符=%d 途中帧=%s 例=%s' % (len(bad4), g_mid, bad4[:3]))

    # ---------------- TC-B05 粗大跳变兜底(钳幅值保方向) ----------------
    # arc=-330 固定; ref_raw=130/cur=100 → e0=30; 含抖动 ref=126 → e_short=26 → e_long=-334(>333)
    # 新规格(绕大圈±1000跳变修复): 兜底只把 e_long 钳到 |arc| 并**保持长边方向**, 绝不回最短翻号
    #   (旧版回 e_short 与 arc 反号→单帧±1000猛甩且不可逆丢长边); restart 帧仍豁免兜底.
    g_nr = F(126.0, 100.0, flag, 130.0, -330.0, True, False, False, False)   # 非restart → 钳到-330保长边
    g_rs = F(126.0, 100.0, flag, 130.0, -330.0, True, True, False, False)    # restart 帧豁免兜底 → -334
    g_ok = F(tgt, 100.0, flag, tgt, -330.0, True, False, False, False)       # e_long=-330, 330<=333 → 保持
    g_big = F(tgt, 105.0, flag, tgt, -330.0, True, False, False, False)      # e_short=25 → e_long=-335 → 钳到-330
    ok5 = (trio_eq(g_nr, (-330.0, True, -330.0)) and trio_eq(g_rs, (-334.0, True, -330.0))
           and trio_eq(g_ok, (-330.0, True, -330.0)) and trio_eq(g_big, (-330.0, True, -330.0)))
    record('TC-B05', '粗大跳变兜底(钳幅值保方向)与 restart 帧豁免', '单元',
           '|e_long|>|arc|+3 且非restart→钳到|arc|保长边方向(不回最短翻号); restart帧不判; 容差内保持',
           ok5, '非restart=%s restart=%s 容差内=%s 大跳变=%s' % (g_nr, g_rs, g_ok, g_big))

    # ---------------- TC-B06 phase5 恒最短 ----------------
    bad6, n6 = [], 0
    for rr in (-220.0, 0.0, 30.0, 100.0, 130.0, 359.0, 420.0, 540.0):
        for cu in (0.0, 55.0, 100.0, 180.0, 300.0, 359.9):
            for fl in (False, True):
                n6 += 1
                want = SHORT((rr % 360.0) - (cu % 360.0))
                g = F(rr, cu, fl, rr, -330.0, True, True, False, False, False)
                if not trio_eq(g, (want, False, want)):
                    bad6.append((rr, cu, fl, want, g))
    record('TC-B06', 'phase5(allow_long=False) 网格恒最短路径', '单元',
           '96 组: e==最短差, lock=False, arc==e(锁存被强制清除)',
           not bad6, '组数=%d 不符=%d 例=%s' % (n6, len(bad6), bad6[:3]))

    # ---------------- TC-B07 非有限/极端值 ----------------
    class TO(Exception):
        pass

    def _alrm(sig, frm):
        raise TO()

    prev_h = signal.signal(signal.SIGALRM, _alrm)
    blocked, bad7, n7 = [], [], 0
    for rr in (1e6, 1e9, 1e12, -1e12, 3601.0, -3601.0,
               float('inf'), float('-inf'), float('nan')):
        for cu in (100.0, float('inf'), float('nan')):
            n7 += 1
            finite = math.isfinite(rr) and math.isfinite(cu)
            # 有限极端值: 已归一化后照常参与判定(与独立 oracle 同);
            # 非有限: 必须回退最短路径差且解除锁存(normalize_angle 原样透传至此)
            want = (dir_oracle(rr, cu, False, rr, -330.0, True, True) if finite
                    else (AD((rr % 360.0) - (cu % 360.0)), False,
                          AD((rr % 360.0) - (cu % 360.0))))
            signal.alarm(2)
            try:
                g = F(rr, cu, False, rr, -330.0, True, True, False, False)
                signal.alarm(0)
                if not trio_eq(g, want, 1e-9):
                    bad7.append((rr, cu, want, g))
            except TO:
                signal.alarm(0)
                blocked.append((rr, cu))
            except Exception as ex:
                signal.alarm(0)
                blocked.append((rr, cu, type(ex).__name__))
    signal.signal(signal.SIGALRM, prev_h)
    record('TC-B07', '非有限/极端参考不阻塞; 非有限回退最短路径', '单元',
           '27 组无阻塞; 非有限 e==angle_diff2normal_area 且 lock=False; 有限极端值与 oracle 同',
           not blocked and not bad7,
           '组数=%d 阻塞=%d 不符=%d 例=%s' % (n7, len(blocked), len(bad7), (blocked + bad7)[:3]))

    # ---------------- TC-B08 起始判定抖动免疫 ----------------
    bad8 = []
    # e0=20.0(不>20) → 不得长边, 即使含抖动 ref 使 |e_short|=21.5
    g = F(131.5, 110.0, True, 130.0, 0.0, False, True, False, False)
    if g[1] or not same(g[2], 20.0):
        bad8.append(('边界20+抖动1.5', g))
    # e0=20.5(>20) → 长边, arc 由 ref_raw 决定(不受 ref 抖动影响)
    g = F(129.0, 110.0, True, 130.5, 0.0, False, True, False, False)
    if not same(g[2], 20.5 - 360.0):
        bad8.append(('边界20.5 arc 应=-339.5', g))
    # 同一 ref_raw 下 ±1.5 抖动不得改变 arc
    arcs = {F(130.0 + d, 100.0, True, 130.0, 0.0, False, True, False, False)[2] for d in (-1.5, 0.0, 1.5)}
    if len(arcs) != 1:
        bad8.append(('arc 随抖动变化', sorted(arcs)))
    record('TC-B08', '起始判定用 ref_raw, ±1.5 抖动不改变 20° 边界判定', '单元',
           'e0=20 时长边不成立; e0=20.5 时 arc=-339.5; arc 与抖动无关',
           not bad8, '不符=%d 例=%s' % (len(bad8), bad8[:3]))

    # ---------------- TC-B09 归一化 ----------------
    nf, _, _ = P.extract_funcs(NEW, ['normalize_angle'])
    NA = nf['normalize_angle']
    bad9 = []
    for x, want in ((0.0, 0.0), (359.9, 359.9), (360.0, 0.0), (400.0, 40.0),
                    (540.0, 180.0), (720.0, 0.0), (-100.0, 260.0), (-360.0, 0.0),
                    (-0.1, 359.9), (1080.0, 0.0)):
        g = NA(None, x)
        if not same(g, want):
            bad9.append((x, want, g))
    for x in (float('inf'), float('-inf'), float('nan')):
        g = NA(None, x)
        if not same(g, x):
            bad9.append(('nonfinite', x, g))
    entries = ['DigPoint_angleCallback', 'clean_digPointCallback', 'rear_cableCallback',
               'SwingTopicCallback', 'heading2swingCallback', 'stage2_TrajCallback',
               'oriDeviceTrajCallback', 'truck_swive_callback']
    miss = []
    for nm in entries:
        node = next((n for n in ast.walk(TREE)
                     if isinstance(n, ast.FunctionDef) and n.name == nm), None)
        if node is None:
            miss.append((nm, 'NOT_FOUND'))
            continue
        calls = [c for c in ast.walk(node) if isinstance(c, ast.Call)
                 and isinstance(c.func, ast.Attribute) and c.func.attr == 'normalize_angle']
        if not calls:
            miss.append((nm, 'NO_NORMALIZE'))
    record('TC-B09', 'normalize_angle 全归一化 + 8 个角度入口已包裹', '单元+静态',
           '540→180(C缺口已修)/720→0/-360→0; inf/nan 原样透传; 8 入口均调用 normalize_angle',
           not bad9 and not miss, '值不符=%d 入口缺失=%s 例=%s'
           % (len(bad9), miss, bad9[:3]))

    # ---------------- TC-B10 restart 语义(控制器级) ----------------
    bad10 = []
    for ph in (2, 4):
        # 首帧: counter=0 → restart → 长边
        _, l0, a0, _ = step(FN, AN, ph, 130.0, True, 100.0, counter=0)
        if not (l0 and same(a0, -330.0)):
            bad10.append((ph, '首帧未长边', l0, a0))
        # 次帧微变 1°(<10) → 不重判, 锁存保持, arc 不变
        _, l1, a1, _ = step(FN, AN, ph, 131.0, True, 96.0, counter=1,
                            lock=True, arc=-330.0, prev=130.0)
        if not (l1 and same(a1, -330.0)):
            bad10.append((ph, '微变1°被误重判', l1, a1))
        # 次帧跳变 40°(>10) → 重判, arc 更新
        _, l2, a2, _ = step(FN, AN, ph, 170.0, True, 96.0, counter=1,
                            lock=True, arc=-330.0, prev=130.0)
        if not (l2 and same(a2, 74.0 - 360.0)):
            bad10.append((ph, '跳变40°未重判', l2, a2))
        # 锁存已解除 + 误差重新变大 + 目标未跳变 → 不得复活
        _, l3, _, _ = step(FN, AN, ph, 130.0, True, 100.0, counter=5,
                           lock=False, arc=-330.0, prev=130.0)
        if l3:
            bad10.append((ph, '锁存复活', l3))
        # prev 快照必须被更新为本帧 wxref
        _, _, _, pv = step(FN, AN, ph, 131.0, True, 96.0, counter=1,
                           lock=True, arc=-330.0, prev=130.0)
        if not same(pv, 131.0):
            bad10.append((ph, 'prev 未更新', pv))
    record('TC-B10', 'restart 语义: 跳变>10°重判 / 微变不重判 / 解除后不复活', '控制器',
           'P2/P4 各 5 项: 首帧长边arc=-330; 1°不重判; 40°重判arc=-286; 不复活; prev 更新',
           not bad10, '不符=%d 例=%s' % (len(bad10), bad10[:4]))

    # ---------------- TC-B11 锁存不跨阶段泄漏 ----------------
    bad11 = []
    for ph in (2, 4):
        # 上一阶段遗留 lock=True/arc=-330; 新阶段 run() 把计数器置 0 → 本帧必重判
        # 新阶段几何: cur=100 → target=130, flag=False(要增大, 与最短同向) → 必须最短
        _, l, a, _ = step(FN, AN, ph, 130.0, False, 100.0, counter=0,
                          lock=True, arc=-330.0, prev=130.0)
        if l or not same(a, 30.0):
            bad11.append((ph, '锁存跨阶段泄漏', l, a))
        # 反向: 新阶段确实需要长边时, 遗留 lock=False 也必须能重新进入
        _, l2, a2, _ = step(FN, AN, ph, 130.0, True, 100.0, counter=0,
                            lock=False, arc=30.0, prev=130.0)
        if not (l2 and same(a2, -330.0)):
            bad11.append((ph, '重判未能进入长边', l2, a2))
    record('TC-B11', '锁存不跨阶段泄漏(计数器归零→必重判)', '控制器',
           'P2/P4: 遗留 lock=True 在新阶段被重判清除; 遗留 False 也能重新进入长边',
           not bad11, '不符=%d 例=%s' % (len(bad11), bad11[:4]))

    # ---------------- TC-B12 闭环长边 honoring ----------------
    cases12 = [(P2, 130.0, True, 100.0), (P2, 30.0, True, 300.0),
               (P4, 130.0, True, 100.0), (P4, 200.0, True, 170.0),
               (P4, 10.0, True, 340.0)]
    bad12, det12 = [], []
    for cn, tg, fl, st in cases12:
        r = loop(FN, AN, cn, tg, fl, st, dur=250.0)
        e0 = SHORT(tg - st)
        want_long = abs(e0) > LOCK_DEG and ((e0 < 0) != fl)
        want_turns = abs(e0 - 360.0 if e0 > 0 else e0 + 360.0) / 360.0 if want_long else abs(e0) / 360.0
        ok = (r['lock_frames'] > 0 and r['final_err'] < 1.5 and r['max_tail_err'] < 1.5
              and r['turns'] <= want_turns + 0.08 and r['turns'] >= want_turns - 0.08)
        det12.append('%s/%s→%s lock帧=%d 圈=%.3f(期望%.3f) 末差=%.2f'
                     % ('P2' if cn == P2 else 'P4', st, tg, r['lock_frames'],
                        r['turns'], want_turns, r['final_err']))
        if not ok:
            bad12.append(det12[-1])
    record('TC-B12', '闭环长边 honoring: 沿上游方向走长边并收敛', '闭环',
           '5 组: 长边帧>0, 末误差<1.5°, 行程≈|arc|/360(±0.08圈), 不无限回转',
           not bad12, '不符=%d | %s' % (len(bad12), ' ; '.join(det12)))

    # ---------------- TC-B13 最短路径工况零回归 ----------------
    cases13 = [(P2, 130.0, False, 100.0), (P2, 110.0, True, 100.0),
               (P2, 350.0, True, 100.0), (P2, 30.0, False, 300.0),
               (P4, 130.0, False, 100.0), (P4, 118.0, True, 100.0),
               (P4, 200.0, False, 170.0), (P4, 10.0, False, 340.0)]
    bad13, n13 = [], 0
    for cn, tg, fl, st in cases13:
        for seed in (0, 1, 2):
            n13 += 1
            a = loop(FN, AN, cn, tg, fl, st, dur=60.0, seed=seed)
            b = loop(FS, AS_S, cn, tg, fl, st, dur=60.0, seed=seed)
            if a['lock_frames'] or a['u'] != b['u'] or a['q'] != b['q']:
                bad13.append(('P2' if cn == P2 else 'P4', tg, fl, st, seed,
                              a['lock_frames'], sum(1 for x, y in zip(a['u'], b['u']) if x != y)))
    record('TC-B13', '最短路径工况零回归(vs allow_long=False 消融)', '闭环',
           '24 组(8几何×3种子): 长边帧=0 且 u/q 序列逐位全等'
           ' [批III M1 失效: 快慢判据改用 arc, 正常版 arc 在 restart 锁定而消融版每帧=e_short, 二者不再等价]',
           not bad13, '组数=%d 不符=%d 例=%s' % (n13, len(bad13), bad13[:3]), hist=True)

    # ---------------- TC-B14 静态契约 ----------------
    callers = []
    for nm in (P2, P4):
        node = next(n for n in ast.walk(TREE)
                    if isinstance(n, ast.FunctionDef) and n.name == nm)
        for c in ast.walk(node):
            if isinstance(c, ast.Call) and isinstance(c.func, ast.Name) and c.func.id == HELPER:
                callers.append((nm, len(c.args), len(c.keywords)))
    sign = next(n for n in ast.walk(TREE)
                if isinstance(n, ast.FunctionDef) and n.name == HELPER)
    assigns = {}
    for nm, key in ((P2, 'swing_ref_prev_'), (P4, 'swing_ref_prev_4')):
        node = next(n for n in ast.walk(TREE)
                    if isinstance(n, ast.FunctionDef) and n.name == nm)
        assigns[key] = sum(1 for n in ast.walk(node)
                           if isinstance(n, ast.Attribute) and isinstance(n.ctx, ast.Store)
                           and n.attr == key)
    unpack = []
    for nm in (P2, P4):
        node = next(n for n in ast.walk(TREE)
                    if isinstance(n, ast.FunctionDef) and n.name == nm)
        unpack += [len(n.targets[0].elts) for n in ast.walk(node)
                   if isinstance(n, ast.Assign) and isinstance(n.value, ast.Call)
                   and isinstance(n.value.func, ast.Name) and n.value.func.id == HELPER
                   and isinstance(n.targets[0], ast.Tuple)]
    old_refs = sum(1 for n in ast.walk(TREE)
                   if isinstance(n, ast.Name) and n.id == 'swing_error_with_intent')
    consts = {n.targets[0].id: n.value.value for n in TREE.body
              if isinstance(n, ast.Assign) and isinstance(n.value, ast.Constant)
              and isinstance(n.targets[0], ast.Name)
              and n.targets[0].id in ('SWING_SHORT_LOCK_DEG', 'SWING_RETARGET_DEG',
                                      'SWING_ARC_TOL_DEG', 'SWING_MIDPOINT_FRAC')}
    ok14 = (sorted(c[1] for c in callers) == [9, 10] and len(callers) == 2
            and len(sign.args.args) == 10 and len(sign.args.defaults) == 1
            and sorted(unpack) == [4, 4] and assigns['swing_ref_prev_'] == 1
            and assigns['swing_ref_prev_4'] == 1 and old_refs == 0
            and consts.get('SWING_SHORT_LOCK_DEG') == 20.0
            and consts.get('SWING_RETARGET_DEG') == 10.0
            and consts.get('SWING_ARC_TOL_DEG') == 3.0
            and consts.get('SWING_MIDPOINT_FRAC') == 0.65)
    record('TC-B14', '调用点契约与常量', '静态',
           '[批V] 2 处调用(实参9/10); 形参10默认1; 四元组解包×2; prev 各赋值1次; 旧函数零引用; 常量20/10/3/0.65',
           ok14, '调用=%s 形参=%d 默认=%d 解包=%s prev=%s 旧引用=%d 常量=%s'
           % (callers, len(sign.args.args), len(sign.args.defaults), unpack,
              assigns, old_refs, consts))

    # ---------------- TC-B15 长边快慢中点修正 ----------------
    GI = [0, 1, 3, 5, 25, 30, 45, 90, 180, 360]
    GO_HI = [0, 0, 150, 400, 600, 800, 850, 1000, 1000, 1000]
    GO_LO = [0, 0, 100, 400, 500, 500, 600, 600, 600, 600]
    itp = FN['interpolate']
    r = loop(FN, AN, P2, 130.0, True, 100.0, dur=250.0)
    bad15, nfast, nslow = [], 0, 0
    old_fast_early, old_fast_late, first_old_fast = 0, 0, None
    arc0 = r['arc0']
    rec0 = r['amend'][0]                      # 入口快照 = 首帧旧守卫值(基准版原函数)
    old_mid = rec0 + (130.0 - rec0) * 0.65    # 旧公式(不含抖动的近似, 仅供反证)
    for i, lk in enumerate(r['lock']):
        if not lk:
            continue
        e = r['e'][i]
        want_fast = abs(e) > (1.0 - 0.65) * abs(arc0)
        want = itp(abs(e), GI, GO_HI if want_fast else GO_LO)
        if abs(r['temp'][i] - want) > 1e-9:
            bad15.append((i, e, want, r['temp'][i]))
        nfast += 1 if want_fast else 0
        nslow += 0 if want_fast else 1
        old_fast = (r['amend'][i] > old_mid) if e < 0 else (r['amend'][i] < old_mid)
        if first_old_fast is None:
            first_old_fast = old_fast
        if want_fast and not old_fast:
            old_fast_early += 1      # 起始段应快表, 旧公式却判慢表
        if (not want_fast) and old_fast:
            old_fast_late += 1       # 末段应慢表, 旧公式却判快表
    # P4: 百分比必须用 |arc| 而非 |record-comp| (几何 e0=100 → arc=-260: 新 percent=0.55, 旧=0.52)
    # [批III A] 中点变量已删 → 改断言表型: percent=itp(260)=0.55, thr=0.45*260=117,
    #   |e_long|=260 > 117 → 必走快表(与旧中点式 rec+arc*0.55=-43 得出的判定等价).
    s4 = setup(FP, AP, 4, 200.0, True, 100.0, counter=5, lock=True, arc=-260.0,
               prev=200.0, snap=100.0)
    FP[P4](s4)
    pct4 = itp(260.0, [0, 30, 45, 65, 80, 100, 140, 180, 360],
               [0.55, 0.55, 0.55, 0.55, 0.52, 0.52, 0.52, 0.55, 0.55])
    thr4 = (1.0 - pct4) * 260.0
    ok15 = (not bad15 and nfast > 0 and nslow > 0 and first_old_fast is False
            and old_fast_early > 0 and old_fast_late > 0
            and s4._probe_fast is True and abs(thr4 - 117.0) < 1e-9
            and s4.swing_long_lock_4)
    record('TC-B15', '长边快慢分界按实际弧长(P2 0.65 / P4 percent)', '闭环+控制器',
           'P2 长边帧全部符合 |e|>35%|arc| 判据且快/慢表帧均>0; 旧公式首帧误判慢表且快慢错位; P4 percent=0.55→thr=117 且|e|=260判快表',
           ok15, '长边帧=%d 快=%d 慢=%d 旧公式首帧快=%s 旧误慢=%d 旧误快=%d 不符=%d P4表型=%s(thr=%.3f)'
           % (r['lock_frames'], nfast, nslow, first_old_fast, old_fast_early,
              old_fast_late, len(bad15), s4._probe_fast, thr4))

    # ---------------- TC-B16 最短路径模式 vs 批I前备份零回归 ----------------
    bad16, n16 = [], 0
    for cn, tg, fl, st in cases13:
        for seed in (0, 1, 2):
            n16 += 1
            a = loop(FN, AN, cn, tg, fl, st, dur=60.0, seed=seed)
            b = loop(FL, AL, cn, tg, fl, st, dur=60.0, seed=seed)
            du = sum(1 for x, y in zip(a['u'], b['u']) if x != y)
            dq = sum(1 for x, y in zip(a['q'], b['q']) if x != y)
            if a['lock_frames'] or du or dq:
                bad16.append(('P2' if cn == P2 else 'P4', tg, fl, st, seed,
                              a['lock_frames'], du, dq))
    record('TC-B16', '最短路径模式 vs 批I前备份 u/q 逐位零回归', '闭环',
           '24 组(8几何×3种子): 长边帧=0 且 u/q 与 pre_batchI 备份浮点全等'
           ' [批III M1 失效: 跨零工况中点公式已修正(旧式恒慢表), 不再与旧版同值]',
           not bad16, '组数=%d 不符=%d 例=%s' % (n16, len(bad16), bad16[:3]), hist=True)

    # ---------------- TC-B17 入口级动态归一化(真实执行 8 个回调, 非静态 grep) ----------------
    entries = ['DigPoint_angleCallback', 'clean_digPointCallback', 'rear_cableCallback',
               'SwingTopicCallback', 'heading2swingCallback', 'stage2_TrajCallback',
               'oriDeviceTrajCallback', 'truck_swive_callback']
    CB_ATTRS = ['digpoint_angle', 'clean_digpoint_angle', 'clean_digpoint_received',
                'record_7_wxref_swing_angle', 'rear_cable_deg', 'angle_cable_lb_deg',
                'angle_cable_ub_deg', 'current_velovity_swing_', 'ref_angle_swing_',
                'current_angle_swing_', 'wxref_swing_angle_stage2_limit',
                'wxref_swing_angle_stage2_limit_ad', 'wxref_swing_angle_stage2',
                'bucket_truck_distance', 'bucket_ground_distance', 'seqactionmodewx',
                'dt_', 'wxref_limit_swing_angle', 'wxref_boom_angle', 'wxref_arm_angle',
                'wxref_bucket_angle', 'wxref_limit_ad_swing_angle', 'wxref_swing_angle',
                'wxref_boom_angle_orig', 'wxref_arm_angle_orig', 'wxref_bucket_angle_orig',
                'truck_swive_data_angle']

    class _Stamp:
        def __sub__(self, other):
            return types.SimpleNamespace(to_sec=lambda: 0.0)

    def cb_env(path):
        f, ns, _ = P.extract_funcs(path, entries + ['normalize_angle'])
        # rospy/rate_limit_filter 仅影响 boom/arm/bucket 与 dt 测量, 与回转角断言无关 → stub
        ns['rospy'] = types.SimpleNamespace(
            Time=types.SimpleNamespace(now=lambda: _Stamp()))
        ns['rate_limit_filter'] = lambda new, old, dt, up, down: new
        for fn in f.values():
            fn.__globals__.update(ns)
        return f

    def cb_stub(f):
        s = types.SimpleNamespace()
        for a in CB_ATTRS:
            setattr(s, a, 0.0)
        s.last_ori_traj_time_ = None
        s.wxref_traj_initialized_ = False
        s.dt_ = DT
        s.rate_limit = types.SimpleNamespace(
            **{k: types.SimpleNamespace(up=1000.0, down=1000.0)
               for k in ('swing', 'boom', 'arm', 'bucket')})
        s.normalize_angle = types.MethodType(f['normalize_angle'], s)
        return s

    def cb_msg(v):
        return types.SimpleNamespace(
            x=v, y=v, z=v, data=v,
            orientation=types.SimpleNamespace(x=v, y=0.0, z=0.0, w=0.0),
            position=types.SimpleNamespace(x=0.0, y=0.0, z=4.0))

    FCN, FCL = cb_env(NEW), cb_env(OLD)
    probes = [('DigPoint_angleCallback', 'digpoint_angle'),
              ('clean_digPointCallback', 'clean_digpoint_angle'),
              ('rear_cableCallback', 'record_7_wxref_swing_angle'),
              ('rear_cableCallback', 'rear_cable_deg'),
              ('SwingTopicCallback', 'ref_angle_swing_'),
              ('heading2swingCallback', 'current_angle_swing_'),
              ('stage2_TrajCallback', 'wxref_swing_angle_stage2_limit_ad'),
              ('oriDeviceTrajCallback', 'wxref_swing_angle'),
              ('truck_swive_callback', 'truck_swive_data_angle')]
    vals17 = [0.0, 359.9, 360.0, 400.0, 540.0, 720.0, -100.0, -360.0, 1080.0,
              float('inf'), float('nan')]
    bad17, chg17, gap17, n17 = [], 0, [], 0
    for cb, attr in probes:
        for v in vals17:
            n17 += 1
            sn, sl = cb_stub(FCN), cb_stub(FCL)
            m = cb_msg(v)
            FCN[cb](sn, m)
            FCL[cb](sl, m)
            gn, gl = getattr(sn, attr), getattr(sl, attr)
            if math.isfinite(v):
                want = v % 360.0
                if not (same(gn, want) and 0.0 <= gn < 360.0):
                    bad17.append((cb, attr, v, want, gn))
                if not same(gl, gn):
                    chg17 += 1
                    if not (0.0 <= gl < 360.0):
                        gap17.append((cb, v, gl))
            elif not same(gn, v):
                bad17.append((cb, attr, v, '原样透传', gn))
    record('TC-B17', '入口级动态归一化: 真实执行 8 回调×11 值(新旧对照)', '单元(真实回调)',
           '有限值: 9 个目标属性均 == v%360 且∈[0,360); 非有限: 原样透传; 旧版越界缺口可复现',
           not bad17 and len(gap17) > 0,
           '样本=%d 不符=%d 旧新改值=%d 旧版越界残留=%d 例=%s'
           % (n17, len(bad17), chg17, len(gap17), (bad17[:2] or gap17[:3])))

    # ---------------- TC-B18 P4 长边百分比分档与快慢分界 ----------------
    GAI = [0, 30, 45, 65, 80, 100, 140, 180, 360]
    GAO = [0.55, 0.55, 0.55, 0.55, 0.52, 0.52, 0.52, 0.55, 0.55]
    bad18, n18, det18 = [], 0, []
    for arc in (-330.0, -260.0, -100.0, -60.0, 330.0, 260.0, 100.0):
        pct = itp(abs(arc), GAI, GAO)
        thr = (1.0 - pct) * abs(arc)
        us = []
        for d in (0.5, -0.5):
            e_want = math.copysign(thr + d, arc)   # 与 arc 同号 → e_long == e_short(趋近段)
            cur = (200.0 - e_want) % 360.0
            s = setup(FP, AP, 4, 200.0, True, cur, counter=5, lock=True, arc=arc,
                      prev=200.0, snap=100.0)
            FP[P4](s)
            n18 += 1
            if not s.swing_long_lock_4 or not same(s.swing_arc_4, arc):
                bad18.append((arc, d, '锁存/arc 异常', s.swing_long_lock_4, s.swing_arc_4))
            # [批III A] 中点变量已删 → 改断言表型布尔: |e|=thr±0.5 必须恰好落在分界两侧
            if s._probe_fast is not (d > 0):
                bad18.append((arc, d, '表型', d > 0, s._probe_fast))
            us.append(s.u_swing_fused_)
        # 半分界两侧: |e|>thr 走快表 → |u| 显著大于 |e|<thr 的慢表
        if not (abs(us[0]) - abs(us[1]) > 100.0):
            bad18.append((arc, '快慢分界', thr, us))
        det18.append((arc, round(pct, 3), round(thr, 2),
                      round(abs(us[0]) - abs(us[1]), 1)))
    record('TC-B18', 'P4 长边百分比分档(7 弧长)与 35%/percent 快慢分界', '控制器',
           '7 弧长×2 侧: percent=interpolate(|arc|), 表型==(|e|>thr)逐例布尔全等, 锁存/arc 保持; 分界两侧 |u| 跳变>100',
           not bad18, '样本=%d 不符=%d (arc,percent,thr,Δ|u|)=%s 例=%s'
           % (n18, len(bad18), det18, bad18[:2]))

    # ---------------- TC-B19 非有限值端到端(入口透传 → 控制器不阻塞) ----------------
    bad19, n19 = [], 0
    for v in (float('inf'), float('-inf'), float('nan')):
        sh = cb_stub(FCN)
        FCN['heading2swingCallback'](sh, cb_msg(v))
        if not same(sh.current_angle_swing_, v):
            bad19.append(('入口未透传', v, sh.current_angle_swing_))
        for ph in (2, 4):
            for f, a, tag in ((FN, AN, 'NEW'), (FL, AL, 'OLD')):
                n19 += 1
                try:
                    s = setup(f, a, ph, 130.0, True, v, counter=5, prev=130.0)
                    (f[P2] if ph == 2 else f[P4])(s)
                    lk = (getattr(s, 'swing_long_lock_', False) if ph == 2
                          else getattr(s, 'swing_long_lock_4', False))
                    if lk:
                        bad19.append((tag, ph, v, '长边未回退', lk))
                except Exception as ex:
                    bad19.append((tag, ph, v, 'EXC', repr(ex)))
    record('TC-B19', '非有限值端到端: 入口透传后控制器不抛异常且回退最短', '控制器(新旧对照)',
           'inf/-inf/nan × P2/P4 × NEW/OLD: 入口原样透传; 控制器无异常、lock=False',
           not bad19, '样本=%d 违例=%d 例=%s' % (n19, len(bad19), bad19[:3]))

    # ---------------- 汇总 ----------------
    npass = sum(1 for r in RESULTS if r[4])
    print('-' * 110)
    print('合计: %d/%d PASS' % (npass, len(RESULTS)))
    for r in RESULTS:
        if not r[4]:
            print('  FAIL 明细: %s %s | %s' % (r[0], r[1], r[5]))
    if HIST:
        print('  历史断言(不计入合计) %d 项: 前提已被批III M1 有意变更推翻' % len(HIST))
        for r in HIST:
            print('    [HIST] %s %s | %s' % (r[0], r[1], r[5]))
    print('=' * 110)
    return 0 if npass == len(RESULTS) else 1


if __name__ == '__main__':
    sys.exit(main())